// SPDX-License-Identifier: GPL-2.0-only
/*
 * ROHM BU24218GWL optical image stabilisation controller
 *
 * A gyroscope tells the controller how the camera moves, and it moves the lens
 * the other way. It does so on its own, but it keeps nothing without power: its
 * program and the calibration of the camera module have to be written each time.
 *
 * There is no public documentation. The registers and their order are those of
 * the kernel that OnePlus has published for the OnePlus 6 (cam_ois,
 * ROHM_BU24218GWL_OIS.h).
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

/* The calibration follows the program in the RAM */
#define BU24218_CALIBRATION		0x1dc0
#define BU24218_CALIBRATION_WORDS	19

#define BU24218_CONTROL			0x6020
#define BU24218_CONTROL_STANDBY		0
#define BU24218_CONTROL_SERVO		1	/* holds the lens */
#define BU24218_CONTROL_STABILISE	2
#define BU24218_MODE			0x6021
#define BU24218_MODE_STILL		0x7b
#define BU24218_GYRO			0x6023
#define BU24218_GYRO_ON			0
#define BU24218_STATUS			0x6024
#define BU24218_STATUS_READY		1
#define BU24218_LINEAR_CONTROL		0x614f
#define BU24218_LINEAR_CONTROL_ON	1

#define BU24218_DOWNLOAD_END		0xf006
#define BU24218_CHECKSUM		0xf008	/* of all bytes since the start */
#define BU24218_DOWNLOAD_START		0xf010

/* As much as fits into one transfer of the camera I2C controller */
#define BU24218_CHUNK			8

#define BU24218_POLL_MS			10
#define BU24218_POLLS			50

/* Leave the bus to the sensor until it streams */
#define BU24218_START_DELAY_MS		150

/* The firmware file consists of these */
struct bu24218_block {
	__be16 addr;
	__be16 len;
	u8 data[];
} __packed;

/* Register writes that switch the stabilisation on once the program runs */
static const struct bu24218_step {
	u16 reg;
	u8 val;
	/* Time to settle, not for all of them */
	u8 delay_ms;
} bu24218_steps[] = {
	{ BU24218_CONTROL, BU24218_CONTROL_SERVO, 30 },
	{ BU24218_LINEAR_CONTROL, BU24218_LINEAR_CONTROL_ON },
	{ BU24218_GYRO, BU24218_GYRO_ON },
	{ BU24218_MODE, BU24218_MODE_STILL, 10 },
	{ BU24218_CONTROL, BU24218_CONTROL_STABILISE },
};

struct bu24218 {
	struct device *dev;
	struct regmap *regmap;
	struct regulator_bulk_data supplies[2];
	struct device *sensor;
	struct delayed_work start;

	const struct firmware *fw;
	__be16 calibration[BU24218_CALIBRATION_WORDS];

	bool powered;
	/* The camera is about to stop, give up the start */
	bool stopping;
	/* Something is missing for good, leave the controller alone */
	bool unusable;
};

static const struct regmap_config bu24218_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
};

/* -----------------------------------------------------------------------------
 * Firmware file
 */

/* The first block of @data, or NULL if there is no valid one */
static const struct bu24218_block *bu24218_first_block(const u8 *data, size_t size)
{
	const struct bu24218_block *block = (const struct bu24218_block *)data;
	unsigned int len;

	if (size < sizeof(*block))
		return NULL;

	/* Nothing but the RAM below the calibration is for the program */
	len = be16_to_cpu(block->len);
	if (!len || len > size - sizeof(*block) ||
	    be16_to_cpu(block->addr) + len > BU24218_CALIBRATION)
		return NULL;

	return block;
}

static size_t bu24218_block_size(const struct bu24218_block *block)
{
	return sizeof(*block) + be16_to_cpu(block->len);
}

static bool bu24218_firmware_valid(const struct firmware *fw)
{
	size_t pos = 0;

	while (pos < fw->size) {
		const struct bu24218_block *block;

		block = bu24218_first_block(fw->data + pos, fw->size - pos);
		if (!block)
			return false;
		pos += bu24218_block_size(block);
	}

	return pos;
}

static int bu24218_read_calibration(struct bu24218 *ois)
{
	const size_t size = sizeof(ois->calibration);
	struct nvmem_cell *cell;
	unsigned int i;
	size_t len;

	cell = nvmem_cell_get(ois->dev, "calibration");
	if (IS_ERR(cell))
		return PTR_ERR(cell);

	__le16 *words __free(kfree) = nvmem_cell_read(cell, &len);

	nvmem_cell_put(cell);
	if (IS_ERR(words))
		return PTR_ERR(words);
	if (len != size)
		return -EINVAL;

	for (i = 0; i < BU24218_CALIBRATION_WORDS; i++)
		ois->calibration[i] = cpu_to_be16(le16_to_cpu(words[i]));

	return 0;
}

/* Get what has to be written to the RAM, the first time only */
static int bu24218_load(struct bu24218 *ois)
{
	const struct firmware *fw;
	const char *name;
	int ret;

	if (ois->fw)
		return 0;

	ret = bu24218_read_calibration(ois);
	if (ret)
		return dev_err_probe(ois->dev, ret, "no calibration\n");

	ret = device_property_read_string(ois->dev, "firmware-name", &name);
	if (ret)
		return dev_err_probe(ois->dev, ret, "no name of the firmware\n");

	ret = request_firmware(&fw, name, ois->dev);
	if (ret)
		return dev_err_probe(ois->dev, ret, "no firmware\n");

	if (!bu24218_firmware_valid(fw)) {
		release_firmware(fw);
		return dev_err_probe(ois->dev, -EINVAL, "%s is damaged\n", name);
	}
	ois->fw = fw;

	return 0;
}

/* -----------------------------------------------------------------------------
 * Hardware
 */

static int bu24218_write_ram(struct bu24218 *ois, unsigned int addr,
			     const void *data, size_t size)
{
	size_t pos, len;
	int ret;

	for (pos = 0; pos < size; pos += len) {
		if (READ_ONCE(ois->stopping))
			return -ECANCELED;

		len = min(size - pos, BU24218_CHUNK);
		ret = regmap_raw_write(ois->regmap, addr + pos, data + pos, len);
		if (ret)
			return ret;
	}

	return 0;
}

static int bu24218_wait_ready(struct bu24218 *ois)
{
	unsigned int status, i;
	int ret;

	for (i = 0; i < BU24218_POLLS; i++) {
		if (READ_ONCE(ois->stopping))
			return -ECANCELED;

		ret = regmap_read(ois->regmap, BU24218_STATUS, &status);
		if (ret || status == BU24218_STATUS_READY)
			return ret;
		fsleep(BU24218_POLL_MS * USEC_PER_MSEC);
	}

	return -ETIMEDOUT;
}

static int bu24218_write_program(struct bu24218 *ois)
{
	const struct firmware *fw = ois->fw;
	const struct bu24218_block *block;
	__be32 checksum;
	u32 sum = 0;
	size_t pos;
	int ret;

	for (pos = 0; pos < fw->size; pos += bu24218_block_size(block)) {
		unsigned int len, i;

		block = (const struct bu24218_block *)(fw->data + pos);
		len = be16_to_cpu(block->len);
		ret = bu24218_write_ram(ois, be16_to_cpu(block->addr),
					block->data, len);
		if (ret)
			return ret;
		for (i = 0; i < len; i++)
			sum += block->data[i];
	}

	ret = regmap_raw_read(ois->regmap, BU24218_CHECKSUM, &checksum,
			      sizeof(checksum));
	if (ret)
		return ret;
	if (be32_to_cpu(checksum) == sum)
		return 0;

	dev_err(ois->dev, "the program did not arrive, checksum %#x, expected %#x\n",
		be32_to_cpu(checksum), sum);
	return -EIO;
}

static int bu24218_boot(struct bu24218 *ois)
{
	int ret;

	ret = regmap_write(ois->regmap, BU24218_DOWNLOAD_START, 0);
	if (ret)
		return ret;
	fsleep(2 * USEC_PER_MSEC);

	ret = bu24218_write_program(ois);
	if (ret)
		return ret;

	ret = bu24218_write_ram(ois, BU24218_CALIBRATION, ois->calibration,
				sizeof(ois->calibration));
	if (ret)
		return ret;

	ret = regmap_write(ois->regmap, BU24218_DOWNLOAD_END, 0);
	if (ret)
		return ret;

	return bu24218_wait_ready(ois);
}

static int bu24218_stabilise(struct bu24218 *ois)
{
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(bu24218_steps); i++) {
		const struct bu24218_step *step = &bu24218_steps[i];

		if (READ_ONCE(ois->stopping))
			return -ECANCELED;

		ret = regmap_write(ois->regmap, step->reg, step->val);
		if (ret)
			return ret;
		if (!step->delay_ms)
			continue;

		/*
		 * With the servo on the controller sometimes never says that it
		 * is ready, although it works as well as otherwise.
		 */
		fsleep(step->delay_ms * USEC_PER_MSEC);
		ret = bu24218_wait_ready(ois);
		if (ret == -ETIMEDOUT)
			dev_dbg(ois->dev, "not ready after step %u\n", i);
		else if (ret)
			return ret;
	}

	return 0;
}

static int bu24218_power_on(struct bu24218 *ois)
{
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ois->supplies), ois->supplies);
	if (ret)
		return ret;
	ois->powered = true;
	fsleep(10 * USEC_PER_MSEC);

	return 0;
}

static void bu24218_power_off(struct bu24218 *ois)
{
	if (ois->powered)
		regulator_bulk_disable(ARRAY_SIZE(ois->supplies), ois->supplies);
	ois->powered = false;
}

/* -----------------------------------------------------------------------------
 * Start and stop with the camera sensor
 */

/* It takes too long to keep the first frame of the camera waiting */
static void bu24218_start(struct work_struct *work)
{
	struct bu24218 *ois = container_of(to_delayed_work(work), struct bu24218,
					   start);
	const ktime_t begin = ktime_get();
	unsigned int status;
	int ret;

	if (bu24218_load(ois)) {
		ois->unusable = true;
		return;
	}

	ret = bu24218_power_on(ois);
	/* Do not write before it is known that there is a controller */
	if (!ret)
		ret = regmap_read(ois->regmap, BU24218_STATUS, &status);
	if (ret) {
		dev_err(ois->dev, "the controller does not answer: %d\n", ret);
		ois->unusable = true;
		bu24218_power_off(ois);
		return;
	}

	ret = bu24218_boot(ois);
	if (!ret)
		ret = bu24218_stabilise(ois);
	if (!ret) {
		dev_dbg(ois->dev, "stabilising after %lld ms\n",
			ktime_ms_delta(ktime_get(), begin));
		return;
	}

	if (ret != -ECANCELED)
		dev_err(ois->dev, "failed to start: %d\n", ret);
	bu24218_power_off(ois);
}

static int bu24218_runtime_resume(struct device *dev)
{
	struct bu24218 *ois = dev_get_drvdata(dev);

	if (!ois->unusable)
		schedule_delayed_work(&ois->start,
				      msecs_to_jiffies(BU24218_START_DELAY_MS));

	return 0;
}

static int bu24218_runtime_suspend(struct device *dev)
{
	struct bu24218 *ois = dev_get_drvdata(dev);

	WRITE_ONCE(ois->stopping, true);
	cancel_delayed_work_sync(&ois->start);
	WRITE_ONCE(ois->stopping, false);

	if (ois->powered)
		regmap_write(ois->regmap, BU24218_CONTROL, BU24218_CONTROL_STANDBY);
	bu24218_power_off(ois);

	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(bu24218_pm_ops, bu24218_runtime_suspend,
				 bu24218_runtime_resume, NULL);

/* The sensor is a consumer of the controller, so that both run together */
static int bu24218_link_sensor(struct bu24218 *ois)
{
	struct device_node *node;
	struct i2c_client *sensor;

	node = of_parse_phandle(ois->dev->of_node, "rohm,camera-sensor", 0);
	if (!node)
		return -EINVAL;
	sensor = of_find_i2c_device_by_node(node);
	of_node_put(node);
	if (!sensor)
		return -EPROBE_DEFER;

	if (!device_link_add(&sensor->dev, ois->dev,
			     DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME)) {
		put_device(&sensor->dev);
		return -EINVAL;
	}
	ois->sensor = &sensor->dev;

	return 0;
}

static int bu24218_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct bu24218 *ois;
	int ret;

	ois = devm_kzalloc(dev, sizeof(*ois), GFP_KERNEL);
	if (!ois)
		return -ENOMEM;

	ois->dev = dev;
	INIT_DELAYED_WORK(&ois->start, bu24218_start);
	i2c_set_clientdata(client, ois);

	ois->regmap = devm_regmap_init_i2c(client, &bu24218_regmap_config);
	if (IS_ERR(ois->regmap))
		return dev_err_probe(dev, PTR_ERR(ois->regmap), "no regmap\n");

	ois->supplies[0].supply = "vio";
	ois->supplies[1].supply = "vdd";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ois->supplies),
				      ois->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "no supplies\n");

	pm_runtime_enable(dev);
	ret = bu24218_link_sensor(ois);
	if (ret) {
		pm_runtime_disable(dev);
		return dev_err_probe(dev, ret, "no link to the camera sensor\n");
	}

	return 0;
}

static void bu24218_remove(struct i2c_client *client)
{
	struct bu24218 *ois = i2c_get_clientdata(client);

	/* The link is gone already if the sensor was removed first */
	device_link_remove(ois->sensor, ois->dev);
	put_device(ois->sensor);
	pm_runtime_disable(ois->dev);
	if (!pm_runtime_status_suspended(ois->dev))
		bu24218_runtime_suspend(ois->dev);
	pm_runtime_set_suspended(ois->dev);
	release_firmware(ois->fw);
}

static const struct of_device_id bu24218_of_match[] = {
	{ .compatible = "rohm,bu24218" },
	{ }
};
MODULE_DEVICE_TABLE(of, bu24218_of_match);

static struct i2c_driver bu24218_driver = {
	.driver = {
		.name = "bu24218",
		.of_match_table = bu24218_of_match,
		.pm = pm_ptr(&bu24218_pm_ops),
	},
	.probe = bu24218_probe,
	.remove = bu24218_remove,
};
module_i2c_driver(bu24218_driver);

MODULE_DESCRIPTION("ROHM BU24218GWL optical image stabilisation controller");
MODULE_LICENSE("GPL");
