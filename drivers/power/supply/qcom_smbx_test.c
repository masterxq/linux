// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for direct charging past the Qualcomm SMB2 charger, with
 * simulated registers and the driver of the fuel gauge on a simulated bus.
 * Included by qcom_smbx.c.
 */

#include <kunit/device.h>
#include <kunit/test-bug.h>
#include <kunit/test.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/power/bq27xxx_battery.h>

#define SMB_TEST_BASE		0x1000

struct smb_test {
	struct smb_chip chip;
	struct iio_channel vbus_chan;
	struct iio_dev *iio;
	struct power_supply_desc desc;
	u8 regs[0x1000];
	u8 initial[0x1000];
	/* Changes of this register get lost */
	int stuck_reg;
	int vbus_uv;
	unsigned int suspends;
	unsigned int apsd_reruns;

	struct i2c_adapter adapter;
	struct smb_zone zones[4];
	struct platform_device pdev;
	int temp;
	int capacity;
	int vbat_mv;
};

static int smb_test_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	struct smb_test *t = context;

	*val = t->regs[reg - SMB_TEST_BASE];
	return 0;
}

static int smb_test_reg_write(void *context, unsigned int reg, unsigned int val)
{
	struct smb_test *t = context;

	reg -= SMB_TEST_BASE;
	if (reg == USBIN_CMD_IL && (val & USBIN_SUSPEND_BIT))
		t->suspends++;
	if (reg == CMD_APSD && (val & APSD_RERUN_BIT)) {
		t->apsd_reruns++;
		return 0;
	}
	if (reg != t->stuck_reg)
		t->regs[reg] = val;
	return 0;
}

static const struct regmap_config smb_test_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = SMB_TEST_BASE + 0xfff,
	.reg_read = smb_test_reg_read,
	.reg_write = smb_test_reg_write,
};

static int smb_test_iio_read(struct iio_dev *iio, struct iio_chan_spec const *chan,
			     int *val, int *val2, long mask)
{
	struct smb_test *t = *(struct smb_test **)iio_priv(iio);

	if (mask != IIO_CHAN_INFO_PROCESSED)
		return -EINVAL;
	if (t->vbus_uv < 0)
		return t->vbus_uv;
	*val = t->vbus_uv;
	return IIO_VAL_INT;
}

static const struct iio_info smb_test_iio_info = {
	.read_raw = smb_test_iio_read,
};

static const struct iio_chan_spec smb_test_iio_chan = {
	.type = IIO_VOLTAGE,
	.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
};

static void smb_test_cancel_work(void *data)
{
	struct smb_chip *chip = data;

	disable_delayed_work_sync(&chip->status_change_work);
	disable_delayed_work_sync(&chip->guard_work);
	alarm_cancel(&chip->guard_alarm);
}

/* A DCP is plugged in and the battery is being charged */
static int smb_test_init(struct kunit *test)
{
	struct power_supply_config cfg = {};
	struct smb_chip *chip;
	struct smb_test *t;
	struct device *dev;
	int i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;
	chip = &t->chip;

	dev = kunit_device_register(test, "smbx-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	for (i = 0; i < ARRAY_SIZE(smb_init_seq); i++)
		t->regs[smb_init_seq[i].addr] = smb_init_seq[i].val;
	/* Bits next to the ones direct charging changes */
	t->regs[USBIN_LOAD_CFG] = ICL_OVERRIDE_AFTER_APSD_BIT | BIT(1);
	t->regs[USBIN_AICL_OPTIONS_CFG] |= USBIN_AICL_HDC_EN_BIT;
	t->regs[INT_RT_STS] = USBIN_PLUGIN_RT_STS_BIT;
	t->regs[POWER_PATH_STATUS] = P_PATH_USE_USBIN_BIT |
				     P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT;
	t->regs[APSD_STATUS] = APSD_DTC_STATUS_DONE_BIT;
	t->regs[APSD_RESULT_STATUS] = DCP_CHARGER_BIT;
	memcpy(t->initial, t->regs, sizeof(t->regs));
	t->stuck_reg = -1;
	t->vbus_uv = 5000000;

	chip->dev = dev;
	chip->base = SMB_TEST_BASE;
	chip->dcp_current_ua = DCP_CURRENT_UA;
	chip->zone = -1;
	chip->end_threshold = 100;
	mutex_init(&chip->guard_lock);
	INIT_DELAYED_WORK(&chip->status_change_work, smb_status_change_work);
	INIT_DELAYED_WORK(&chip->guard_work, smb_guard_work);
	alarm_init(&chip->guard_alarm, ALARM_BOOTTIME, smb_guard_alarm);
	dev_set_drvdata(dev, chip);
	chip->regmap = devm_regmap_init(dev, NULL, t, &smb_test_regmap_config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, chip->regmap);

	t->iio = devm_iio_device_alloc(dev, sizeof(void *));
	KUNIT_ASSERT_NOT_NULL(test, t->iio);
	*(struct smb_test **)iio_priv(t->iio) = t;
	t->iio->info = &smb_test_iio_info;
	t->vbus_chan.indio_dev = t->iio;
	t->vbus_chan.channel = &smb_test_iio_chan;
	chip->usb_in_v_chan = &t->vbus_chan;
	chip->usb_in_i_chan = &t->vbus_chan;

	t->desc = smb_psy_desc;
	t->desc.name = "smbx-test";
	cfg.drv_data = chip;
	chip->chg_psy = devm_power_supply_register(dev, &t->desc, &cfg);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, chip->chg_psy);

	return devm_add_action_or_reset(dev, smb_test_cancel_work, chip);
}

static void smb_test_expect_unchanged(struct kunit *test)
{
	struct smb_test *t = test->priv;

	KUNIT_EXPECT_MEMEQ(test, t->regs, t->initial, sizeof(t->regs));
}

static void smb_test_start_stop(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct power_supply *psy = t->chip.chg_psy;
	union power_supply_propval val = { .intval = 1500000 };

	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(psy), 0);
	KUNIT_EXPECT_EQ(test, t->regs[CHARGING_ENABLE_CMD], 0);
	KUNIT_EXPECT_EQ(test, t->regs[USBIN_AICL_OPTIONS_CFG],
			SUSPEND_ON_COLLAPSE_USBIN_BIT | USBIN_AICL_HDC_EN_BIT |
			USBIN_AICL_EN_BIT | USBIN_HV_COLLAPSE_RESPONSE_BIT |
			USBIN_LV_COLLAPSE_RESPONSE_BIT);
	KUNIT_EXPECT_EQ(test, t->regs[USBIN_LOAD_CFG],
			ICL_OVERRIDE_AFTER_APSD_BIT | BIT(1) | BIT(0));
	/* The input stays connected */
	KUNIT_EXPECT_EQ(test, t->suspends, 0);

	/* Nobody else touches the charger now */
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy), -EBUSY);
	KUNIT_EXPECT_EQ(test, power_supply_set_property(psy,
				POWER_SUPPLY_PROP_CURRENT_MAX, &val), -EBUSY);
	KUNIT_EXPECT_EQ(test, power_supply_set_property(psy,
				POWER_SUPPLY_PROP_STATUS, &val), -EBUSY);
	smb_status_change_work(&t->chip.status_change_work.work);
	KUNIT_EXPECT_EQ(test, t->regs[USBIN_CURRENT_LIMIT_CFG], 0);

	qcom_smbx_direct_charge_stop(psy);
	smb_test_expect_unchanged(test);
	KUNIT_EXPECT_EQ(test, t->suspends, 0);
	KUNIT_EXPECT_EQ(test, t->apsd_reruns, 1);

	/* Back to normal */
	smb_status_change_work(&t->chip.status_change_work.work);
	KUNIT_EXPECT_EQ(test, t->regs[USBIN_CURRENT_LIMIT_CFG],
			DCP_CURRENT_UA / CURRENT_SCALE_FACTOR);

	/* A second stop is harmless */
	qcom_smbx_direct_charge_stop(psy);
	KUNIT_EXPECT_EQ(test, t->apsd_reruns, 1);
}

static int smb_test_get(struct smb_test *t, enum power_supply_property psp)
{
	union power_supply_propval val = { .intval = -1 };

	power_supply_get_property(t->chip.chg_psy, psp, &val);
	return val.intval;
}

/* The input is suspended then, but the battery is being charged */
static void smb_test_properties(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct power_supply *psy = t->chip.chg_psy;

	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(psy), 0);
	t->regs[POWER_PATH_STATUS] = P_PATH_USBIN_SUSPEND_STS_BIT;
	KUNIT_EXPECT_EQ(test, smb_test_get(t, POWER_SUPPLY_PROP_ONLINE), 1);
	KUNIT_EXPECT_EQ(test, smb_test_get(t, POWER_SUPPLY_PROP_STATUS),
			POWER_SUPPLY_STATUS_CHARGING);
	KUNIT_EXPECT_EQ(test, smb_test_get(t, POWER_SUPPLY_PROP_USB_TYPE),
			POWER_SUPPLY_USB_TYPE_DCP);

	t->regs[INT_RT_STS] = 0;
	KUNIT_EXPECT_EQ(test, smb_test_get(t, POWER_SUPPLY_PROP_ONLINE), 0);
	KUNIT_EXPECT_EQ(test, smb_test_get(t, POWER_SUPPLY_PROP_STATUS),
			POWER_SUPPLY_STATUS_DISCHARGING);
	KUNIT_EXPECT_EQ(test, smb_test_get(t, POWER_SUPPLY_PROP_USB_TYPE),
			POWER_SUPPLY_USB_TYPE_UNKNOWN);

	/* The registers count again */
	t->vbus_uv = 0;
	qcom_smbx_direct_charge_stop(psy);
	t->regs[INT_RT_STS] = USBIN_PLUGIN_RT_STS_BIT;
	KUNIT_EXPECT_EQ(test, smb_test_get(t, POWER_SUPPLY_PROP_ONLINE), 0);
}

/* One run of the worker, @ms after the last start of APSD */
static void smb_test_worker(struct smb_test *t, unsigned int ms)
{
	struct smb_chip *chip = &t->chip;

	cancel_delayed_work_sync(&chip->status_change_work);
	chip->apsd_start = jiffies - msecs_to_jiffies(ms);
	smb_status_change_work(&chip->status_change_work.work);
	cancel_delayed_work_sync(&chip->status_change_work);
}

/* After direct charging the adapter first looks like an SDP */
static void smb_test_apsd_retry(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct power_supply *psy = t->chip.chg_psy;
	int i;

	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(psy), 0);
	t->regs[APSD_RESULT_STATUS] = SDP_CHARGER_BIT;
	qcom_smbx_direct_charge_stop(psy);
	KUNIT_EXPECT_EQ(test, t->apsd_reruns, 1);

	/* The low limit in the meantime */
	smb_test_worker(t, 1500);
	smb_test_worker(t, 1500);
	KUNIT_EXPECT_EQ(test, t->apsd_reruns, 1);
	KUNIT_EXPECT_EQ(test, t->regs[USBIN_CURRENT_LIMIT_CFG],
			SDP_CURRENT_UA / CURRENT_SCALE_FACTOR);
	smb_test_worker(t, DIRECT_APSD_RETRY_MS + 100);
	KUNIT_EXPECT_EQ(test, t->apsd_reruns, 2);

	t->regs[APSD_RESULT_STATUS] = DCP_CHARGER_BIT;
	smb_test_worker(t, 1500);
	KUNIT_EXPECT_EQ(test, t->regs[USBIN_CURRENT_LIMIT_CFG],
			DCP_CURRENT_UA / CURRENT_SCALE_FACTOR);
	t->regs[APSD_RESULT_STATUS] = SDP_CHARGER_BIT;
	smb_test_worker(t, DIRECT_APSD_RETRY_MS + 100);
	KUNIT_EXPECT_EQ(test, t->apsd_reruns, 2);

	/* Not forever */
	t->regs[APSD_RESULT_STATUS] = DCP_CHARGER_BIT;
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(psy), 0);
	t->regs[APSD_RESULT_STATUS] = SDP_CHARGER_BIT;
	qcom_smbx_direct_charge_stop(psy);
	for (i = 0; i < 10; i++)
		smb_test_worker(t, DIRECT_APSD_RETRY_MS + 100);
	KUNIT_EXPECT_EQ(test, t->apsd_reruns, 3 + DIRECT_APSD_RETRIES);
	KUNIT_EXPECT_EQ(test, t->regs[USBIN_CURRENT_LIMIT_CFG],
			SDP_CURRENT_UA / CURRENT_SCALE_FACTOR);

	/* Another source may well be an SDP */
	t->regs[APSD_RESULT_STATUS] = DCP_CHARGER_BIT;
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(psy), 0);
	t->regs[APSD_RESULT_STATUS] = SDP_CHARGER_BIT;
	qcom_smbx_direct_charge_stop(psy);
	smb_test_worker(t, 1500);
	t->apsd_reruns = 0;
	set_bit(SMB_EVENT_PLUGIN, &t->chip.events);
	for (i = 0; i < 3; i++)
		smb_test_worker(t, DIRECT_APSD_RETRY_MS + 100);
	KUNIT_EXPECT_EQ(test, t->apsd_reruns, 0);
}

static void smb_test_refuse(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct power_supply *psy = t->chip.chg_psy;

	t->regs[APSD_RESULT_STATUS] = SDP_CHARGER_BIT;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy), -ENODEV);
	t->regs[APSD_RESULT_STATUS] = CDP_CHARGER_BIT;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy), -ENODEV);
	t->regs[APSD_STATUS] = 0;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy), -EAGAIN);
	t->regs[APSD_STATUS] = APSD_DTC_STATUS_DONE_BIT;
	t->regs[APSD_RESULT_STATUS] = DCP_CHARGER_BIT;

	t->regs[CMD_OTG] = OTG_EN_BIT;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy), -EBUSY);
	t->regs[CMD_OTG] = 0;

	t->regs[BATTERY_CHARGER_STATUS_2] = CHARGER_ERROR_STATUS_BAT_OV_BIT;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy), -ERANGE);
	t->regs[BATTERY_CHARGER_STATUS_2] = 0;

	t->vbus_uv = DIRECT_VBUS_MAX_UV + 1;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy), -ERANGE);
	t->vbus_uv = -EIO;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy), -EIO);

	smb_test_expect_unchanged(test);
}

/* The same checks while the battery is charged directly */
static void smb_test_check(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct power_supply *psy = t->chip.chg_psy;

	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), 0);
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(psy), 0);

	/* VBUS at the battery voltage, the input is suspended by it */
	t->regs[POWER_PATH_STATUS] = P_PATH_USBIN_SUSPEND_STS_BIT;
	t->vbus_uv = 3900000;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), 0);
	t->vbus_uv = -EIO;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), 0);

	t->vbus_uv = DIRECT_VBUS_MAX_UV + 1;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), -ERANGE);
	t->vbus_uv = 5000000;
	t->regs[INT_RT_STS] |= USBIN_OV_RT_STS_BIT;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), -ERANGE);
}

/* A register that does not take its value: everything back as it was */
static void smb_test_rollback(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct power_supply *psy = t->chip.chg_psy;

	t->stuck_reg = USBIN_LOAD_CFG;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy), -EIO);
	smb_test_expect_unchanged(test);

	t->stuck_reg = CHARGING_ENABLE_CMD;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy), -EIO);
	smb_test_expect_unchanged(test);

	t->stuck_reg = -1;
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy), 0);
	qcom_smbx_direct_charge_stop(psy);
}

static void smb_test_reverse_boost(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct power_supply *psy = t->chip.chg_psy;

	/* VBUS is there but not used */
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(psy), 0);
	t->regs[POWER_PATH_STATUS] = 0;
	t->vbus_uv = 4000000;
	qcom_smbx_direct_charge_stop(psy);
	KUNIT_EXPECT_EQ(test, t->suspends, 1);
	KUNIT_EXPECT_EQ(test, t->regs[USBIN_CMD_IL], 0);
	KUNIT_EXPECT_EQ(test, t->regs[CHARGING_ENABLE_CMD], CHARGING_ENABLE_CMD_BIT);

	/* Unplugged */
	t->regs[POWER_PATH_STATUS] = t->initial[POWER_PATH_STATUS];
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(psy), 0);
	t->regs[POWER_PATH_STATUS] = 0;
	t->regs[INT_RT_STS] = 0;
	t->vbus_uv = 0;
	qcom_smbx_direct_charge_stop(psy);
	KUNIT_EXPECT_EQ(test, t->suspends, 1);
	KUNIT_EXPECT_EQ(test, t->apsd_reruns, 1);
	KUNIT_EXPECT_EQ(test, t->regs[CHARGING_ENABLE_CMD], CHARGING_ENABLE_CMD_BIT);
}

static struct kunit_case smb_test_cases[] = {
	KUNIT_CASE(smb_test_start_stop),
	KUNIT_CASE(smb_test_properties),
	KUNIT_CASE(smb_test_apsd_retry),
	KUNIT_CASE(smb_test_refuse),
	KUNIT_CASE(smb_test_check),
	KUNIT_CASE(smb_test_rollback),
	KUNIT_CASE_SLOW(smb_test_reverse_boost),
	{}
};

static struct kunit_suite smb_test_suite = {
	.name = "qcom_smbx_direct_charge",
	.init = smb_test_init,
	.test_cases = smb_test_cases,
};
kunit_test_suite(smb_test_suite);

/* ---- With temperature zones and a bq27411 ---- */

static int smb_test_i2c_xfer(struct i2c_adapter *adapter, struct i2c_msg *msgs,
			     int num)
{
	struct smb_test *t = i2c_get_adapdata(adapter);
	int val = 0, i;

	if (num != 2 || !(msgs[1].flags & I2C_M_RD))
		return num;

	switch (msgs[0].buf[0]) {
	case 0x02:
		val = t->temp + 2731;
		break;
	case 0x04:
		val = t->vbat_mv;
		break;
	case 0x1c:
		val = t->capacity;
		break;
	}
	for (i = 0; i < msgs[1].len; i++)
		msgs[1].buf[i] = i < 2 ? val >> (8 * i) : 0;

	return num;
}

static u32 smb_test_i2c_functionality(struct i2c_adapter *adapter)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm smb_test_i2c_algo = {
	.master_xfer = smb_test_i2c_xfer,
	.functionality = smb_test_i2c_functionality,
};

static void smb_test_remove_adapter(void *data)
{
	i2c_del_adapter(data);
}

static void smb_test_remove_guard(void *data)
{
	struct smb_chip *chip = data;

	power_supply_unregister_extension(chip->gauge, &smb_battery_ext);
	smb_test_cancel_work(chip);
}

/* The guard only runs when a test calls it, until @guard_ready is set */
static int smb_guard_test_init(struct kunit *test)
{
	static const struct smb_zone zones[] = {
		{ INT_MIN },
		{ 0, 500000, 4400000 },
		{ 160, 2000000, 4400000 },
		{ 450 },
	};
	struct i2c_board_info gauge_info = { I2C_BOARD_INFO("bq27411", 0x55) };
	struct bq27xxx_device_info *di;
	struct i2c_client *client;
	struct smb_chip *chip;
	struct smb_test *t;
	int ret;

	ret = smb_test_init(test);
	if (ret)
		return ret;
	t = test->priv;
	chip = &t->chip;

	t->temp = 250;
	t->capacity = 50;
	t->vbat_mv = 3900;
	t->adapter.owner = THIS_MODULE;
	t->adapter.algo = &smb_test_i2c_algo;
	strscpy(t->adapter.name, "smbx-test");
	i2c_set_adapdata(&t->adapter, t);
	KUNIT_ASSERT_EQ(test, i2c_add_adapter(&t->adapter), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, smb_test_remove_adapter,
							&t->adapter), 0);
	client = i2c_new_client_device(&t->adapter, &gauge_info);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, client);
	di = i2c_get_clientdata(client);
	KUNIT_ASSERT_NOT_NULL(test, di);

	memcpy(t->zones, zones, sizeof(zones));
	chip->zones = t->zones;
	chip->num_zones = ARRAY_SIZE(t->zones);
	chip->idle_limits = zones[1];
	chip->max_current_ua = 2000000;
	chip->gauge = di->bat;
	KUNIT_ASSERT_EQ(test, power_supply_register_extension(chip->gauge,
					&smb_battery_ext, chip->dev, chip), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, smb_test_remove_guard,
							chip), 0);
	platform_set_drvdata(&t->pdev, chip);

	/* Nothing is known before the first run */
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_check(chip->chg_psy), -ENODATA);
	KUNIT_ASSERT_TRUE(test, smb_guard_run(chip, false));
	KUNIT_ASSERT_TRUE(test, chip->charging);
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_check(chip->chg_psy), 0);

	return 0;
}

static u8 smb_test_enabled(struct smb_test *t)
{
	return t->regs[CHARGING_ENABLE_CMD] & CHARGING_ENABLE_CMD_BIT;
}

/* The values of the simulated gauge, without waiting for its driver */
static void smb_test_battery(struct smb_test *t, int temp, int capacity)
{
	struct bq27xxx_device_info *di = power_supply_get_drvdata(t->chip.gauge);

	t->temp = temp;
	t->capacity = capacity;
	if (di->bus_held)
		bq27xxx_battery_refresh(t->chip.gauge);
	else
		bq27xxx_battery_update(di);
}

static void smb_test_set_threshold(struct smb_test *t,
				   enum power_supply_property psp, int percent)
{
	union power_supply_propval val = { .intval = percent };

	KUNIT_EXPECT_EQ(kunit_get_current_test(),
			power_supply_set_property(t->chip.gauge, psp, &val), 0);
}

/* Everything that keeps the charger from charging counts, before and during */
static void smb_guard_test_check(struct kunit *test)
{
	struct thermal_cooling_device cdev = {};
	struct smb_test *t = test->priv;
	struct smb_chip *chip = &t->chip;
	struct power_supply *psy = chip->chg_psy;
	int pass, hold;

	cdev.devdata = chip;
	for (pass = 0; pass < 2; pass++) {
		for (hold = 0; hold < SMB_HOLD_COUNT; hold++) {
			set_bit(hold, &chip->holds);
			KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), -EPERM);
			if (!pass)
				KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(psy),
						-EPERM);
			clear_bit(hold, &chip->holds);
		}

		KUNIT_EXPECT_EQ(test, smb_cooling_set_cur(&cdev, 1), 0);
		KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), -EPERM);
		KUNIT_EXPECT_EQ(test, smb_cooling_set_cur(&cdev, 0), 0);

		/* Before the guard has seen the new threshold */
		smb_test_set_threshold(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD, 50);
		KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), -EPERM);
		smb_test_set_threshold(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD, 51);
		KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), 0);
		smb_test_set_threshold(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD, 100);

		/* The temperature, as the guard finds it */
		smb_test_battery(t, 460, 50);
		smb_guard_run(chip, false);
		KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), -EPERM);
		smb_test_battery(t, -500, 50);
		smb_guard_run(chip, false);
		KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), -ENODATA);
		smb_test_battery(t, 250, 50);
		smb_guard_run(chip, false);
		KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(psy), 0);

		if (!pass)
			KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(psy), 0);
	}
	qcom_smbx_direct_charge_stop(psy);
}

/* During direct charging the guard goes on, but leaves the charger alone */
static void smb_guard_test_no_writes(struct kunit *test)
{
	struct thermal_cooling_device cdev = {};
	struct smb_test *t = test->priv;
	struct smb_chip *chip = &t->chip;
	static const int temps[] = { 250, 100, -100, 460, 250 };
	int i;

	cdev.devdata = chip;
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(chip->chg_psy), 0);
	KUNIT_EXPECT_FALSE(test, chip->charging);
	memcpy(t->initial, t->regs, sizeof(t->regs));

	/* VBUS at the battery voltage does not count as unplugged */
	t->regs[INT_RT_STS] = 0;
	t->initial[INT_RT_STS] = 0;
	for (i = 0; i < ARRAY_SIZE(temps); i++) {
		smb_test_battery(t, temps[i], 50);
		KUNIT_EXPECT_TRUE(test, smb_guard_run(chip, false));
		KUNIT_EXPECT_EQ(test, chip->zone, smb_guard_find_zone(chip, temps[i]));
		KUNIT_EXPECT_EQ(test, !!chip->holds, !chip->zones[chip->zone].current_ua);
		KUNIT_EXPECT_EQ(test, smb_cooling_set_cur(&cdev, 1 + i % 2), 0);
		smb_status_change_work(&chip->status_change_work.work);
		smb_test_expect_unchanged(test);
	}

	qcom_smbx_direct_charge_stop(chip->chg_psy);
}

/* After it the charger stays off until the guard has checked the battery */
static void smb_guard_test_stop(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct smb_chip *chip = &t->chip;
	u8 aicl = t->regs[USBIN_AICL_OPTIONS_CFG];

	/* It got colder in the meantime */
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(chip->chg_psy), 0);
	KUNIT_EXPECT_FALSE(test, smb_test_enabled(t));
	smb_test_battery(t, 100, 60);
	qcom_smbx_direct_charge_stop(chip->chg_psy);
	KUNIT_EXPECT_FALSE(test, smb_test_enabled(t));
	KUNIT_EXPECT_EQ(test, t->regs[USBIN_AICL_OPTIONS_CFG], aicl);
	smb_guard_run(chip, false);
	KUNIT_EXPECT_TRUE(test, smb_test_enabled(t));
	KUNIT_EXPECT_EQ(test, t->regs[FAST_CHARGE_CURRENT_CFG],
			500000 / CURRENT_SCALE_FACTOR);

	/* The threshold has been reached */
	smb_test_battery(t, 250, 60);
	smb_guard_run(chip, false);
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(chip->chg_psy), 0);
	smb_test_battery(t, 250, 80);
	smb_test_set_threshold(t, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD, 80);
	qcom_smbx_direct_charge_stop(chip->chg_psy);
	smb_guard_run(chip, false);
	KUNIT_EXPECT_FALSE(test, smb_test_enabled(t));

	/* By itself, once the guard is up */
	smp_store_release(&chip->guard_ready, true);
	smb_test_battery(t, 250, 70);
	KUNIT_ASSERT_EQ(test, smb_guard_run(chip, false), true);
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(chip->chg_psy), 0);
	qcom_smbx_direct_charge_stop(chip->chg_psy);
	msleep(200);
	KUNIT_EXPECT_TRUE(test, smb_test_enabled(t));
}

static void smb_guard_test_sleep(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct smb_chip *chip = &t->chip;

	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(chip->chg_psy), 0);
	KUNIT_EXPECT_EQ(test, smb_suspend(chip->dev), -EBUSY);
	KUNIT_EXPECT_TRUE(test, chip->direct_charge);
	KUNIT_EXPECT_FALSE(test, smb_test_enabled(t));

	qcom_smbx_direct_charge_stop(chip->chg_psy);
	KUNIT_EXPECT_EQ(test, smb_suspend(chip->dev), 0);
	KUNIT_EXPECT_EQ(test, smb_resume(chip->dev), 0);
	KUNIT_EXPECT_TRUE(test, smb_test_enabled(t));
}

/* Normally the driver of the direct charger has ended it before */
static void smb_guard_test_shutdown(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct smb_chip *chip = &t->chip;

	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(chip->chg_psy), 0);
	smb_shutdown(&t->pdev);
	KUNIT_EXPECT_FALSE(test, smb_test_enabled(t));
	qcom_smbx_direct_charge_stop(chip->chg_psy);
	KUNIT_EXPECT_FALSE(test, smb_test_enabled(t));
}

/* Without a refresh the temperature in memory must not count for long */
static void smb_guard_test_stale(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct smb_chip *chip = &t->chip;
	union power_supply_propval val;

	KUNIT_ASSERT_EQ(test, bq27xxx_battery_hold_bus(chip->gauge), 0);
	KUNIT_ASSERT_EQ(test, qcom_smbx_direct_charge_start(chip->chg_psy), 0);
	t->temp = 460;

	msleep(15000);
	smb_guard_run(chip, false);
	KUNIT_EXPECT_EQ(test, chip->zone, 2);
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(chip->chg_psy), 0);

	msleep(5500);
	KUNIT_EXPECT_EQ(test, power_supply_get_property(chip->gauge,
					POWER_SUPPLY_PROP_TEMP, &val), -ENODATA);
	KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(chip->chg_psy), -ENODATA);
	smb_guard_run(chip, false);
	KUNIT_EXPECT_EQ(test, chip->zone, -1);
	KUNIT_EXPECT_TRUE(test, test_bit(SMB_HOLD_TEMP, &chip->holds));

	/* A refresh ends this, and the bus belongs to the driver again after it */
	KUNIT_EXPECT_EQ(test, bq27xxx_battery_refresh(chip->gauge), 0);
	smb_guard_run(chip, false);
	KUNIT_EXPECT_EQ(test, chip->zone, 3);
	bq27xxx_battery_release_bus(chip->gauge);
	qcom_smbx_direct_charge_stop(chip->chg_psy);
	smb_guard_run(chip, false);
	KUNIT_EXPECT_FALSE(test, smb_test_enabled(t));
}

struct smb_test_noise {
	struct work_struct work;
	struct smb_test *t;
	bool stop;
	unsigned int rounds;
};

/* What user space and the thermal framework do at any time */
static void smb_test_noise_work(struct work_struct *work)
{
	struct smb_test_noise *noise = container_of(work, struct smb_test_noise, work);
	struct thermal_cooling_device cdev = { .devdata = &noise->t->chip };
	struct power_supply *gauge = noise->t->chip.gauge;
	struct power_supply *psy = noise->t->chip.chg_psy;
	union power_supply_propval val;

	while (!READ_ONCE(noise->stop)) {
		val.intval = 90 + noise->rounds++ % 10;
		power_supply_set_property(gauge,
			POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD, &val);
		power_supply_get_property(gauge,
			POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD, &val);
		power_supply_get_property(gauge, POWER_SUPPLY_PROP_TEMP, &val);
		power_supply_get_property(psy, POWER_SUPPLY_PROP_HEALTH, &val);
		smb_cooling_set_cur(&cdev, 0);
		mod_delayed_work(system_percpu_wq,
				 &noise->t->chip.status_change_work, 0);
		usleep_range(500, 1000);
	}
}

/* For lockdep: all users of the locks of the charger and the gauge at once */
static void smb_guard_test_locking(struct kunit *test)
{
	struct smb_test *t = test->priv;
	struct smb_chip *chip = &t->chip;
	struct smb_test_noise *noise;
	int i, j;

	noise = kunit_kzalloc(test, sizeof(*noise), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, noise);
	noise->t = t;
	INIT_WORK(&noise->work, smb_test_noise_work);
	smp_store_release(&chip->guard_ready, true);
	queue_work(system_long_wq, &noise->work);

	for (i = 0; i < 50; i++) {
		KUNIT_EXPECT_EQ(test, bq27xxx_battery_hold_bus(chip->gauge), 0);
		KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_start(chip->chg_psy), 0);
		for (j = 0; j < 5; j++) {
			KUNIT_EXPECT_EQ(test, bq27xxx_battery_refresh(chip->gauge), 0);
			KUNIT_EXPECT_EQ(test, qcom_smbx_direct_charge_check(chip->chg_psy), 0);
			KUNIT_EXPECT_FALSE(test, smb_test_enabled(t));
			usleep_range(1000, 2000);
		}
		bq27xxx_battery_release_bus(chip->gauge);
		qcom_smbx_direct_charge_stop(chip->chg_psy);
		usleep_range(1000, 2000);
	}

	WRITE_ONCE(noise->stop, true);
	flush_work(&noise->work);
	KUNIT_EXPECT_GT(test, noise->rounds, 50);
	msleep(200);
	KUNIT_EXPECT_TRUE(test, smb_test_enabled(t));
}

static struct kunit_case smb_guard_test_cases[] = {
	KUNIT_CASE(smb_guard_test_check),
	KUNIT_CASE(smb_guard_test_no_writes),
	KUNIT_CASE(smb_guard_test_stop),
	KUNIT_CASE(smb_guard_test_sleep),
	KUNIT_CASE(smb_guard_test_shutdown),
	KUNIT_CASE_SLOW(smb_guard_test_stale),
	KUNIT_CASE_SLOW(smb_guard_test_locking),
	{}
};

static struct kunit_suite smb_guard_test_suite = {
	.name = "qcom_smbx_guard",
	.init = smb_guard_test_init,
	.test_cases = smb_guard_test_cases,
};
kunit_test_suite(smb_guard_test_suite);
