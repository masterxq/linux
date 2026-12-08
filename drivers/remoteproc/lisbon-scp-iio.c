// SPDX-License-Identifier: GPL-2.0-only
/*
 * IIO devices for the sensors behind the SCP sensor hub of the Motorola Moto G60s
 * (lisbon, MT6785).
 *
 * Binds to the auxiliary device "lisbon_scp_hub.iio" that lisbon-scp-hub adds once the hub is set
 * up, so udev loads this module through its alias. One IIO device per hub sensor that
 * lisbon-scp-hub found: accelerometer and gyroscope (InvenSense ICM-4N607), magnetometer
 * (Memsic MMC5603), light and proximity (ams TMD2755).
 *
 * Two ways to read a sensor:
 *  - sysfs: reading a channel enables the sensor in the hub (lisbon-scp-hub disables it again
 *    after idle_ms without reads) and returns its newest sample.
 *  - buffer: while the buffer is enabled the sensor stays enabled and every sample the hub
 *    sends goes to the buffer, all axes of one sample in one scan, with the time the hub took
 *    the sample as timestamp. The hub pushes the samples itself at the sampling frequency, so
 *    there is no trigger. buffer/hwfifo_timeout lets the hub hold the samples back in its FIFO
 *    for up to that long, so the AP is woken less often.
 * The sampling frequency of the accelerometer, gyroscope and magnetometer is the rate of the
 * sensor in the hub, for both ways; light and proximity report on change.
 *
 * Units of the hub (scale constants of the SCP firmware, see lisbon-scp-hub.h): the
 * firmware converts its float samples with * 1000 (accelerometer, m/s^2), * 100
 * (magnetometer, uT) and * 57.29578 * 131000 (gyroscope, rad/s), so the scales are
 * 0.001 m/s^2, 1/7505747 rad/s and 0.0001 gauss. Light is in lux (vendor HAL takes the
 * value as is). The hub delivers the axes already turned into the device frame (Android
 * convention, which is also the one of Documentation/devicetree/bindings/iio/mount-matrix.txt:
 * flat, display up: z = +9.8 m/s^2; upright: y = +9.8 m/s^2).
 *
 * Mount matrix: "mount-matrix" of the child nodes accelerometer, gyroscope and magnetometer
 * of the "sensor-hub" node (the node of the hub device), identity without them.
 * iio-sensor-proxy, the user of the accelerometer, takes in_mount_matrix and wants the
 * x and y with the opposite sign (upright: y < 0) and z as delivered (screen up: z > 0),
 * so the lisbon DT turns the accelerometer by 180 degrees about z.
 */

#include <linux/auxiliary_bus.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/iio/sysfs.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/sysfs.h>
#include <linux/time64.h>
#include <linux/timekeeping.h>
#include <linux/units.h>

#include "lisbon-scp-hub.h"

/*
 * The hub reports the distance of the proximity sensor in cm as an integer (event value 1,
 * "oneshot"); far is the maximum range (5 on lisbon). IIO wants larger = closer, so by
 * default in_proximity_raw is 0 at prox_far and 10 otherwise, with nearlevel 5.
 */
static unsigned int prox_index = 1;
module_param(prox_index, uint, 0644);
MODULE_PARM_DESC(prox_index, "value of the proximity event shown as in_proximity_raw (0..7)");

static int prox_far = 5;
module_param(prox_far, int, 0644);
MODULE_PARM_DESC(prox_far, "in_proximity_raw is 0 when the value equals this, else 10 (INT_MIN: value as is)");

static unsigned int prox_nearlevel = 5;
module_param(prox_nearlevel, uint, 0644);
MODULE_PARM_DESC(prox_nearlevel, "in_proximity_nearlevel (raw value from which on an object is near)");

#define LSCP_PROX_NEAR_RAW	10
#define LSCP_AXES		3
/* rates of the hub are Hz * 1024 */
#define LSCP_RATE_HZ		1024
/* longest buffer/hwfifo_timeout: the samples of 10 s at 400 Hz fit the FIFO of the hub */
#define LSCP_MAX_LATENCY_S	10

struct lscp_iio {
	enum lisbon_scp_sensor id;
	struct iio_mount_matrix orientation;
	/* one scan, written only by the push path of the hub (one sample at a time) */
	struct {
		s32 v[LSCP_AXES];
		aligned_s64 timestamp;
	} scan;
};

static const struct iio_mount_matrix *lscp_mount_matrix(const struct iio_dev *indio_dev,
							const struct iio_chan_spec *chan)
{
	const struct lscp_iio *d = iio_priv(indio_dev);

	return &d->orientation;
}

static const struct iio_chan_spec_ext_info lscp_vec_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, lscp_mount_matrix),
	{ }
};

static ssize_t lscp_nearlevel(struct iio_dev *indio_dev, uintptr_t priv,
			      const struct iio_chan_spec *chan, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(prox_nearlevel));
}

static const struct iio_chan_spec_ext_info lscp_prox_ext_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = lscp_nearlevel,
	},
	{ }
};

/* the hub sends 32 bit integers */
#define LSCP_SCAN_TYPE {						\
	.sign = 's',							\
	.realbits = 32,							\
	.storagebits = 32,						\
	.endianness = IIO_CPU,						\
}

#define LSCP_AXIS(_type, _axis, _idx) {					\
	.type = _type,							\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.info_mask_shared_by_all_available = BIT(IIO_CHAN_INFO_SAMP_FREQ), \
	.ext_info = lscp_vec_ext_info,					\
	.scan_index = _idx,						\
	.scan_type = LSCP_SCAN_TYPE,					\
}

static const struct iio_chan_spec lscp_accel_channels[] = {
	LSCP_AXIS(IIO_ACCEL, X, 0),
	LSCP_AXIS(IIO_ACCEL, Y, 1),
	LSCP_AXIS(IIO_ACCEL, Z, 2),
	IIO_CHAN_SOFT_TIMESTAMP(LSCP_AXES),
};

static const struct iio_chan_spec lscp_gyro_channels[] = {
	LSCP_AXIS(IIO_ANGL_VEL, X, 0),
	LSCP_AXIS(IIO_ANGL_VEL, Y, 1),
	LSCP_AXIS(IIO_ANGL_VEL, Z, 2),
	IIO_CHAN_SOFT_TIMESTAMP(LSCP_AXES),
};

static const struct iio_chan_spec lscp_magn_channels[] = {
	LSCP_AXIS(IIO_MAGN, X, 0),
	LSCP_AXIS(IIO_MAGN, Y, 1),
	LSCP_AXIS(IIO_MAGN, Z, 2),
	IIO_CHAN_SOFT_TIMESTAMP(LSCP_AXES),
};

static const struct iio_chan_spec lscp_light_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
		.scan_index = 0,
		.scan_type = LSCP_SCAN_TYPE,
	},
	IIO_CHAN_SOFT_TIMESTAMP(1),
};

static const struct iio_chan_spec lscp_prox_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.ext_info = lscp_prox_ext_info,
		.scan_index = 0,
		.scan_type = LSCP_SCAN_TYPE,
	},
	IIO_CHAN_SOFT_TIMESTAMP(1),
};

/* every sample of the hub has all values: the core picks the enabled ones */
static const unsigned long lscp_vec_scan_masks[] = { GENMASK(LSCP_AXES - 1, 0), 0 };
static const unsigned long lscp_one_scan_masks[] = { BIT(0), 0 };

/* sampling frequencies (Hz, uHz) the hub delivers exactly */
static const int lscp_imu_freqs[] = {
	1, 562500, 3, 125000, 5, 0, 6, 250000, 10, 0, 12, 500000,
	25, 0, 50, 0, 100, 0, 200, 0, 400, 0,
};

static const int lscp_magn_freqs[] = { 5, 0, 10, 0, 50, 0, 100, 0 };

static const struct {
	const char *name;
	const struct iio_chan_spec *channels;
	unsigned int num_channels;
	const unsigned long *scan_masks;
	/* scale numerator/denominator, 0 = no scale */
	int scale[2];
	/* sampling frequencies, NULL for on-change sensors */
	const int *freqs;
	unsigned int num_freqs;
	/* child of the sensor-hub DT node with the mount matrix */
	const char *node;
} lscp_desc[LISBON_SCP_NUM_SENSORS] = {
	[LISBON_SCP_ACCEL] = { "lisbon-scp-accel", lscp_accel_channels,
			       ARRAY_SIZE(lscp_accel_channels), lscp_vec_scan_masks, { 1, 1000 },
			       lscp_imu_freqs, ARRAY_SIZE(lscp_imu_freqs), "accelerometer" },
	[LISBON_SCP_GYRO] = { "lisbon-scp-gyro", lscp_gyro_channels,
			      ARRAY_SIZE(lscp_gyro_channels), lscp_vec_scan_masks, { 1, 7505747 },
			      lscp_imu_freqs, ARRAY_SIZE(lscp_imu_freqs), "gyroscope" },
	[LISBON_SCP_MAG] = { "lisbon-scp-magn", lscp_magn_channels,
			     ARRAY_SIZE(lscp_magn_channels), lscp_vec_scan_masks, { 1, 10000 },
			     lscp_magn_freqs, ARRAY_SIZE(lscp_magn_freqs), "magnetometer" },
	[LISBON_SCP_LIGHT] = { "lisbon-scp-light", lscp_light_channels,
			       ARRAY_SIZE(lscp_light_channels), lscp_one_scan_masks },
	[LISBON_SCP_PROX] = { "lisbon-scp-prox", lscp_prox_channels,
			      ARRAY_SIZE(lscp_prox_channels), lscp_one_scan_masks },
};

static int lscp_prox_value(const struct lisbon_scp_sample *s)
{
	unsigned int idx = min_t(unsigned int, READ_ONCE(prox_index), ARRAY_SIZE(s->v) - 1);
	int far = READ_ONCE(prox_far);

	if (far == INT_MIN)
		return s->v[idx];
	return s->v[idx] == far ? 0 : LSCP_PROX_NEAR_RAW;
}

static int lscp_read_raw(struct iio_dev *indio_dev, struct iio_chan_spec const *chan,
			 int *val, int *val2, long mask)
{
	struct lscp_iio *d = iio_priv(indio_dev);
	struct lisbon_scp_sample s;
	u32 rate;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		if (!lscp_desc[d->id].scale[1])
			return -EINVAL;
		*val = lscp_desc[d->id].scale[0];
		*val2 = lscp_desc[d->id].scale[1];
		return IIO_VAL_FRACTIONAL;
	case IIO_CHAN_INFO_SAMP_FREQ:
		rate = lisbon_scp_hub_get_rate(d->id);
		*val = rate / LSCP_RATE_HZ;
		*val2 = (rate % LSCP_RATE_HZ) * MICROHZ_PER_HZ / LSCP_RATE_HZ;
		return IIO_VAL_INT_PLUS_MICRO;
	case IIO_CHAN_INFO_RAW:
	case IIO_CHAN_INFO_PROCESSED:
		/*
		 * Allowed with the buffer enabled too: the sensor is on then and the read
		 * returns the newest sample without changing anything in the hub.
		 */
		ret = lisbon_scp_hub_read(d->id, &s);
		if (ret)
			return ret;
		if (d->id == LISBON_SCP_PROX)
			*val = lscp_prox_value(&s);
		else
			*val = s.v[chan->scan_index];
		return IIO_VAL_INT;
	}

	return -EINVAL;
}

static int lscp_write_raw(struct iio_dev *indio_dev, struct iio_chan_spec const *chan,
			  int val, int val2, long mask)
{
	struct lscp_iio *d = iio_priv(indio_dev);
	const int *freqs = lscp_desc[d->id].freqs;
	unsigned int i;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ || !freqs)
		return -EINVAL;

	for (i = 0; i < lscp_desc[d->id].num_freqs; i += 2)
		if (freqs[i] == val && freqs[i + 1] == val2)
			return lisbon_scp_hub_set_rate(d->id, val * LSCP_RATE_HZ +
						       div_u64((u64)val2 * LSCP_RATE_HZ,
							       MICROHZ_PER_HZ));

	return -EINVAL;
}

static int lscp_read_avail(struct iio_dev *indio_dev, struct iio_chan_spec const *chan,
			   const int **vals, int *type, int *length, long mask)
{
	struct lscp_iio *d = iio_priv(indio_dev);

	if (mask != IIO_CHAN_INFO_SAMP_FREQ || !lscp_desc[d->id].freqs)
		return -EINVAL;

	*vals = lscp_desc[d->id].freqs;
	*length = lscp_desc[d->id].num_freqs;
	*type = IIO_VAL_INT_PLUS_MICRO;
	return IIO_AVAIL_LIST;
}

static const struct iio_info lscp_info = {
	.read_raw = lscp_read_raw,
	.write_raw = lscp_write_raw,
	.read_avail = lscp_read_avail,
};

/* time of the sample on the clock of the IIO device */
static s64 lscp_timestamp(struct iio_dev *indio_dev, s64 boottime)
{
	if (!boottime)
		return iio_get_time_ns(indio_dev);
	if (iio_device_get_clock(indio_dev) == CLOCK_BOOTTIME)
		return boottime;
	return iio_get_time_ns(indio_dev) - (ktime_get_boottime_ns() - boottime);
}

/* stream consumer: called by the hub for each sample, in atomic context */
static void lscp_push(void *priv, const struct lisbon_scp_sample *s)
{
	struct iio_dev *indio_dev = priv;
	struct lscp_iio *d = iio_priv(indio_dev);
	unsigned int i;

	if (d->id == LISBON_SCP_PROX) {
		d->scan.v[0] = lscp_prox_value(s);
	} else {
		for (i = 0; i < LSCP_AXES; i++)
			d->scan.v[i] = s->v[i];
	}
	iio_push_to_buffers_with_ts(indio_dev, &d->scan, sizeof(d->scan),
				    lscp_timestamp(indio_dev, s->time_ns));
}

static int lscp_buffer_postenable(struct iio_dev *indio_dev)
{
	struct lscp_iio *d = iio_priv(indio_dev);

	return lisbon_scp_hub_stream_start(d->id, lscp_push, indio_dev);
}

static int lscp_buffer_predisable(struct iio_dev *indio_dev)
{
	struct lscp_iio *d = iio_priv(indio_dev);

	lisbon_scp_hub_stream_stop(d->id);
	return 0;
}

static const struct iio_buffer_setup_ops lscp_buffer_ops = {
	.postenable = lscp_buffer_postenable,
	.predisable = lscp_buffer_predisable,
};

/* buffer/hwfifo_timeout: latency of the hub in seconds */
static ssize_t hwfifo_timeout_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	struct lscp_iio *d = iio_priv(dev_to_iio_dev(dev));
	u64 latency = lisbon_scp_hub_get_latency(d->id);
	u32 rem;
	u64 sec = div_u64_rem(latency, NSEC_PER_SEC, &rem);

	return sysfs_emit(buf, "%llu.%06u\n", sec, rem / (u32)NSEC_PER_USEC);
}

static ssize_t hwfifo_timeout_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t len)
{
	struct lscp_iio *d = iio_priv(dev_to_iio_dev(dev));
	int sec, usec, ret;

	ret = iio_str_to_fixpoint(buf, USEC_PER_SEC / 10, &sec, &usec);
	if (ret)
		return ret;
	if (sec < 0 || usec < 0 || sec > LSCP_MAX_LATENCY_S ||
	    (sec == LSCP_MAX_LATENCY_S && usec))
		return -EINVAL;

	ret = lisbon_scp_hub_set_latency(d->id, (u64)sec * NSEC_PER_SEC +
					 (u64)usec * NSEC_PER_USEC);

	return ret ? ret : len;
}

static IIO_DEVICE_ATTR_RW(hwfifo_timeout, 0);

static const struct iio_dev_attr *lscp_fifo_attrs[] = {
	&iio_dev_attr_hwfifo_timeout,
	NULL
};

static void lscp_put_node(void *node)
{
	fwnode_handle_put(node);
}

/* mount matrix from the DT node of the sensor (identity without node or property) */
static int lscp_orientation(struct device *parent, struct iio_dev *indio_dev,
			    enum lisbon_scp_sensor id)
{
	struct lscp_iio *d = iio_priv(indio_dev);
	struct fwnode_handle *hub = dev_fwnode(parent->parent);
	struct fwnode_handle *node = NULL;
	int ret;

	if (hub && lscp_desc[id].node)
		node = fwnode_get_named_child_node(hub, lscp_desc[id].node);
	if (node) {
		ret = devm_add_action_or_reset(parent, lscp_put_node, node);
		if (ret)
			return ret;
		device_set_node(&indio_dev->dev, node);
	} else {
		device_set_node(&indio_dev->dev, dev_fwnode(parent));
	}

	return iio_read_mount_matrix(&indio_dev->dev, &d->orientation);
}

static int lscp_add(struct device *parent, enum lisbon_scp_sensor id)
{
	struct iio_dev *indio_dev;
	struct lscp_iio *d;
	int ret;

	indio_dev = devm_iio_device_alloc(parent, sizeof(*d));
	if (!indio_dev)
		return -ENOMEM;
	d = iio_priv(indio_dev);
	d->id = id;
	ret = lscp_orientation(parent, indio_dev, id);
	if (ret)
		return dev_err_probe(parent, ret, "%s: bad mount-matrix\n", lscp_desc[id].name);

	indio_dev->name = lscp_desc[id].name;
	/* the accelerometer sits in the display half (iio-sensor-proxy reads the label) */
	if (id == LISBON_SCP_ACCEL)
		indio_dev->label = "accel-display";
	indio_dev->info = &lscp_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = lscp_desc[id].channels;
	indio_dev->num_channels = lscp_desc[id].num_channels;
	indio_dev->available_scan_masks = lscp_desc[id].scan_masks;

	ret = devm_iio_kfifo_buffer_setup_ext(parent, indio_dev, &lscp_buffer_ops,
					      lscp_desc[id].freqs ? lscp_fifo_attrs : NULL);
	if (ret)
		return ret;

	return devm_iio_device_register(parent, indio_dev);
}

static int lscp_probe(struct auxiliary_device *adev, const struct auxiliary_device_id *id)
{
	struct device *parent = &adev->dev;
	int i, ret, n = 0;

	if (!lisbon_scp_hub_device())
		return -ENODEV;

	for (i = 0; i < LISBON_SCP_NUM_SENSORS; i++) {
		if (!lisbon_scp_hub_present(i)) {
			dev_info(parent, "%s: no sensor in the hub\n", lscp_desc[i].name);
			continue;
		}
		ret = lscp_add(parent, i);
		if (ret)
			return ret;
		n++;
	}

	if (!n)
		return dev_err_probe(parent, -ENODEV,
				     "the sensor hub reports no sensor (not set up yet?)\n");
	dev_info(parent, "%d IIO devices for the sensor hub (accel %s, mag %s, light %s)\n", n,
		 lisbon_scp_hub_chip(LISBON_SCP_ACCEL) ?: "-",
		 lisbon_scp_hub_chip(LISBON_SCP_MAG) ?: "-",
		 lisbon_scp_hub_chip(LISBON_SCP_LIGHT) ?: "-");

	return 0;
}

static const struct auxiliary_device_id lscp_id_table[] = {
	{ .name = "lisbon_scp_hub.iio" },
	{}
};
MODULE_DEVICE_TABLE(auxiliary, lscp_id_table);

static struct auxiliary_driver lscp_driver = {
	.probe = lscp_probe,
	.id_table = lscp_id_table,
};
module_auxiliary_driver(lscp_driver);

MODULE_DESCRIPTION("lisbon: IIO devices for the MT6785 SCP sensor hub");
MODULE_LICENSE("GPL");
