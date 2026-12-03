// SPDX-License-Identifier: GPL-2.0-only
/*
 * Semtech SX9338 capacitive proximity (SAR) sensor
 *
 * The chip measures up to six phases (PH0..PH5) on five electrodes and
 * compares the filtered capacitance change of every phase with a proximity,
 * a body and a table threshold. Registers have 16-bit addresses and 32-bit
 * values, transferred MSB first; the address increments by 4 on burst
 * accesses.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/units.h>
#include <linux/workqueue.h>

#include <linux/iio/buffer.h>
#include <linux/iio/events.h>
#include <linux/iio/iio.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#define SX9338_REG_IRQ_SRC		0x4000
#define SX9338_IRQ_RESET		BIT(7)
#define SX9338_IRQ_CLOSE		BIT(6)
#define SX9338_IRQ_FAR			BIT(5)
#define SX9338_IRQ_COMPDONE		BIT(4)
#define SX9338_IRQ_CONVDONE		BIT(3)
#define SX9338_IRQ_PROG2		BIT(2)
#define SX9338_IRQ_PROG0		BIT(0)
#define SX9338_REG_IRQ_MSK		0x4004
#define SX9338_REG_IRQ_CTRL		0x4008
#define SX9338_IRQ_CTRL_POLARITY_HIGH	BIT(5)
#define SX9338_REG_RESET		0x4240
#define SX9338_SOFT_RESET		0xde
#define SX9338_REG_CMD			0x4280
#define SX9338_CMD_PHEN			0xf
#define SX9338_CMD_COMPENSATE		0xe
#define SX9338_CMD_PAUSE		0xd
#define SX9338_CMD_UNPAUSE		0xc
#define SX9338_REG_TOP_STAT0		0x4284
#define SX9338_TOP_STAT0_CMD_BUSY	BIT(0)
#define SX9338_REG_INFO			0x42d8
#define SX9338_INFO_WHOAMI		GENMASK(15, 8)
#define SX9338_INFO_REVISION		GENMASK(7, 0)
#define SX9338_WHOAMI			0x38

#define SX9338_REG_STAT0		0x8000
#define SX9338_STAT0_PROX		GENMASK(29, 24)
#define SX9338_STAT0_TABLE		GENMASK(21, 16)
#define SX9338_STAT0_BODY		GENMASK(13, 8)
#define SX9338_REG_STAT1		0x8004
#define SX9338_STAT1_COMP		GENMASK(21, 16)
#define SX9338_STAT1_SAT		GENMASK(13, 8)
#define SX9338_REG_IRQ_CFG0		0x800c
#define SX9338_IRQ_CFG0_PROG2		GENMASK(21, 20)
#define SX9338_PROG2_BODY_TABLE		0
#define SX9338_IRQ_CFG0_PROG0		GENMASK(17, 16)
#define SX9338_PROG0_SAT		2
#define SX9338_REG_SCAN_PERIOD		0x801c
#define SX9338_SCAN_FACTOR_SHIFT(ph)	(30 - 2 * (ph))
#define SX9338_SCAN_PERIOD		GENMASK(10, 0)
#define SX9338_REG_GNRL_CTRL2		0x8020
#define SX9338_GNRL_CTRL2_COMPEN	GENMASK(21, 16)
#define SX9338_GNRL_CTRL2_DOZE		GENMASK(9, 8)
#define SX9338_GNRL_CTRL2_PHEN		GENMASK(5, 0)

#define SX9338_REG_AFE_PARAMS(ph)	(0x8024 + 8 * (ph))
#define SX9338_AFE_RINT			GENMASK(29, 28)
#define SX9338_AFE_RESFILTIN		GENMASK(27, 24)
#define SX9338_AFE_AGAIN		GENMASK(11, 9)
#define SX9338_AFE_FREQ			GENMASK(7, 3)
#define SX9338_AFE_RESOLUTION		GENMASK(2, 0)
#define SX9338_REG_AFE_PH(ph)		(0x8028 + 8 * (ph))
#define SX9338_AFE_PH_CS_SHIFT(n)	(15 + 3 * (n))
#define SX9338_AFE_PH_OFFSET		GENMASK(14, 0)
/* Pin usage codes during a phase: high impedance, measured, shield, ground */
#define SX9338_AFE_PH_CS_HZ		4

#define SX9338_PH_STRIDE		0x20
#define SX9338_REG_ADC_FILT(ph)		(0x8054 + SX9338_PH_STRIDE * (ph))
#define SX9338_ADC_COEF_IN		GENMASK(28, 27)
#define SX9338_ADC_THRESH_FACT		GENMASK(26, 24)
#define SX9338_ADC_RAW_FILT		GENMASK(22, 20)
#define SX9338_ADC_FILT_SAMPLES		GENMASK(19, 18)
#define SX9338_ADC_COEF_OUT		GENMASK(17, 16)
#define SX9338_ADC_PROX_THRESH		GENMASK(15, 8)
#define SX9338_ADC_FAR_COND		BIT(6)
#define SX9338_ADC_HYST			GENMASK(5, 4)
#define SX9338_ADC_CLOSE_DEB		GENMASK(3, 2)
#define SX9338_ADC_FAR_DEB		GENMASK(1, 0)
#define SX9338_REG_AVGB_FILT(ph)	(0x8058 + SX9338_PH_STRIDE * (ph))
#define SX9338_AVG_THRESH_INIT		BIT(31)
#define SX9338_AVG_COMP_METH		BIT(30)
#define SX9338_AVG_NEG_THRESH		GENMASK(29, 24)
#define SX9338_AVG_DEB			GENMASK(23, 22)
#define SX9338_AVG_POS_THRESH		GENMASK(21, 16)
#define SX9338_AVG_FREEZE_DIS		BIT(14)
#define SX9338_AVG_NEG_FILT		GENMASK(13, 11)
#define SX9338_AVG_POS_FILT		GENMASK(10, 8)
#define SX9338_USE_THRESH_NODET		GENMASK(7, 0)
#define SX9338_REG_AVGA_FILT(ph)	(0x805c + SX9338_PH_STRIDE * (ph))
#define SX9338_USE_THRESH_DETPOS	GENMASK(31, 24)
#define SX9338_USE_THRESH_DETNEG	GENMASK(23, 16)
#define SX9338_USE_FACT			GENMASK(15, 13)
#define SX9338_USE_ENABLE		BIT(12)
#define SX9338_USE_CORR_NODET		GENMASK(11, 8)
#define SX9338_USE_CORR_DETPOS		GENMASK(7, 4)
#define SX9338_USE_CORR_DETNEG		GENMASK(3, 0)
#define SX9338_REG_ADV_DIG1(ph)		(0x8064 + SX9338_PH_STRIDE * (ph))
#define SX9338_BODY_THRESH		GENMASK(23, 16)
#define SX9338_TABLE_THRESH_HIGH	GENMASK(15, 8)
#define SX9338_TABLE_THRESH_LOW		GENMASK(7, 0)
#define SX9338_REG_ADV_DIG2(ph)		(0x8068 + SX9338_PH_STRIDE * (ph))
#define SX9338_SAT_DEB			GENMASK(5, 4)
#define SX9338_SAT_CANCEL		GENMASK(3, 2)
#define SX9338_SAT_CANCEL_DETECT	2
#define SX9338_SAT_CANCEL_COMP		3
#define SX9338_SAT_THRESH		GENMASK(1, 0)
#define SX9338_REG_ADV_DIG3(ph)		(0x806c + SX9338_PH_STRIDE * (ph))
#define SX9338_REF_COEF_INC_A		GENMASK(31, 24)
#define SX9338_REF_COEF_INC_B		GENMASK(23, 16)
#define SX9338_REF_COEF_DEC_A		GENMASK(15, 8)
#define SX9338_REF_COEF_DEC_B		GENMASK(7, 0)
#define SX9338_REG_ADV_DIG4(ph)		(0x8070 + SX9338_PH_STRIDE * (ph))
#define SX9338_REF_SIGN_INC_A		BIT(18)
#define SX9338_REF_SIGN_INC_B		BIT(19)
#define SX9338_REF_SIGN_DEC_A		BIT(20)
#define SX9338_REF_SIGN_DEC_B		BIT(21)
#define SX9338_REF_CORR_A		BIT(16)
#define SX9338_REF_CORR_B		BIT(17)

#define SX9338_REG_REF_CORR(e)		(0x8124 + 4 * (e))
#define SX9338_REF_ENABLE		BIT(26)
#define SX9338_REF_CAL			GENMASK(25, 4)
#define SX9338_REF_INIT_USEFUL		BIT(3)
#define SX9338_REF_PHASE		GENMASK(2, 0)

#define SX9338_REG_USEFUL(ph)		(0x815c + 4 * (ph))
#define SX9338_REG_AVG(ph)		(0x8174 + 4 * (ph))
#define SX9338_REG_DIFF(ph)		(0x818c + 4 * (ph))
#define SX9338_REG_DBG_VAR3		0x81b4

/* Phase data registers hold a signed value with 10 fractional bits. */
#define SX9338_DATA_SHIFT		10
#define SX9338_DATA_BITS		22

#define SX9338_NUM_PHASES		6
#define SX9338_NUM_PINS			5
#define SX9338_NUM_REF_ENGINES		2

#define SX9338_FOSC_HZ			4000000
#define SX9338_SCAN_PERIOD_CYCLES	8192
#define SX9338_RESET_TIMEOUT_US		100000
#define SX9338_CMD_TIMEOUT_US		50000
#define SX9338_HEALTH_PERIOD_MS		10000
#define SX9338_HEALTH_RETRY_MS		2000
#define SX9338_HEALTH_MAX_ERRORS	3
#define SX9338_RECOVERY_MAX_DELAY_MS	60000
#define SX9338_MAX_SPURIOUS		10

enum sx9338_level {
	SX9338_FAR,
	SX9338_NEAR,
	SX9338_BODY,
	SX9338_TABLE,
};

static const char * const sx9338_level_names[] = {
	[SX9338_FAR] = "far",
	[SX9338_NEAR] = "near",
	[SX9338_BODY] = "body",
	[SX9338_TABLE] = "table",
};

enum sx9338_data_reg {
	SX9338_DATA_USEFUL,
	SX9338_DATA_AVG,
	SX9338_DATA_OFFSET,
};

static const u32 sx9338_samples[] = { 1, 2, 4, 8 };
static const u32 sx9338_scan_factors[] = { 1, 4, 8, 16 };

struct sx9338_phase {
	const char *label;
	u32 afe_params;
	u32 afe_ph;
	u32 adc_filt;
	u32 avgb_filt;
	u32 avga_filt;
	u32 adv_dig1;
	u32 adv_dig2;
	u32 adv_dig3;
	u32 adv_dig4;
	u32 scan_factor;
};

struct sx9338_data {
	struct device *dev;
	struct iio_dev *indio_dev;
	struct regmap *regmap;
	int irq;

	/* Serializes chip accesses and protects the fields below. */
	struct mutex lock;

	struct sx9338_phase phase[SX9338_NUM_PHASES];
	unsigned long phen;
	u32 scan_period;
	u32 doze;
	u32 ref_corr[SX9338_NUM_REF_ENGINES];
	u32 irq_ctrl;
	u32 irq_cfg0;
	u32 irq_msk;

	enum sx9338_level level[SX9338_NUM_PHASES];
	bool settling;
	bool failed;
	bool suspended;
	bool paused;
	bool shutdown;
	bool irq_enabled;
	bool irq_deferred;
	bool trig_enabled;
	unsigned int spurious;
	unsigned int health_errors;
	unsigned int recovery_attempts;
	int ext_power;
	s64 timestamp;

	struct iio_trigger *trig;
	struct delayed_work recovery_work;
	struct delayed_work health_work;
	struct work_struct psy_work;
	struct notifier_block psy_nb;

	struct iio_chan_spec channels[SX9338_NUM_PHASES + 1];

	struct {
		s32 diff[SX9338_NUM_PHASES];
		aligned_s64 timestamp;
	} scan;
};

static const struct regmap_range sx9338_readable_ranges[] = {
	regmap_reg_range(SX9338_REG_IRQ_SRC, SX9338_REG_INFO),
	regmap_reg_range(SX9338_REG_STAT0, SX9338_REG_DBG_VAR3),
};

static const struct regmap_access_table sx9338_readable_table = {
	.yes_ranges = sx9338_readable_ranges,
	.n_yes_ranges = ARRAY_SIZE(sx9338_readable_ranges),
};

static const struct regmap_range sx9338_writable_ranges[] = {
	regmap_reg_range(SX9338_REG_IRQ_MSK, SX9338_REG_IRQ_CTRL),
	regmap_reg_range(SX9338_REG_RESET, SX9338_REG_RESET),
	regmap_reg_range(SX9338_REG_CMD, SX9338_REG_CMD),
	regmap_reg_range(SX9338_REG_IRQ_CFG0, SX9338_REG_IRQ_CFG0),
	regmap_reg_range(SX9338_REG_SCAN_PERIOD, SX9338_REG_ADV_DIG4(5)),
	regmap_reg_range(SX9338_REG_REF_CORR(0), SX9338_REG_REF_CORR(1)),
};

static const struct regmap_access_table sx9338_writable_table = {
	.yes_ranges = sx9338_writable_ranges,
	.n_yes_ranges = ARRAY_SIZE(sx9338_writable_ranges),
};

static const struct regmap_config sx9338_regmap_config = {
	.reg_bits = 16,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = SX9338_REG_DBG_VAR3,
	.rd_table = &sx9338_readable_table,
	.wr_table = &sx9338_writable_table,
	.cache_type = REGCACHE_NONE,
};

static int sx9338_command(struct sx9338_data *data, unsigned int cmd)
{
	unsigned int val;
	int ret;

	/* A new command may only be issued once the previous one is taken. */
	ret = regmap_read_poll_timeout(data->regmap, SX9338_REG_TOP_STAT0, val,
				       !(val & SX9338_TOP_STAT0_CMD_BUSY),
				       1000, SX9338_CMD_TIMEOUT_US);
	if (ret)
		return ret;

	return regmap_write(data->regmap, SX9338_REG_CMD, cmd);
}

static int sx9338_write_irq_mask(struct sx9338_data *data)
{
	unsigned int mask = data->irq_msk;

	if (data->trig_enabled || data->settling)
		mask |= SX9338_IRQ_CONVDONE;

	return regmap_write(data->regmap, SX9338_REG_IRQ_MSK, mask);
}

static void sx9338_irq_on(struct sx9338_data *data)
{
	lockdep_assert_held(&data->lock);

	if (data->irq_enabled)
		return;
	data->irq_enabled = true;
	enable_irq(data->irq);
}

/* Disables the interrupt and waits for a running handler; called unlocked. */
static void sx9338_irq_off_sync(struct sx9338_data *data)
{
	bool disable;

	scoped_guard(mutex, &data->lock) {
		disable = data->irq_enabled;
		data->irq_enabled = false;
	}
	if (disable)
		disable_irq(data->irq);
}

static int sx9338_reset(struct sx9338_data *data)
{
	unsigned int val;
	int ret, err;

	/*
	 * The chip restarts right after the reset value and may not
	 * acknowledge the end of the write; it does not answer until it is
	 * ready again. Then the reset interrupt source reads back set, and
	 * reading clears it.
	 */
	regmap_write(data->regmap, SX9338_REG_RESET, SX9338_SOFT_RESET);

	ret = read_poll_timeout(regmap_read, err,
				!err && (val & SX9338_IRQ_RESET), 2000,
				SX9338_RESET_TIMEOUT_US, true, data->regmap,
				SX9338_REG_IRQ_SRC, &val);
	if (ret)
		return ret;

	ret = regmap_read(data->regmap, SX9338_REG_INFO, &val);
	if (ret)
		return ret;
	if (FIELD_GET(SX9338_INFO_WHOAMI, val) != SX9338_WHOAMI)
		return -ENODEV;

	return 0;
}

static int sx9338_init_chip(struct sx9338_data *data)
{
	struct regmap *map = data->regmap;
	unsigned int ph, val;
	u32 scan;
	int ret, i;

	lockdep_assert_held(&data->lock);

	ret = sx9338_reset(data);
	if (ret)
		return ret;

	scan = FIELD_PREP(SX9338_SCAN_PERIOD, data->scan_period);
	for_each_set_bit(ph, &data->phen, SX9338_NUM_PHASES)
		scan |= data->phase[ph].scan_factor <<
			SX9338_SCAN_FACTOR_SHIFT(ph);
	ret = regmap_write(map, SX9338_REG_SCAN_PERIOD, scan);
	if (ret)
		return ret;

	ret = regmap_write(map, SX9338_REG_GNRL_CTRL2,
			   FIELD_PREP(SX9338_GNRL_CTRL2_COMPEN, data->phen) |
			   FIELD_PREP(SX9338_GNRL_CTRL2_DOZE, data->doze));
	if (ret)
		return ret;

	ret = regmap_write(map, SX9338_REG_IRQ_CFG0, data->irq_cfg0);
	if (ret)
		return ret;

	ret = regmap_write(map, SX9338_REG_IRQ_CTRL, data->irq_ctrl);
	if (ret)
		return ret;

	ret = sx9338_write_irq_mask(data);
	if (ret)
		return ret;

	for_each_set_bit(ph, &data->phen, SX9338_NUM_PHASES) {
		const struct sx9338_phase *p = &data->phase[ph];
		const struct reg_sequence seq[] = {
			{ SX9338_REG_AFE_PARAMS(ph), p->afe_params },
			{ SX9338_REG_AFE_PH(ph), p->afe_ph },
			{ SX9338_REG_ADC_FILT(ph), p->adc_filt },
			{ SX9338_REG_AVGB_FILT(ph), p->avgb_filt },
			{ SX9338_REG_AVGA_FILT(ph), p->avga_filt },
			{ SX9338_REG_ADV_DIG1(ph), p->adv_dig1 },
			{ SX9338_REG_ADV_DIG2(ph), p->adv_dig2 },
			{ SX9338_REG_ADV_DIG3(ph), p->adv_dig3 },
			{ SX9338_REG_ADV_DIG4(ph), p->adv_dig4 },
		};

		ret = regmap_multi_reg_write(map, seq, ARRAY_SIZE(seq));
		if (ret)
			return ret;
	}

	for (i = 0; i < SX9338_NUM_REF_ENGINES; i++) {
		ret = regmap_write(map, SX9338_REG_REF_CORR(i),
				   data->ref_corr[i]);
		if (ret)
			return ret;
	}

	/* Enabling a phase compensates it before its first measurement. */
	ret = regmap_update_bits(map, SX9338_REG_GNRL_CTRL2,
				 SX9338_GNRL_CTRL2_PHEN,
				 FIELD_PREP(SX9338_GNRL_CTRL2_PHEN, data->phen));
	if (ret)
		return ret;

	ret = sx9338_command(data, SX9338_CMD_PHEN);
	if (ret)
		return ret;

	data->paused = false;

	/* Drop any status raised while the chip was set up. */
	return regmap_read(map, SX9338_REG_IRQ_SRC, &val);
}

static enum sx9338_level sx9338_phase_level(u32 stat0, unsigned int ph)
{
	if (!(FIELD_GET(SX9338_STAT0_PROX, stat0) & BIT(ph)))
		return SX9338_FAR;
	if (FIELD_GET(SX9338_STAT0_BODY, stat0) & BIT(ph))
		return SX9338_BODY;
	if (FIELD_GET(SX9338_STAT0_TABLE, stat0) & BIT(ph))
		return SX9338_TABLE;
	return SX9338_NEAR;
}

static void sx9338_push_event(struct iio_dev *indio_dev, unsigned int ph,
			      enum iio_event_type type,
			      enum iio_event_direction dir, s64 timestamp)
{
	iio_push_event(indio_dev,
		       IIO_UNMOD_EVENT_CODE(IIO_PROXIMITY, ph, type, dir),
		       timestamp);
}

/*
 * Proximity changes are reported as threshold events, body detection
 * changes as magnitude events. Leaving the body state is reported before
 * leaving proximity, entering it after entering proximity.
 */
static void sx9338_push_level(struct iio_dev *indio_dev, unsigned int ph,
			      enum sx9338_level old, enum sx9338_level new,
			      s64 timestamp)
{
	bool was_near = old != SX9338_FAR, is_near = new != SX9338_FAR;
	bool was_body = old == SX9338_BODY, is_body = new == SX9338_BODY;

	if (was_body && !is_body)
		sx9338_push_event(indio_dev, ph, IIO_EV_TYPE_MAG,
				  IIO_EV_DIR_FALLING, timestamp);
	if (is_near != was_near)
		sx9338_push_event(indio_dev, ph, IIO_EV_TYPE_THRESH,
				  is_near ? IIO_EV_DIR_RISING :
					    IIO_EV_DIR_FALLING, timestamp);
	if (!was_body && is_body)
		sx9338_push_event(indio_dev, ph, IIO_EV_TYPE_MAG,
				  IIO_EV_DIR_RISING, timestamp);
}

/* Reads the detection status and reports every change as an event. */
static int sx9338_update_levels(struct sx9338_data *data, s64 timestamp)
{
	enum sx9338_level new;
	unsigned int ph, stat0;
	int ret;

	lockdep_assert_held(&data->lock);

	ret = regmap_read(data->regmap, SX9338_REG_STAT0, &stat0);
	if (ret)
		return ret;

	for_each_set_bit(ph, &data->phen, SX9338_NUM_PHASES) {
		new = sx9338_phase_level(stat0, ph);
		if (new == data->level[ph])
			continue;
		sx9338_push_level(data->indio_dev, ph, data->level[ph], new,
				  timestamp);
		data->level[ph] = new;
	}

	return 0;
}

static void sx9338_schedule_recovery(struct sx9338_data *data,
				     unsigned int delay_ms)
{
	lockdep_assert_held(&data->lock);

	data->failed = true;
	if (data->shutdown || data->suspended)
		return;
	mod_delayed_work(system_wq, &data->recovery_work,
			 msecs_to_jiffies(delay_ms));
}

/* Stops the interrupt without waiting for the handler; recovery enables it. */
static void sx9338_fault(struct sx9338_data *data)
{
	lockdep_assert_held(&data->lock);

	if (data->irq_enabled) {
		data->irq_enabled = false;
		disable_irq_nosync(data->irq);
	}
	sx9338_schedule_recovery(data, 0);
}

/* Handles the interrupt sources; returns whether to poll the trigger. */
static irqreturn_t sx9338_handle_irq(struct sx9338_data *data, bool *poll)
{
	unsigned int src;
	int ret;

	lockdep_assert_held(&data->lock);

	if (data->suspended) {
		/* The bus may still be suspended; handle it on resume. */
		if (data->irq_enabled) {
			data->irq_enabled = false;
			disable_irq_nosync(data->irq);
		}
		data->irq_deferred = true;
		if (device_may_wakeup(data->dev))
			pm_wakeup_event(data->dev, 0);
		return IRQ_HANDLED;
	}

	ret = regmap_read(data->regmap, SX9338_REG_IRQ_SRC, &src);
	if (ret) {
		dev_err_ratelimited(data->dev,
				    "reading the interrupt source failed: %d\n",
				    ret);
		sx9338_fault(data);
		return IRQ_HANDLED;
	}

	if (!src) {
		if (++data->spurious < SX9338_MAX_SPURIOUS)
			return IRQ_NONE;
		dev_err(data->dev, "interrupt line stuck\n");
		sx9338_fault(data);
		return IRQ_HANDLED;
	}
	data->spurious = 0;

	if (src & SX9338_IRQ_RESET) {
		dev_warn(data->dev, "unexpected chip reset\n");
		sx9338_fault(data);
		return IRQ_HANDLED;
	}

	if ((src & SX9338_IRQ_CONVDONE) && data->settling) {
		data->settling = false;
		ret = sx9338_write_irq_mask(data);
		if (ret) {
			sx9338_fault(data);
			return IRQ_HANDLED;
		}
	}

	ret = sx9338_update_levels(data, data->timestamp);
	if (ret) {
		sx9338_fault(data);
		return IRQ_HANDLED;
	}

	*poll = (src & SX9338_IRQ_CONVDONE) && data->trig_enabled;

	return IRQ_HANDLED;
}

static irqreturn_t sx9338_irq_handler(int irq, void *private)
{
	struct sx9338_data *data = private;

	data->timestamp = iio_get_time_ns(data->indio_dev);

	return IRQ_WAKE_THREAD;
}

static irqreturn_t sx9338_irq_thread(int irq, void *private)
{
	struct sx9338_data *data = private;
	bool poll = false;
	irqreturn_t ret;

	scoped_guard(mutex, &data->lock)
		ret = sx9338_handle_irq(data, &poll);

	if (poll)
		iio_trigger_poll_nested(data->trig);

	return ret;
}

static void sx9338_recovery_work(struct work_struct *work)
{
	struct sx9338_data *data = container_of(to_delayed_work(work),
						struct sx9338_data,
						recovery_work);
	unsigned int delay_ms;
	int ret;

	sx9338_irq_off_sync(data);

	guard(mutex)(&data->lock);
	if (data->shutdown || data->suspended)
		return;

	ret = sx9338_init_chip(data);
	if (ret) {
		delay_ms = min(1000U << min(data->recovery_attempts, 6U),
			       SX9338_RECOVERY_MAX_DELAY_MS);
		data->recovery_attempts++;
		dev_err_ratelimited(data->dev,
				    "reinitialization failed: %d, retry in %u ms\n",
				    ret, delay_ms);
		sx9338_schedule_recovery(data, delay_ms);
		return;
	}

	dev_info(data->dev, "reinitialized\n");
	data->failed = false;
	data->recovery_attempts = 0;
	data->health_errors = 0;
	data->spurious = 0;
	sx9338_irq_on(data);

	/* The reset cleared all detections. */
	if (sx9338_update_levels(data, iio_get_time_ns(data->indio_dev)))
		sx9338_fault(data);
}

/*
 * A chip that lost its supply or hangs on the bus may not raise an
 * interrupt; check it from time to time and set it up again if needed.
 */
static void sx9338_health_work(struct work_struct *work)
{
	struct sx9338_data *data = container_of(to_delayed_work(work),
						struct sx9338_data,
						health_work);
	unsigned int delay_ms = SX9338_HEALTH_PERIOD_MS;
	unsigned int info, ctrl;
	int ret;

	guard(mutex)(&data->lock);
	if (data->shutdown || data->suspended)
		return;

	if (!data->failed) {
		ret = regmap_read(data->regmap, SX9338_REG_INFO, &info);
		if (!ret)
			ret = regmap_read(data->regmap, SX9338_REG_GNRL_CTRL2,
					  &ctrl);
		if (ret) {
			delay_ms = SX9338_HEALTH_RETRY_MS;
			if (++data->health_errors >= SX9338_HEALTH_MAX_ERRORS) {
				dev_err(data->dev, "chip not responding\n");
				sx9338_fault(data);
			}
		} else if (FIELD_GET(SX9338_INFO_WHOAMI, info) != SX9338_WHOAMI ||
			   FIELD_GET(SX9338_GNRL_CTRL2_PHEN, ctrl) != data->phen) {
			dev_warn(data->dev, "chip configuration lost\n");
			sx9338_fault(data);
		} else {
			data->health_errors = 0;
		}
	}

	queue_delayed_work(system_wq, &data->health_work,
			   msecs_to_jiffies(delay_ms));
}

static void sx9338_psy_work(struct work_struct *work)
{
	struct sx9338_data *data = container_of(work, struct sx9338_data,
						psy_work);
	int supplied = power_supply_is_system_supplied();

	guard(mutex)(&data->lock);
	if (supplied < 0 || supplied == data->ext_power)
		return;
	data->ext_power = supplied;

	if (data->shutdown || data->suspended || data->failed)
		return;

	/*
	 * Plugging or unplugging a cable changes the capacitance the
	 * electrodes see; compensate so it is not taken for a user.
	 */
	if (sx9338_command(data, SX9338_CMD_COMPENSATE))
		dev_warn(data->dev, "compensation after supply change failed\n");
}

static int sx9338_psy_notifier(struct notifier_block *nb, unsigned long event,
			       void *ptr)
{
	struct sx9338_data *data = container_of(nb, struct sx9338_data,
						psy_nb);
	struct power_supply *psy = ptr;

	if (event == PSY_EVENT_PROP_CHANGED &&
	    psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		schedule_work(&data->psy_work);

	return NOTIFY_OK;
}

static int sx9338_read_data(struct sx9338_data *data, unsigned int reg,
			    int *val)
{
	unsigned int raw;
	int ret;

	ret = regmap_read(data->regmap, reg, &raw);
	if (ret)
		return ret;

	*val = (s32)raw >> SX9338_DATA_SHIFT;
	return 0;
}

static u32 sx9338_scan_period_us(struct sx9338_data *data)
{
	return DIV_ROUND_CLOSEST_ULL((u64)data->scan_period *
				     SX9338_SCAN_PERIOD_CYCLES * USEC_PER_SEC,
				     SX9338_FOSC_HZ);
}

static int sx9338_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct sx9338_data *data = iio_priv(indio_dev);
	u64 uhz;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;
		scoped_guard(mutex, &data->lock) {
			if (data->suspended || data->failed)
				ret = -EBUSY;
			else
				ret = sx9338_read_data(data,
						       SX9338_REG_DIFF(chan->channel),
						       val);
		}
		iio_device_release_direct(indio_dev);
		return ret ?: IIO_VAL_INT;
	case IIO_CHAN_INFO_SAMP_FREQ: {
		guard(mutex)(&data->lock);
		uhz = div_u64((u64)SX9338_FOSC_HZ * MICRO,
			      data->scan_period * SX9338_SCAN_PERIOD_CYCLES);
		*val = div_u64_rem(uhz, MICRO, val2);
		return IIO_VAL_INT_PLUS_MICRO;
	}
	default:
		return -EINVAL;
	}
}

static int sx9338_write_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int val, int val2, long mask)
{
	struct sx9338_data *data = iio_priv(indio_dev);
	u64 uhz, period;
	int ret;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;
	if (val < 0 || val2 < 0)
		return -EINVAL;

	uhz = (u64)val * MICRO + val2;
	if (!uhz)
		return -EINVAL;

	period = DIV64_U64_ROUND_CLOSEST((u64)SX9338_FOSC_HZ * MICRO,
					 uhz * SX9338_SCAN_PERIOD_CYCLES);
	period = clamp_val(period, 1, FIELD_MAX(SX9338_SCAN_PERIOD));

	guard(mutex)(&data->lock);
	if (data->suspended || data->failed)
		return -EBUSY;
	ret = regmap_update_bits(data->regmap, SX9338_REG_SCAN_PERIOD,
				 SX9338_SCAN_PERIOD,
				 FIELD_PREP(SX9338_SCAN_PERIOD, period));
	if (ret)
		return ret;
	data->scan_period = period;

	return 0;
}

static int sx9338_read_label(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan, char *label)
{
	struct sx9338_data *data = iio_priv(indio_dev);
	const char *name = data->phase[chan->channel].label;

	if (!name)
		return -EINVAL;

	return sysfs_emit(label, "%s\n", name);
}

/* Threshold on the difference value for a threshold code. */
static u32 sx9338_thresh_value(u32 code, u32 fact)
{
	u32 val = code <= 1 ? code : code * code / 2;

	return val << fact;
}

static u32 sx9338_thresh_code(u32 val, u32 fact)
{
	u32 code, best = 0, best_diff = U32_MAX, diff;

	for (code = 0; code <= 0xff; code++) {
		diff = abs_diff(sx9338_thresh_value(code, fact), val);
		if (diff < best_diff) {
			best_diff = diff;
			best = code;
		}
	}

	return best;
}

static u32 sx9338_hyst_value(u32 adc)
{
	u32 hyst = FIELD_GET(SX9338_ADC_HYST, adc);
	u32 thresh = sx9338_thresh_value(FIELD_GET(SX9338_ADC_PROX_THRESH, adc),
					 FIELD_GET(SX9338_ADC_THRESH_FACT, adc));

	/* Small, medium and high hysteresis shift the threshold by 4, 3, 2. */
	return hyst ? thresh >> (5 - hyst) : 0;
}

static u32 sx9338_closest_index(const u32 *table, unsigned int n, u64 val)
{
	u32 i, best = 0;
	u64 best_diff = U64_MAX, diff;

	for (i = 0; i < n; i++) {
		diff = abs_diff((u64)table[i], val);
		if (diff < best_diff) {
			best_diff = diff;
			best = i;
		}
	}

	return best;
}

static int sx9338_read_event_value(struct iio_dev *indio_dev,
				   const struct iio_chan_spec *chan,
				   enum iio_event_type type,
				   enum iio_event_direction dir,
				   enum iio_event_info info,
				   int *val, int *val2)
{
	struct sx9338_data *data = iio_priv(indio_dev);
	const struct sx9338_phase *p = &data->phase[chan->channel];
	u32 fact = FIELD_GET(SX9338_ADC_THRESH_FACT, p->adc_filt);
	u32 samples;
	u64 us;

	guard(mutex)(&data->lock);

	switch (info) {
	case IIO_EV_INFO_VALUE:
		if (type == IIO_EV_TYPE_THRESH)
			*val = sx9338_thresh_value(FIELD_GET(SX9338_ADC_PROX_THRESH,
							     p->adc_filt), fact);
		else
			*val = sx9338_thresh_value(FIELD_GET(SX9338_BODY_THRESH,
							     p->adv_dig1), fact);
		return IIO_VAL_INT;
	case IIO_EV_INFO_HYSTERESIS:
		*val = sx9338_hyst_value(p->adc_filt);
		return IIO_VAL_INT;
	case IIO_EV_INFO_PERIOD:
		if (dir == IIO_EV_DIR_RISING)
			samples = FIELD_GET(SX9338_ADC_CLOSE_DEB, p->adc_filt);
		else
			samples = FIELD_GET(SX9338_ADC_FAR_DEB, p->adc_filt);
		us = (u64)sx9338_samples[samples] *
		     sx9338_scan_factors[p->scan_factor] *
		     sx9338_scan_period_us(data);
		*val = div_u64_rem(us, MICRO, val2);
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

static int sx9338_write_event_value(struct iio_dev *indio_dev,
				    const struct iio_chan_spec *chan,
				    enum iio_event_type type,
				    enum iio_event_direction dir,
				    enum iio_event_info info,
				    int val, int val2)
{
	struct sx9338_data *data = iio_priv(indio_dev);
	unsigned int ph = chan->channel;
	struct sx9338_phase *p = &data->phase[ph];
	u32 fact = FIELD_GET(SX9338_ADC_THRESH_FACT, p->adc_filt);
	u32 adc = p->adc_filt, adv = p->adv_dig1;
	u32 hyst[4], i, step;
	u64 us;
	int ret;

	if (val < 0 || val2 < 0)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (data->suspended || data->failed)
		return -EBUSY;

	switch (info) {
	case IIO_EV_INFO_VALUE:
		if (type == IIO_EV_TYPE_THRESH) {
			FIELD_MODIFY(SX9338_ADC_PROX_THRESH, &adc,
				     sx9338_thresh_code(val, fact));
			break;
		}
		FIELD_MODIFY(SX9338_BODY_THRESH, &adv,
			     sx9338_thresh_code(val, fact));
		ret = regmap_write(data->regmap, SX9338_REG_ADV_DIG1(ph), adv);
		if (ret)
			return ret;
		p->adv_dig1 = adv;
		return 0;
	case IIO_EV_INFO_HYSTERESIS:
		for (i = 0; i < ARRAY_SIZE(hyst); i++) {
			FIELD_MODIFY(SX9338_ADC_HYST, &adc, i);
			hyst[i] = sx9338_hyst_value(adc);
		}
		FIELD_MODIFY(SX9338_ADC_HYST, &adc,
			     sx9338_closest_index(hyst, ARRAY_SIZE(hyst), val));
		break;
	case IIO_EV_INFO_PERIOD:
		us = (u64)val * MICRO + val2;
		step = sx9338_scan_factors[p->scan_factor] *
		       sx9338_scan_period_us(data);
		i = sx9338_closest_index(sx9338_samples,
					 ARRAY_SIZE(sx9338_samples),
					 DIV_ROUND_CLOSEST_ULL(us, step));
		if (dir == IIO_EV_DIR_RISING)
			FIELD_MODIFY(SX9338_ADC_CLOSE_DEB, &adc, i);
		else
			FIELD_MODIFY(SX9338_ADC_FAR_DEB, &adc, i);
		break;
	default:
		return -EINVAL;
	}

	ret = regmap_write(data->regmap, SX9338_REG_ADC_FILT(ph), adc);
	if (ret)
		return ret;
	p->adc_filt = adc;

	return 0;
}

static ssize_t sx9338_read_state(struct iio_dev *indio_dev, uintptr_t private,
				 const struct iio_chan_spec *chan, char *buf)
{
	struct sx9338_data *data = iio_priv(indio_dev);
	unsigned int ph = chan->channel, stat0, stat1;
	const char *state;
	int ret;

	guard(mutex)(&data->lock);

	if (data->failed) {
		state = "error";
	} else if (data->suspended || data->settling) {
		state = "unknown";
	} else {
		ret = regmap_read(data->regmap, SX9338_REG_STAT0, &stat0);
		if (!ret)
			ret = regmap_read(data->regmap, SX9338_REG_STAT1,
					  &stat1);
		if (ret)
			return ret;

		if (FIELD_GET(SX9338_STAT1_COMP, stat1) & BIT(ph))
			state = "compensating";
		else if (FIELD_GET(SX9338_STAT1_SAT, stat1) & BIT(ph))
			state = "saturated";
		else
			state = sx9338_level_names[sx9338_phase_level(stat0, ph)];
	}

	return sysfs_emit(buf, "%s\n", state);
}

static ssize_t sx9338_read_phase_data(struct iio_dev *indio_dev,
				      uintptr_t private,
				      const struct iio_chan_spec *chan,
				      char *buf)
{
	struct sx9338_data *data = iio_priv(indio_dev);
	unsigned int ph = chan->channel, raw;
	int ret, val;

	guard(mutex)(&data->lock);
	if (data->suspended || data->failed)
		return -EBUSY;

	switch (private) {
	case SX9338_DATA_USEFUL:
		ret = sx9338_read_data(data, SX9338_REG_USEFUL(ph), &val);
		break;
	case SX9338_DATA_AVG:
		ret = sx9338_read_data(data, SX9338_REG_AVG(ph), &val);
		break;
	case SX9338_DATA_OFFSET:
		ret = regmap_read(data->regmap, SX9338_REG_AFE_PH(ph), &raw);
		val = FIELD_GET(SX9338_AFE_PH_OFFSET, raw);
		break;
	default:
		return -EINVAL;
	}
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", val);
}

static ssize_t sx9338_write_calibrate(struct iio_dev *indio_dev,
				      uintptr_t private,
				      const struct iio_chan_spec *chan,
				      const char *buf, size_t len)
{
	struct sx9338_data *data = iio_priv(indio_dev);
	bool cal;
	int ret;

	ret = kstrtobool(buf, &cal);
	if (ret)
		return ret;
	if (!cal)
		return len;

	guard(mutex)(&data->lock);
	if (data->suspended || data->failed)
		return -EBUSY;

	ret = sx9338_command(data, SX9338_CMD_COMPENSATE);

	return ret ?: len;
}

static const struct iio_chan_spec_ext_info sx9338_ext_info[] = {
	{
		.name = "state",
		.shared = IIO_SEPARATE,
		.read = sx9338_read_state,
	},
	{
		.name = "useful",
		.shared = IIO_SEPARATE,
		.read = sx9338_read_phase_data,
		.private = SX9338_DATA_USEFUL,
	},
	{
		.name = "average",
		.shared = IIO_SEPARATE,
		.read = sx9338_read_phase_data,
		.private = SX9338_DATA_AVG,
	},
	{
		.name = "compensation",
		.shared = IIO_SEPARATE,
		.read = sx9338_read_phase_data,
		.private = SX9338_DATA_OFFSET,
	},
	{
		.name = "calibrate",
		.shared = IIO_SHARED_BY_TYPE,
		.write = sx9338_write_calibrate,
	},
	{ }
};

static const struct iio_event_spec sx9338_events[] = {
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_RISING,
		.mask_separate = BIT(IIO_EV_INFO_PERIOD),
	},
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_FALLING,
		.mask_separate = BIT(IIO_EV_INFO_PERIOD),
	},
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_EITHER,
		.mask_separate = BIT(IIO_EV_INFO_VALUE) |
				 BIT(IIO_EV_INFO_HYSTERESIS),
	},
	{
		.type = IIO_EV_TYPE_MAG,
		.dir = IIO_EV_DIR_RISING,
	},
	{
		.type = IIO_EV_TYPE_MAG,
		.dir = IIO_EV_DIR_FALLING,
	},
	{
		.type = IIO_EV_TYPE_MAG,
		.dir = IIO_EV_DIR_EITHER,
		.mask_separate = BIT(IIO_EV_INFO_VALUE),
	},
};

static int sx9338_debugfs_reg_access(struct iio_dev *indio_dev,
				     unsigned int reg, unsigned int writeval,
				     unsigned int *readval)
{
	struct sx9338_data *data = iio_priv(indio_dev);

	/* The configuration comes from the firmware description only. */
	if (!readval)
		return -EPERM;

	guard(mutex)(&data->lock);
	if (data->suspended)
		return -EBUSY;

	return regmap_read(data->regmap, reg, readval);
}

static const struct iio_info sx9338_info = {
	.read_raw = sx9338_read_raw,
	.write_raw = sx9338_write_raw,
	.read_label = sx9338_read_label,
	.read_event_value = sx9338_read_event_value,
	.write_event_value = sx9338_write_event_value,
	.debugfs_reg_access = sx9338_debugfs_reg_access,
};

static int sx9338_set_trigger_state(struct iio_trigger *trig, bool state)
{
	struct sx9338_data *data = iio_priv(iio_trigger_get_drvdata(trig));

	guard(mutex)(&data->lock);
	data->trig_enabled = state;
	if (data->suspended || data->failed)
		return 0;

	return sx9338_write_irq_mask(data);
}

static const struct iio_trigger_ops sx9338_trigger_ops = {
	.set_trigger_state = sx9338_set_trigger_state,
};

static irqreturn_t sx9338_trigger_handler(int irq, void *private)
{
	struct iio_poll_func *pf = private;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct sx9338_data *data = iio_priv(indio_dev);
	u32 diff[SX9338_NUM_PHASES];
	unsigned int bit, i = 0;
	s64 timestamp;
	int ret;

	/*
	 * The own trigger fires from the interrupt thread, which skips the
	 * top half of the poll function; take the time of the interrupt.
	 */
	if (iio_trigger_using_own(indio_dev))
		timestamp = data->timestamp;
	else
		timestamp = pf->timestamp;

	scoped_guard(mutex, &data->lock)
		ret = regmap_bulk_read(data->regmap, SX9338_REG_DIFF(0), diff,
				       ARRAY_SIZE(diff));
	if (ret)
		goto out;

	iio_for_each_active_channel(indio_dev, bit)
		data->scan.diff[i++] = diff[indio_dev->channels[bit].channel];

	iio_push_to_buffers_with_ts(indio_dev, &data->scan, sizeof(data->scan),
				    timestamp);

out:
	iio_trigger_notify_done(indio_dev->trig);

	return IRQ_HANDLED;
}

static int sx9338_prop_u32(struct device *dev, struct fwnode_handle *node,
			   const char *name, u32 max, u32 def, u32 *val)
{
	int ret;

	*val = def;
	if (!fwnode_property_present(node, name))
		return 0;

	ret = fwnode_property_read_u32(node, name, val);
	if (ret)
		return dev_err_probe(dev, ret, "invalid %s\n", name);
	if (*val > max)
		return dev_err_probe(dev, -EINVAL, "%s out of range\n", name);

	return 0;
}

/* Reads a property that takes one of the values in @table. */
static int sx9338_prop_index(struct device *dev, struct fwnode_handle *node,
			     const char *name, const u32 *table,
			     unsigned int n, u32 def, u32 *idx)
{
	u32 val, i;
	int ret;

	*idx = def;
	if (!fwnode_property_present(node, name))
		return 0;

	ret = fwnode_property_read_u32(node, name, &val);
	if (ret)
		return dev_err_probe(dev, ret, "invalid %s\n", name);

	for (i = 0; i < n; i++) {
		if (table[i] == val) {
			*idx = i;
			return 0;
		}
	}

	return dev_err_probe(dev, -EINVAL, "unsupported %s %u\n", name, val);
}

static int sx9338_prop_s32_array(struct device *dev,
				 struct fwnode_handle *node, const char *name,
				 s32 *val, const s32 *min, const s32 *max,
				 unsigned int n)
{
	unsigned int i;
	int ret;

	ret = fwnode_property_read_u32_array(node, name, (u32 *)val, n);
	if (ret)
		return dev_err_probe(dev, ret, "invalid %s\n", name);

	for (i = 0; i < n; i++)
		if (val[i] < min[i] || val[i] > max[i])
			return dev_err_probe(dev, -EINVAL, "%s out of range\n",
					     name);

	return 0;
}

static const u32 sx9338_rint_ohms[] = { 125, 250, 1000, 2000 };

static const u32 sx9338_dividers[] = {
	16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60, 64, 68, 72, 76,
	80, 88, 96, 104, 112, 128, 144, 160, 192, 224, 288, 352, 480, 608,
	736, 864,
};

static const u32 sx9338_resolutions[] = { 8, 16, 32, 64, 128, 256, 512, 1024 };
static const u32 sx9338_thresh_factors[] = { 1, 2, 4, 8, 16, 32, 64 };
static const u32 sx9338_use_factors[] = { 1, 2, 4, 8, 16, 32, 64, 128 };
static const u32 sx9338_sat_thresholds[] = { 640000, 768000, 896000, 1024000 };
static const u32 sx9338_doze_factors[] = { 0, 4, 8, 16 };

static int sx9338_parse_ref_coefs(struct device *dev,
				  struct fwnode_handle *node,
				  struct sx9338_phase *p, unsigned int engine)
{
	static const char * const names[] = {
		"semtech,ref-a-coefficients", "semtech,ref-b-coefficients",
	};
	static const s32 min[] = { -255, -255 }, max[] = { 255, 255 };
	static const u32 inc_mask[] = {
		SX9338_REF_COEF_INC_A, SX9338_REF_COEF_INC_B,
	};
	static const u32 dec_mask[] = {
		SX9338_REF_COEF_DEC_A, SX9338_REF_COEF_DEC_B,
	};
	static const u32 inc_sign[] = {
		SX9338_REF_SIGN_INC_A, SX9338_REF_SIGN_INC_B,
	};
	static const u32 dec_sign[] = {
		SX9338_REF_SIGN_DEC_A, SX9338_REF_SIGN_DEC_B,
	};
	static const u32 enable[] = { SX9338_REF_CORR_A, SX9338_REF_CORR_B };
	s32 coef[2];
	int ret;

	if (!fwnode_property_present(node, names[engine]))
		return 0;

	ret = sx9338_prop_s32_array(dev, node, names[engine], coef, min, max,
				    ARRAY_SIZE(coef));
	if (ret)
		return ret;

	p->adv_dig3 |= field_prep(inc_mask[engine], abs(coef[0])) |
		       field_prep(dec_mask[engine], abs(coef[1]));
	p->adv_dig4 |= enable[engine];
	if (coef[0] < 0)
		p->adv_dig4 |= inc_sign[engine];
	if (coef[1] < 0)
		p->adv_dig4 |= dec_sign[engine];

	return 0;
}

static int sx9338_parse_phase(struct sx9338_data *data,
			      struct fwnode_handle *node,
			      struct sx9338_phase *p)
{
	static const s32 use_thresh_min[] = { 0, -128, -128 };
	static const s32 use_thresh_max[] = { 255, 127, 127 };
	static const s32 use_corr_min[] = { -8, -8, -8 };
	static const s32 use_corr_max[] = { 7, 7, 7 };
	struct device *dev = data->dev;
	u32 val, idx, pins[SX9338_NUM_PINS], table[2];
	s32 use[3];
	const char *mode;
	unsigned int i;
	int ret;

	fwnode_property_read_string(node, "label", &p->label);

	/* AFE */
	ret = sx9338_prop_index(dev, node, "semtech,int-comp-resistor-ohms",
				sx9338_rint_ohms, ARRAY_SIZE(sx9338_rint_ohms),
				3, &idx);
	if (ret)
		return ret;
	p->afe_params = FIELD_PREP(SX9338_AFE_RINT, idx);

	ret = sx9338_prop_u32(dev, node, "semtech,input-precharge-resistor-ohms",
			      30000, 0, &val);
	if (ret)
		return ret;
	if (val % 2000)
		return dev_err_probe(dev, -EINVAL,
				     "invalid pre-charge resistor\n");
	p->afe_params |= FIELD_PREP(SX9338_AFE_RESFILTIN, val / 2000);

	ret = sx9338_prop_u32(dev, node, "semtech,input-analog-gain", 7, 2,
			      &val);
	if (ret)
		return ret;
	p->afe_params |= FIELD_PREP(SX9338_AFE_AGAIN, val);

	ret = sx9338_prop_index(dev, node, "semtech,sampling-divider",
				sx9338_dividers, ARRAY_SIZE(sx9338_dividers),
				26, &idx);
	if (ret)
		return ret;
	p->afe_params |= FIELD_PREP(SX9338_AFE_FREQ, idx);

	ret = sx9338_prop_index(dev, node, "semtech,resolution",
				sx9338_resolutions,
				ARRAY_SIZE(sx9338_resolutions), 4, &idx);
	if (ret)
		return ret;
	p->afe_params |= FIELD_PREP(SX9338_AFE_RESOLUTION, idx);

	p->afe_ph = 0;
	if (fwnode_property_present(node, "semtech,cs-pin-usage")) {
		ret = fwnode_property_read_u32_array(node,
						     "semtech,cs-pin-usage",
						     pins, ARRAY_SIZE(pins));
		if (ret)
			return dev_err_probe(dev, ret,
					     "invalid semtech,cs-pin-usage\n");
		for (i = 0; i < SX9338_NUM_PINS; i++) {
			if (pins[i] > 3)
				return dev_err_probe(dev, -EINVAL,
						     "invalid pin usage\n");
			p->afe_ph |= (SX9338_AFE_PH_CS_HZ + pins[i]) <<
				     SX9338_AFE_PH_CS_SHIFT(i);
		}
	}

	ret = sx9338_prop_index(dev, node, "semtech,scan-factor",
				sx9338_scan_factors,
				ARRAY_SIZE(sx9338_scan_factors), 0,
				&p->scan_factor);
	if (ret)
		return ret;

	/* ADC, raw filter and detection */
	ret = sx9338_prop_u32(dev, node, "semtech,adc-filter-coef-in", 3, 0,
			      &val);
	if (ret)
		return ret;
	p->adc_filt = FIELD_PREP(SX9338_ADC_COEF_IN, val);

	ret = sx9338_prop_index(dev, node, "semtech,threshold-factor",
				sx9338_thresh_factors,
				ARRAY_SIZE(sx9338_thresh_factors), 0, &idx);
	if (ret)
		return ret;
	p->adc_filt |= FIELD_PREP(SX9338_ADC_THRESH_FACT, idx);

	ret = sx9338_prop_u32(dev, node, "semtech,raw-filter-strength", 7, 1,
			      &val);
	if (ret)
		return ret;
	p->adc_filt |= FIELD_PREP(SX9338_ADC_RAW_FILT, val);

	ret = sx9338_prop_index(dev, node, "semtech,adc-filter-samples",
				sx9338_samples, ARRAY_SIZE(sx9338_samples), 0,
				&idx);
	if (ret)
		return ret;
	p->adc_filt |= FIELD_PREP(SX9338_ADC_FILT_SAMPLES, idx);

	ret = sx9338_prop_u32(dev, node, "semtech,adc-filter-coef-out", 3, 0,
			      &val);
	if (ret)
		return ret;
	p->adc_filt |= FIELD_PREP(SX9338_ADC_COEF_OUT, val);

	ret = sx9338_prop_u32(dev, node, "semtech,prox-threshold", 0xff, 0,
			      &val);
	if (ret)
		return ret;
	p->adc_filt |= FIELD_PREP(SX9338_ADC_PROX_THRESH, val);

	if (fwnode_property_read_bool(node, "semtech,far-cond-negative"))
		p->adc_filt |= SX9338_ADC_FAR_COND;

	ret = sx9338_prop_u32(dev, node, "semtech,hysteresis", 3, 0, &val);
	if (ret)
		return ret;
	p->adc_filt |= FIELD_PREP(SX9338_ADC_HYST, val);

	ret = sx9338_prop_index(dev, node, "semtech,close-debounce-samples",
				sx9338_samples, ARRAY_SIZE(sx9338_samples), 0,
				&idx);
	if (ret)
		return ret;
	p->adc_filt |= FIELD_PREP(SX9338_ADC_CLOSE_DEB, idx);

	ret = sx9338_prop_index(dev, node, "semtech,far-debounce-samples",
				sx9338_samples, ARRAY_SIZE(sx9338_samples), 0,
				&idx);
	if (ret)
		return ret;
	p->adc_filt |= FIELD_PREP(SX9338_ADC_FAR_DEB, idx);

	ret = sx9338_prop_u32(dev, node, "semtech,body-threshold", 0xff, 0,
			      &val);
	if (ret)
		return ret;
	p->adv_dig1 = FIELD_PREP(SX9338_BODY_THRESH, val);

	if (fwnode_property_present(node, "semtech,table-threshold")) {
		ret = fwnode_property_read_u32_array(node,
						     "semtech,table-threshold",
						     table, ARRAY_SIZE(table));
		if (ret)
			return dev_err_probe(dev, ret,
					     "invalid semtech,table-threshold\n");
		if (table[0] > 0xff || !table[1] || table[1] > 0xff)
			return dev_err_probe(dev, -EINVAL,
					     "table threshold out of range\n");
		p->adv_dig1 |= FIELD_PREP(SX9338_TABLE_THRESH_LOW, table[0]) |
			       FIELD_PREP(SX9338_TABLE_THRESH_HIGH, table[1]);
	}

	/* Average filter */
	p->avgb_filt = 0;
	if (fwnode_property_read_bool(node, "semtech,avg-thresh-from-comp"))
		p->avgb_filt |= SX9338_AVG_THRESH_INIT;
	if (fwnode_property_read_bool(node, "semtech,avg-comp-all-phases"))
		p->avgb_filt |= SX9338_AVG_COMP_METH;
	if (fwnode_property_read_bool(node, "semtech,avg-freeze-disable"))
		p->avgb_filt |= SX9338_AVG_FREEZE_DIS;

	ret = sx9338_prop_u32(dev, node, "semtech,avg-neg-threshold", 63, 32,
			      &val);
	if (ret)
		return ret;
	p->avgb_filt |= FIELD_PREP(SX9338_AVG_NEG_THRESH, val);

	ret = sx9338_prop_u32(dev, node, "semtech,avg-pos-threshold", 63, 32,
			      &val);
	if (ret)
		return ret;
	p->avgb_filt |= FIELD_PREP(SX9338_AVG_POS_THRESH, val);

	ret = sx9338_prop_index(dev, node, "semtech,avg-debounce-samples",
				sx9338_samples, ARRAY_SIZE(sx9338_samples), 1,
				&idx);
	if (ret)
		return ret;
	p->avgb_filt |= FIELD_PREP(SX9338_AVG_DEB, idx);

	ret = sx9338_prop_u32(dev, node, "semtech,avg-neg-filter-strength", 7,
			      1, &val);
	if (ret)
		return ret;
	p->avgb_filt |= FIELD_PREP(SX9338_AVG_NEG_FILT, val);

	ret = sx9338_prop_u32(dev, node, "semtech,avg-pos-filter-strength", 7,
			      4, &val);
	if (ret)
		return ret;
	p->avgb_filt |= FIELD_PREP(SX9338_AVG_POS_FILT, val);

	/* Use filter */
	p->avga_filt = 0;
	if (fwnode_property_present(node, "semtech,use-filter-thresholds")) {
		ret = sx9338_prop_s32_array(dev, node,
					    "semtech,use-filter-thresholds",
					    use, use_thresh_min, use_thresh_max,
					    ARRAY_SIZE(use));
		if (ret)
			return ret;
		p->avgb_filt |= FIELD_PREP(SX9338_USE_THRESH_NODET, use[0]);
		p->avga_filt |= SX9338_USE_ENABLE |
			FIELD_PREP(SX9338_USE_THRESH_DETPOS, (u8)use[1]) |
			FIELD_PREP(SX9338_USE_THRESH_DETNEG, (u8)use[2]);
	}

	if (fwnode_property_present(node, "semtech,use-filter-corrections")) {
		ret = sx9338_prop_s32_array(dev, node,
					    "semtech,use-filter-corrections",
					    use, use_corr_min, use_corr_max,
					    ARRAY_SIZE(use));
		if (ret)
			return ret;
		p->avga_filt |= FIELD_PREP(SX9338_USE_CORR_NODET, use[0] & 0xf) |
				FIELD_PREP(SX9338_USE_CORR_DETPOS, use[1] & 0xf) |
				FIELD_PREP(SX9338_USE_CORR_DETNEG, use[2] & 0xf);
	}

	ret = sx9338_prop_index(dev, node, "semtech,use-filter-factor",
				sx9338_use_factors,
				ARRAY_SIZE(sx9338_use_factors), 0, &idx);
	if (ret)
		return ret;
	p->avga_filt |= FIELD_PREP(SX9338_USE_FACT, idx);

	/* Saturation */
	p->adv_dig2 = 0;
	if (!fwnode_property_read_string(node, "semtech,saturation-mode",
					 &mode)) {
		if (!strcmp(mode, "detect"))
			val = SX9338_SAT_CANCEL_DETECT;
		else if (!strcmp(mode, "compensate"))
			val = SX9338_SAT_CANCEL_COMP;
		else
			return dev_err_probe(dev, -EINVAL,
					     "invalid saturation mode\n");
		p->adv_dig2 |= FIELD_PREP(SX9338_SAT_CANCEL, val);
	}

	ret = sx9338_prop_index(dev, node, "semtech,saturation-threshold",
				sx9338_sat_thresholds,
				ARRAY_SIZE(sx9338_sat_thresholds), 0, &idx);
	if (ret)
		return ret;
	p->adv_dig2 |= FIELD_PREP(SX9338_SAT_THRESH, idx);

	ret = sx9338_prop_index(dev, node, "semtech,saturation-debounce-samples",
				sx9338_samples, ARRAY_SIZE(sx9338_samples), 0,
				&idx);
	if (ret)
		return ret;
	p->adv_dig2 |= FIELD_PREP(SX9338_SAT_DEB, idx);

	/* Reference correction */
	p->adv_dig3 = 0;
	p->adv_dig4 = 0;
	for (i = 0; i < SX9338_NUM_REF_ENGINES; i++) {
		ret = sx9338_parse_ref_coefs(dev, node, p, i);
		if (ret)
			return ret;
	}

	return 0;
}

static int sx9338_parse_fw(struct sx9338_data *data)
{
	static const char * const ref_phase[] = {
		"semtech,ref-a-phase", "semtech,ref-b-phase",
	};
	static const char * const ref_init[] = {
		"semtech,ref-a-init-value", "semtech,ref-b-init-value",
	};
	struct device *dev = data->dev;
	unsigned int i, ph;
	bool sat = false;
	u32 val, idx;
	s32 init;
	int ret;

	ret = sx9338_prop_u32(dev, dev_fwnode(dev), "semtech,scan-period-us",
			      4192256, 102400, &val);
	if (ret)
		return ret;
	data->scan_period = clamp_val(DIV_ROUND_CLOSEST(val, 2048), 1,
				      FIELD_MAX(SX9338_SCAN_PERIOD));

	ret = sx9338_prop_index(dev, dev_fwnode(dev),
				"semtech,doze-scan-factor",
				sx9338_doze_factors,
				ARRAY_SIZE(sx9338_doze_factors), 0, &idx);
	if (ret)
		return ret;
	data->doze = idx;

	device_for_each_child_node_scoped(dev, child) {
		if (!fwnode_name_eq(child, "channel"))
			continue;

		ret = fwnode_property_read_u32(child, "reg", &ph);
		if (ret)
			return dev_err_probe(dev, ret, "missing phase number\n");
		if (ph >= SX9338_NUM_PHASES || data->phen & BIT(ph))
			return dev_err_probe(dev, -EINVAL,
					     "invalid phase %u\n", ph);

		ret = sx9338_parse_phase(data, child, &data->phase[ph]);
		if (ret)
			return ret;

		data->phen |= BIT(ph);
		if (FIELD_GET(SX9338_SAT_CANCEL, data->phase[ph].adv_dig2))
			sat = true;
	}

	if (!data->phen)
		return dev_err_probe(dev, -EINVAL, "no phase described\n");

	for (i = 0; i < SX9338_NUM_REF_ENGINES; i++) {
		data->ref_corr[i] = 0;
		if (!device_property_present(dev, ref_phase[i]))
			continue;

		ret = device_property_read_u32(dev, ref_phase[i], &val);
		if (ret || !(data->phen & BIT(val)))
			return dev_err_probe(dev, -EINVAL, "invalid %s\n",
					     ref_phase[i]);
		data->ref_corr[i] = SX9338_REF_ENABLE |
				    FIELD_PREP(SX9338_REF_PHASE, val);

		if (device_property_present(dev, ref_init[i])) {
			ret = device_property_read_u32(dev, ref_init[i],
						       (u32 *)&init);
			if (ret || init < -2097152 || init > 2097151)
				return dev_err_probe(dev, -EINVAL,
						     "invalid %s\n",
						     ref_init[i]);
			data->ref_corr[i] |= FIELD_PREP(SX9338_REF_CAL,
							init & GENMASK(21, 0));
		} else {
			data->ref_corr[i] |= SX9338_REF_INIT_USEFUL;
		}
	}

	data->irq_cfg0 = FIELD_PREP(SX9338_IRQ_CFG0_PROG2,
				    SX9338_PROG2_BODY_TABLE);
	data->irq_msk = SX9338_IRQ_CLOSE | SX9338_IRQ_FAR |
			SX9338_IRQ_COMPDONE | SX9338_IRQ_PROG2;
	if (sat) {
		data->irq_cfg0 |= FIELD_PREP(SX9338_IRQ_CFG0_PROG0,
					     SX9338_PROG0_SAT);
		data->irq_msk |= SX9338_IRQ_PROG0;
	}

	return 0;
}

static void sx9338_setup_channels(struct sx9338_data *data)
{
	struct iio_dev *indio_dev = data->indio_dev;
	unsigned int ph, n = 0;

	for_each_set_bit(ph, &data->phen, SX9338_NUM_PHASES) {
		data->channels[n] = (struct iio_chan_spec) {
			.type = IIO_PROXIMITY,
			.indexed = 1,
			.channel = ph,
			.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
			.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),
			.event_spec = sx9338_events,
			.num_event_specs = ARRAY_SIZE(sx9338_events),
			.ext_info = sx9338_ext_info,
			.scan_index = n,
			.scan_type = {
				.sign = 's',
				.realbits = SX9338_DATA_BITS,
				.storagebits = 32,
				.shift = SX9338_DATA_SHIFT,
				.endianness = IIO_CPU,
			},
		};
		n++;
	}
	data->channels[n] = (struct iio_chan_spec)IIO_CHAN_SOFT_TIMESTAMP(n);

	indio_dev->channels = data->channels;
	indio_dev->num_channels = n + 1;
}

static void sx9338_stop_work(void *arg)
{
	struct sx9338_data *data = arg;

	scoped_guard(mutex, &data->lock)
		data->shutdown = true;

	cancel_delayed_work_sync(&data->recovery_work);
	cancel_delayed_work_sync(&data->health_work);
	cancel_work_sync(&data->psy_work);
}

static void sx9338_chip_off(void *arg)
{
	struct sx9338_data *data = arg;

	guard(mutex)(&data->lock);
	if (!data->failed && !data->paused)
		sx9338_command(data, SX9338_CMD_PAUSE);
}

static void sx9338_psy_unregister(void *arg)
{
	struct sx9338_data *data = arg;

	power_supply_unreg_notifier(&data->psy_nb);
}

static int sx9338_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct sx9338_data *data;
	unsigned int info;
	u32 trigger;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->dev = dev;
	data->indio_dev = indio_dev;
	data->irq = client->irq;
	i2c_set_clientdata(client, indio_dev);

	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&data->recovery_work, sx9338_recovery_work);
	INIT_DEFERRABLE_WORK(&data->health_work, sx9338_health_work);
	INIT_WORK(&data->psy_work, sx9338_psy_work);

	if (data->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "no interrupt\n");

	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable vdd\n");

	data->regmap = devm_regmap_init_i2c(client, &sx9338_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "regmap init failed\n");

	ret = sx9338_parse_fw(data);
	if (ret)
		return ret;

	trigger = irq_get_trigger_type(data->irq);
	if (trigger & (IRQ_TYPE_LEVEL_HIGH | IRQ_TYPE_EDGE_RISING))
		data->irq_ctrl = SX9338_IRQ_CTRL_POLARITY_HIGH;

	ret = regmap_read(data->regmap, SX9338_REG_INFO, &info);
	if (ret)
		return dev_err_probe(dev, ret, "chip not responding\n");
	if (FIELD_GET(SX9338_INFO_WHOAMI, info) != SX9338_WHOAMI)
		return dev_err_probe(dev, -ENODEV, "unknown chip id 0x%02lx\n",
				     FIELD_GET(SX9338_INFO_WHOAMI, info));
	dev_dbg(dev, "revision 0x%02lx\n",
		FIELD_GET(SX9338_INFO_REVISION, info));

	ret = devm_add_action_or_reset(dev, sx9338_chip_off, data);
	if (ret)
		return ret;

	scoped_guard(mutex, &data->lock)
		ret = sx9338_init_chip(data);
	if (ret)
		return dev_err_probe(dev, ret, "chip setup failed\n");

	data->irq_enabled = true;
	ret = devm_request_threaded_irq(dev, data->irq, sx9338_irq_handler,
					sx9338_irq_thread, IRQF_ONESHOT,
					"sx9338", data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	ret = devm_add_action_or_reset(dev, sx9338_stop_work, data);
	if (ret)
		return ret;

	indio_dev->name = "sx9338";
	indio_dev->info = &sx9338_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	sx9338_setup_channels(data);

	data->trig = devm_iio_trigger_alloc(dev, "%s-dev%d", indio_dev->name,
					    iio_device_id(indio_dev));
	if (!data->trig)
		return -ENOMEM;
	data->trig->ops = &sx9338_trigger_ops;
	iio_trigger_set_drvdata(data->trig, indio_dev);

	ret = devm_iio_trigger_register(dev, data->trig);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register trigger\n");

	ret = devm_iio_triggered_buffer_setup(dev, indio_dev,
					      iio_pollfunc_store_time,
					      sx9338_trigger_handler, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up buffer\n");

	data->ext_power = power_supply_is_system_supplied();
	data->psy_nb.notifier_call = sx9338_psy_notifier;
	ret = power_supply_reg_notifier(&data->psy_nb);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register supply notifier\n");
	ret = devm_add_action_or_reset(dev, sx9338_psy_unregister, data);
	if (ret)
		return ret;

	queue_delayed_work(system_wq, &data->health_work,
			   msecs_to_jiffies(SX9338_HEALTH_PERIOD_MS));

	return devm_iio_device_register(dev, indio_dev);
}

static int sx9338_suspend(struct device *dev)
{
	struct sx9338_data *data = iio_priv(dev_get_drvdata(dev));
	bool wake = device_may_wakeup(dev);
	int ret;

	cancel_delayed_work_sync(&data->health_work);
	cancel_delayed_work_sync(&data->recovery_work);
	cancel_work_sync(&data->psy_work);

	/* As a wakeup source the chip keeps measuring. */
	if (!wake)
		sx9338_irq_off_sync(data);

	guard(mutex)(&data->lock);
	data->suspended = true;
	if (wake || data->failed)
		return 0;

	ret = sx9338_command(data, SX9338_CMD_PAUSE);
	if (ret)
		dev_warn(dev, "failed to pause: %d\n", ret);
	else
		data->paused = true;

	return 0;
}

static int sx9338_resume(struct device *dev)
{
	struct sx9338_data *data = iio_priv(dev_get_drvdata(dev));
	unsigned int src;
	int ret;

	scoped_guard(mutex, &data->lock) {
		data->suspended = false;

		if (data->failed) {
			sx9338_schedule_recovery(data, 0);
			break;
		}

		if (data->paused) {
			ret = sx9338_command(data, SX9338_CMD_UNPAUSE);
			if (ret) {
				sx9338_fault(data);
				break;
			}
			data->paused = false;

			/* The status is stale until the next conversion. */
			data->settling = true;
			ret = sx9338_write_irq_mask(data);
			if (ret) {
				sx9338_fault(data);
				break;
			}
		}

		if (data->irq_deferred) {
			data->irq_deferred = false;
			ret = regmap_read(data->regmap, SX9338_REG_IRQ_SRC,
					  &src);
			if (!ret && (src & SX9338_IRQ_RESET))
				ret = -EIO;
			if (!ret && !data->settling)
				ret = sx9338_update_levels(data,
							   iio_get_time_ns(data->indio_dev));
			if (ret) {
				sx9338_fault(data);
				break;
			}
		}

		sx9338_irq_on(data);
	}

	queue_delayed_work(system_wq, &data->health_work,
			   msecs_to_jiffies(SX9338_HEALTH_PERIOD_MS));
	schedule_work(&data->psy_work);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sx9338_pm_ops, sx9338_suspend, sx9338_resume);

static const struct of_device_id sx9338_of_match[] = {
	{ .compatible = "semtech,sx9338" },
	{ }
};
MODULE_DEVICE_TABLE(of, sx9338_of_match);

static const struct i2c_device_id sx9338_id[] = {
	{ "sx9338" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sx9338_id);

static struct i2c_driver sx9338_driver = {
	.driver = {
		.name = "sx9338",
		.of_match_table = sx9338_of_match,
		.pm = pm_sleep_ptr(&sx9338_pm_ops),
	},
	.probe = sx9338_probe,
	.id_table = sx9338_id,
};
module_i2c_driver(sx9338_driver);

MODULE_AUTHOR("masterxq <masterxq@users.noreply.github.com>");
MODULE_DESCRIPTION("Semtech SX9338 capacitive proximity sensor");
MODULE_LICENSE("GPL");
