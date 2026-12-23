// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6359 fuel gauge (FGADC): battery current, coulomb counter and
 * state of charge.
 *
 * The FGADC of the MT6359 PMIC measures the battery current over the sense
 * resistor and integrates it in hardware: every 0.5 s (one tick of the time
 * counter NTER) the mean current of that half second is added to the 32 bit
 * coulomb counter CAR. The bootloader enables the gauge (FG_ON) and resets
 * the counters only when the battery was removed or the device was off for a
 * long time; the counters keep running across reboots and system sleep. This
 * driver never enables, resets or recalibrates the gauge.
 *
 * Readings are taken with the software latch handshake in FGADC_CON1, which
 * copies current and counters into the readable registers:
 *   FG_SW_READ_PRE (bit 0) = 1, wait for FG_LATCHDATA_ST (bit 15) = 1,
 *   read, FG_SW_CLEAR (bit 3) = 1 and FG_SW_READ_PRE = 0, wait for
 *   FG_LATCHDATA_ST = 0, FG_SW_CLEAR = 0.
 * Only bits 0 and 3 are touched; the reset bits of the same register are
 * written back as read.
 *
 * Register layout, handshake and scaling follow the vendor kernel
 * (mt6359_gauge.c: fgauge_read_current(), fgauge_get_coulomb() and
 * fgauge_get_time(), GPL-2.0): current LSB 610.352 uA at a 5 mOhm sense resistor, time LSB
 * 0.5 s; one CAR LSB is one current LSB for one tick (84.77 nAh, rounded to
 * 85 nAh by the vendor). The vendor driver scales current and charge by
 * 5 mOhm / R_FG_VALUE and by the board CAR_TUNE_VALUE; here both are one
 * effective "shunt-resistor-micro-ohms" from the device tree.
 *
 * The current reported is FG_CIC2, the mean current of the last completed
 * tick. CAR lags by one tick: FG_CIC2 is added to CAR at the next tick, so a
 * latched CAR holds the charge up to the start of the last completed tick,
 * 0.5..1 s before the latch, and CAR + FG_CIC2 the charge up to the last tick.
 * Current and charge agree by construction. FG_CURRENT_OUT
 * (the vendor's current) is a much shorter sample: on battery it includes the
 * CPU burst of the very read that latches it and reads 80..90 mA more
 * discharge than the counter.
 *
 * This is the battery power supply of the board: voltage and temperature come
 * from IIO channels (MT6359 AUXADC BATADC and the battery NTC), the design
 * data and the open circuit voltage table from the monitored battery.
 *
 * State of charge: the driver keeps the counter value at which the battery
 * would be empty ("CAR at 0 %"); the capacity is the counter distance from it
 * relative to the full charge. That reference is set
 *   - at probe from the open circuit voltage (terminal voltage corrected by
 *     current times internal resistance), unless a stored reference is valid,
 *   - to "full" when the charger reports a full battery and the voltage
 *     estimate shows at least 90 %,
 *   - downwards when the battery voltage shows less than 10 % while the
 *     counter still shows more (two polls in a row).
 * The reference and learned full charge are kept in two spare registers
 * RG_SYSTEM_INFO_CON1/2, which retain their contents while the PMIC is powered.
 * An uninterrupted discharge from full to a verified low point provides a new
 * estimate of the usable full charge. When the counter has reset, the driver
 * starts over with the design capacity and the voltage estimate.
 *
 * Across system suspend the driver logs the charge drawn between its noirq
 * suspend and noirq resume, i.e. the average battery current while asleep.
 * CAR + FG_CIC2 gives the exact charge between the last ticks before both
 * latches. The part of the tick before the suspend latch (awake) is taken
 * out and the part of the tick before the resume latch (asleep) is added,
 * each at the mean current of the preceding tick; the position of the
 * suspend latch within its tick follows from the tick count and the time
 * asleep. Without this, the 0.5..1 s of awake current still in the pipeline
 * at the suspend latch would be booked as sleep current. The mean current of
 * the last tick before the resume latch is logged as well: it lies entirely
 * in the sleep and carries no estimate.
 * The debugfs file mt6359-gauge/raw shows one latched set of raw registers.
 */
#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/fixp-arith.h>
#include <linux/iio/consumer.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>

#define MT6359_FGADC_CON0		0xd08
#define MT6359_FGADC_CON1		0xd0a
#define MT6359_FGADC_CAR_CON0		0xd16
#define MT6359_FGADC_CAR_CON1		0xd18
#define MT6359_FGADC_NTER_CON0		0xd38
#define MT6359_FGADC_NTER_CON1		0xd3a
#define MT6359_FGADC_CUR_CON0		0xd8a
#define MT6359_FGADC_CUR_CON3		0xd90
#define MT6359_FGADC_OFFSET_CON0	0xd92
#define MT6359_SYSTEM_INFO_CON1		0xd9c
#define MT6359_SYSTEM_INFO_CON2		0xd9e

#define FG_ON				BIT(0)
#define FG_SW_READ_PRE			BIT(0)
#define FG_SW_CLEAR			BIT(3)
#define FG_LATCHDATA_ST			BIT(15)
#define FG_NTER_29_16			GENMASK(13, 0)

/* CON1 holds the low 16 bits and CON2 the high 16 bits of the record. */
#define FG_STATE_MAGIC_MASK		GENMASK(31, 28)
#define FG_STATE_MAGIC			0xb
#define FG_STATE_SCALE_MASK		GENMASK(27, 21)
#define FG_STATE_REF_MASK		GENMASK(20, 0)
#define FG_STATE_REF_SHIFT		11
#define FG_STATE_SCALE_MIN		500	/* permille of the design charge */
#define FG_STATE_SCALE_STEP		5
#define FG_STATE_SCALE_DESIGN		1000
#define FG_STATE_SCALE_MAX		1100

/* Legacy record: magic plus a signed, unscaled 28-bit reference. */
#define FG_REF_MAGIC_MASK		GENMASK(15, 12)
#define FG_REF_MAGIC			0xa
#define FG_REF_BITS			28

/* LSBs at the reference sense resistor */
#define FG_REF_SHUNT_UOHM		5000
#define FG_CUR_LSB_NA			610352LL	/* 610.352 uA */
#define FG_TICK_MS			500		/* NTER */
#define FG_NTER_MASK			GENMASK(29, 0)
#define FG_CAR_LSB_NAS			(FG_CUR_LSB_NA * FG_TICK_MS / 1000)

#define FG_POLL_MS			30000
/* counters younger than the uptime plus this were reset during this boot */
#define FG_RESET_MARGIN_S		120
/* largest accepted difference of a stored reference to the OCV estimate */
#define FG_REF_MAX_DIFF			2000		/* 0.01 % */
/*
 * After charging the voltage takes hours to come down to the open circuit
 * voltage: an estimate above the stored reference by less than this is no
 * reason to drop the reference
 */
#define FG_REF_MAX_RELAX_UV		200000
/* low battery correction: voltage estimate below, counter above it by */
#define FG_LOW_CAP			1000		/* 0.01 % */
#define FG_LOW_DIFF			500		/* 0.01 % */
/* "full" from the charger needs at least this from the voltage estimate */
#define FG_FULL_CAP			9000		/* 0.01 % */
#define FG_THR_HYST			5		/* % */
#define FG_LEARN_MIN_TEMP		150		/* 0.1 C */
#define FG_LEARN_MAX_TEMP		400		/* 0.1 C */

struct mt6359_gauge_sample {
	s16 cur;		/* FG_CURRENT_OUT, short term sample */
	s16 cic2;		/* FG_CIC2, mean of the last tick, added to CAR next */
	s32 car;
	u32 nter;
};

struct mt6359_gauge {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply_battery_info *info;
	struct iio_channel *voltage;
	struct iio_channel *temperature;
	struct delayed_work work;
	struct mutex lock;		/* latch handshake and the state below */
	u32 shunt_uohm;
	bool fg_on;
	bool ready;
	int status;
	int full_scale;
	int full_uah;
	s64 full_lsb;			/* full charge in CAR LSB */
	s32 car_zero;			/* CAR at 0 % */
	int last_cap;			/* last capacity reported, % */
	bool full_checked;
	bool learn_active;
	s32 learn_full_car;
	bool low_pending;
	bool low_learn;
	u32 low_nter;
	s32 win_car;			/* CAR and time at the last poll */
	u32 win_nter;
	ktime_t win_t;
	int avg_ua;			/* mean current between the last two polls */
	s32 sleep_car;
	s16 sleep_cic2;
	u32 sleep_nter;
	ktime_t sleep_t;
	bool sleep_valid;
	/* charge thresholds in %, applied to the charger that supplies us */
	int thr_start;
	int thr_end;
	bool thr_hold;			/* charging held off by the thresholds */
	/* start of the time on external power, for the summary at its end */
	bool ext_on;
	s32 ext_car;
	int ext_cap;
	ktime_t ext_t;
	int sleep_cv_uv;		/* charge voltage to restore after sleep */
	struct dentry *debugfs;
};

static int mt6359_gauge_latch(struct mt6359_gauge *g,
			      struct mt6359_gauge_sample *s, int *offset)
{
	unsigned int st, cur, cic2, lo, hi, nlo, nhi, off;
	int ret, ret2;

	ret = regmap_update_bits(g->regmap, MT6359_FGADC_CON1, FG_SW_READ_PRE,
				 FG_SW_READ_PRE);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(g->regmap, MT6359_FGADC_CON1, st,
				       st & FG_LATCHDATA_ST, 20, 20000);
	if (!ret)
		ret = regmap_read(g->regmap, MT6359_FGADC_CUR_CON0, &cur);
	if (!ret)
		ret = regmap_read(g->regmap, MT6359_FGADC_CUR_CON3, &cic2);
	if (!ret)
		ret = regmap_read(g->regmap, MT6359_FGADC_CAR_CON0, &lo);
	if (!ret)
		ret = regmap_read(g->regmap, MT6359_FGADC_CAR_CON1, &hi);
	if (!ret)
		ret = regmap_read(g->regmap, MT6359_FGADC_NTER_CON0, &nlo);
	if (!ret)
		ret = regmap_read(g->regmap, MT6359_FGADC_NTER_CON1, &nhi);
	if (!ret && offset)
		ret = regmap_read(g->regmap, MT6359_FGADC_OFFSET_CON0, &off);

	/* release the latch in any case, like the vendor code */
	ret2 = regmap_update_bits(g->regmap, MT6359_FGADC_CON1,
				  FG_SW_READ_PRE | FG_SW_CLEAR, FG_SW_CLEAR);
	if (!ret2)
		ret2 = regmap_read_poll_timeout(g->regmap, MT6359_FGADC_CON1, st,
						!(st & FG_LATCHDATA_ST), 20, 20000);
	if (!ret2)
		ret2 = regmap_update_bits(g->regmap, MT6359_FGADC_CON1,
					  FG_SW_CLEAR, 0);
	if (ret || ret2)
		return ret ?: ret2;

	s->cur = (s16)cur;
	s->cic2 = (s16)cic2;
	s->car = (s32)((hi & 0xffff) << 16 | (lo & 0xffff));
	s->nter = (nhi & FG_NTER_29_16) << 16 | (nlo & 0xffff);
	if (offset)
		*offset = (s16)off;
	return 0;
}

/*
 * The products below stay far inside s64 (|raw| < 2^31, constants < 2^31),
 * the divisors do not fit into the s32 divisor of div_s64(): use div64_s64().
 */
static int mt6359_gauge_ua(struct mt6359_gauge *g, s64 raw)
{
	return div64_s64(raw * FG_CUR_LSB_NA * FG_REF_SHUNT_UOHM,
			 (s64)g->shunt_uohm * 1000);
}

static s64 mt6359_gauge_uah(struct mt6359_gauge *g, s64 car)
{
	return div64_s64(car * FG_CAR_LSB_NAS * FG_REF_SHUNT_UOHM,
			 (s64)g->shunt_uohm * 3600 * 1000);
}

static s64 mt6359_gauge_uah_to_lsb(struct mt6359_gauge *g, s64 uah)
{
	return mul_u64_u64_div_u64(uah, (u64)g->shunt_uohm * 3600 * 1000,
				   FG_CAR_LSB_NAS * FG_REF_SHUNT_UOHM);
}

/* CAR wraps at 32 bits. A battery's worth of charge is well below half that. */
static s32 mt6359_gauge_car_delta(s32 car, s32 old_car)
{
	return (s32)((u32)car - (u32)old_car);
}

static bool mt6359_gauge_counter_running(u32 nter, u32 old_nter, s64 ms)
{
	u32 ticks = (nter - old_nter) & FG_NTER_MASK;

	/* Allow clock skew and sampling time, including a tick at either end. */
	return abs((s64)ticks * FG_TICK_MS - ms) <= 2 * FG_TICK_MS + ms / 100;
}

static int mt6359_gauge_voltage(struct mt6359_gauge *g, int *uv)
{
	int ret = iio_read_channel_processed(g->voltage, uv);

	if (ret < 0)
		return ret;
	*uv *= 1000;
	return 0;
}

/* temperature in 0.1 degrees Celsius */
static int mt6359_gauge_temp(struct mt6359_gauge *g, int *temp)
{
	int ret;

	if (!g->temperature)
		return -ENODATA;
	ret = iio_read_channel_processed(g->temperature, temp);
	if (ret < 0)
		return ret;
	*temp /= 100;
	return 0;
}

/* capacity in 0.01 % at counter value car, not clamped; lock held */
static s64 mt6359_gauge_cap(struct mt6359_gauge *g, s32 car)
{
	return div64_s64((s64)mt6359_gauge_car_delta(car, g->car_zero) * 10000,
			 g->full_lsb);
}

static int mt6359_gauge_cap_clamped(struct mt6359_gauge *g, s32 car)
{
	return clamp_t(s64, mt6359_gauge_cap(g, car), 0, 10000);
}

static int mt6359_gauge_ocv_to_cap(const struct power_supply_battery_info *info,
				   int uv, int temp)
{
	int i, lower = -1, upper = -1;
	int lower_cap, upper_cap;

	/* Use both neighbouring curves so crossing a temperature step is smooth. */
	for (i = 0; i < POWER_SUPPLY_OCV_TEMP_MAX && info->ocv_table[i]; i++) {
		int t = info->ocv_temp[i] * 10;

		if (t <= temp && (lower < 0 || info->ocv_temp[i] > info->ocv_temp[lower]))
			lower = i;
		if (t >= temp && (upper < 0 || info->ocv_temp[i] < info->ocv_temp[upper]))
			upper = i;
	}
	if (lower < 0)
		lower = upper;
	if (upper < 0)
		upper = lower;
	lower_cap = power_supply_ocv2cap_simple(info->ocv_table[lower],
						info->ocv_table_size[lower], uv);
	upper_cap = power_supply_ocv2cap_simple(info->ocv_table[upper],
						info->ocv_table_size[upper], uv);
	return fixp_linear_interpolate(info->ocv_temp[lower] * 10, lower_cap * 100,
				       info->ocv_temp[upper] * 10, upper_cap * 100,
				       temp);
}

/* open circuit voltage in uV at a capacity in %, from the first OCV curve */
static int mt6359_gauge_cap_to_ocv(const struct power_supply_battery_info *info, int cap)
{
	const struct power_supply_battery_ocv_table *t = info->ocv_table[0];
	int i;

	/* the curve is sorted by falling capacity */
	for (i = 1; i < info->ocv_table_size[0]; i++)
		if (t[i].capacity <= cap)
			return fixp_linear_interpolate(t[i].capacity, t[i].ocv,
						       t[i - 1].capacity, t[i - 1].ocv, cap);
	return -EINVAL;
}

/* capacity in 0.01 % from the open circuit voltage estimate now */
static int mt6359_gauge_ocv_cap(struct mt6359_gauge *g,
				const struct mt6359_gauge_sample *s, bool log,
				int *measured_temp)
{
	int ua, uv, temp, cap, ret;
	int resistance = max(g->info->factory_internal_resistance_uohm, 0);

	ret = mt6359_gauge_voltage(g, &uv);
	if (ret)
		return ret;
	ret = mt6359_gauge_temp(g, &temp);
	if (measured_temp)
		*measured_temp = ret ? INT_MIN : temp;
	if (ret)
		temp = 250;
	if (power_supply_supports_temp2ri(g->info)) {
		int percent = power_supply_temp2resist_simple(g->info->resist_table,
							      g->info->resist_table_size,
							      DIV_ROUND_CLOSEST(temp, 10));

		resistance = div_s64((s64)resistance * percent, 100);
	}
	ua = mt6359_gauge_ua(g, s->cic2);
	/* terminal voltage = OCV + I * R, I positive while charging */
	uv -= div_s64((s64)ua * resistance, 1000000);
	cap = mt6359_gauge_ocv_to_cap(g->info, uv, temp);
	if (log)
		dev_info(g->dev, "OCV estimate %d mV at %d mA, %d.%d C: %d %%\n",
			 uv / 1000, ua / 1000, temp / 10, abs(temp % 10), cap / 100);
	return cap;
}

static void mt6359_gauge_set_full(struct mt6359_gauge *g, int scale)
{
	g->full_scale = scale;
	g->full_uah = div_s64((s64)g->info->charge_full_design_uah * scale, 1000);
	g->full_lsb = mt6359_gauge_uah_to_lsb(g, g->full_uah);
}

static void mt6359_gauge_store_ref(struct mt6359_gauge *g)
{
	u32 ref = (u32)g->car_zero >> FG_STATE_REF_SHIFT;
	u32 scale = (g->full_scale - FG_STATE_SCALE_MIN) / FG_STATE_SCALE_STEP;
	u32 state;
	int ret;

	/* Keep the original format readable until there is a learned capacity. */
	if (g->full_scale == FG_STATE_SCALE_DESIGN &&
	    sign_extend32(g->car_zero, FG_REF_BITS - 1) == g->car_zero)
		state = FIELD_PREP(FG_STATE_MAGIC_MASK, FG_REF_MAGIC) |
			((u32)g->car_zero & GENMASK(27, 0));
	else
		state = FIELD_PREP(FG_STATE_MAGIC_MASK, FG_STATE_MAGIC) |
			FIELD_PREP(FG_STATE_SCALE_MASK, scale) |
			FIELD_PREP(FG_STATE_REF_MASK, ref);

	/* Publish the magic last so a partial update cannot look valid. */
	ret = regmap_write(g->regmap, MT6359_SYSTEM_INFO_CON2, 0);
	if (!ret)
		ret = regmap_write(g->regmap, MT6359_SYSTEM_INFO_CON1, state & 0xffff);
	if (!ret)
		ret = regmap_write(g->regmap, MT6359_SYSTEM_INFO_CON2, state >> 16);
	if (ret)
		dev_warn(g->dev, "cannot store the reference: %d\n", ret);
}

static int mt6359_gauge_load_ref(struct mt6359_gauge *g)
{
	unsigned int lo, hi, state;
	int ret, scale;

	ret = regmap_read(g->regmap, MT6359_SYSTEM_INFO_CON1, &lo);
	if (!ret)
		ret = regmap_read(g->regmap, MT6359_SYSTEM_INFO_CON2, &hi);
	if (ret)
		return ret;
	state = (hi << 16) | (lo & 0xffff);
	if (FIELD_GET(FG_REF_MAGIC_MASK, hi) == FG_REF_MAGIC) {
		g->car_zero = sign_extend32(state, FG_REF_BITS - 1);
		return 0;
	}
	if (FIELD_GET(FG_STATE_MAGIC_MASK, state) != FG_STATE_MAGIC)
		return -ENOENT;
	scale = FG_STATE_SCALE_MIN + FIELD_GET(FG_STATE_SCALE_MASK, state) *
		FG_STATE_SCALE_STEP;
	if (scale > FG_STATE_SCALE_MAX)
		return -EINVAL;
	mt6359_gauge_set_full(g, scale);
	g->car_zero = (u32)FIELD_GET(FG_STATE_REF_MASK, state) << FG_STATE_REF_SHIFT;
	return 0;
}

/* set the reference so that the capacity at counter value car is cap; lock held */
static void mt6359_gauge_anchor(struct mt6359_gauge *g, s32 car, int cap)
{
	s64 used = div_s64(g->full_lsb * cap, 10000);

	g->car_zero = (u32)car - (u32)used;
	mt6359_gauge_store_ref(g);
}

/* Compare the stored reference with the OCV estimate, both in 0.01 % */
static bool mt6359_gauge_ref_plausible(struct mt6359_gauge *g, s64 ref_cap, int ocv_cap)
{
	int ref_uv, est_uv;

	if (ref_cap < -FG_REF_MAX_DIFF || ref_cap > 10000 + FG_REF_MAX_DIFF)
		return false;
	if (ocv_cap < 0 || abs(ref_cap - ocv_cap) <= FG_REF_MAX_DIFF)
		return true;
	if (ocv_cap < ref_cap)
		return false;
	ref_uv = mt6359_gauge_cap_to_ocv(g->info, clamp_t(s64, ref_cap, 0, 10000) / 100);
	est_uv = mt6359_gauge_cap_to_ocv(g->info, ocv_cap / 100);
	return ref_uv > 0 && est_uv > 0 && est_uv - ref_uv <= FG_REF_MAX_RELAX_UV;
}

/* initial reference at probe; lock held */
static int mt6359_gauge_init_ref(struct mt6359_gauge *g)
{
	struct mt6359_gauge_sample s;
	s64 ref_cap, uptime_s;
	int ocv_cap, ret;
	const char *why;

	ret = mt6359_gauge_latch(g, &s, NULL);
	if (ret)
		return ret;
	g->win_car = s.car;
	g->win_nter = s.nter;
	g->win_t = ktime_get_boottime();
	g->avg_ua = mt6359_gauge_ua(g, s.cic2);
	ocv_cap = mt6359_gauge_ocv_cap(g, &s, true, NULL);

	uptime_s = ktime_divns(g->win_t, NSEC_PER_SEC);
	if ((s64)s.nter * FG_TICK_MS / 1000 < uptime_s + FG_RESET_MARGIN_S) {
		why = "counters were reset during this boot";
	} else if (mt6359_gauge_load_ref(g)) {
		why = "no stored reference";
	} else {
		ref_cap = mt6359_gauge_cap(g, s.car);
		if (!mt6359_gauge_ref_plausible(g, ref_cap, ocv_cap)) {
			dev_info(g->dev, "stored reference gives %lld %%, OCV %d %%\n",
				 ref_cap / 100, ocv_cap / 100);
			why = "stored reference implausible";
		} else {
			dev_info(g->dev, "capacity %lld.%02lld %% from the stored reference (counters running for %u s)\n",
				 ref_cap / 100, abs(ref_cap % 100),
				 s.nter * FG_TICK_MS / 1000);
			return 0;
		}
	}

	if (ocv_cap < 0)
		return ocv_cap;
	dev_info(g->dev, "%s: capacity from the OCV estimate\n", why);
	mt6359_gauge_anchor(g, s.car, ocv_cap);
	return 0;
}

static int mt6359_gauge_get_status(struct mt6359_gauge *g)
{
	union power_supply_propval val;

	if (power_supply_am_i_supplied(g->psy) <= 0)
		return POWER_SUPPLY_STATUS_DISCHARGING;
	if (power_supply_get_property_from_supplier(g->psy, POWER_SUPPLY_PROP_STATUS,
						    &val))
		return POWER_SUPPLY_STATUS_CHARGING;
	switch (val.intval) {
	case POWER_SUPPLY_STATUS_FULL:
	case POWER_SUPPLY_STATUS_NOT_CHARGING:
	case POWER_SUPPLY_STATUS_CHARGING:
		return val.intval;
	default:
		return POWER_SUPPLY_STATUS_DISCHARGING;
	}
}

/* capacity in % as reported to user space; lock held */
static int mt6359_gauge_ui_cap(struct mt6359_gauge *g, s32 car)
{
	int cap = DIV_ROUND_CLOSEST(mt6359_gauge_cap_clamped(g, car), 100);

	/* 100 % only once the charger has finished */
	if (g->status == POWER_SUPPLY_STATUS_CHARGING)
		return min(cap, 99);
	return cap;
}

static bool mt6359_gauge_learning_temp(int temp)
{
	return temp >= FG_LEARN_MIN_TEMP && temp <= FG_LEARN_MAX_TEMP;
}

static bool mt6359_gauge_learn(struct mt6359_gauge *g, s32 car, int cap)
{
	int design = g->info->charge_full_design_uah;
	s32 discharged = mt6359_gauge_car_delta(g->learn_full_car, car);
	s64 charge, scale;

	g->learn_active = false;
	if (discharged <= 0)
		return false;
	charge = mt6359_gauge_uah(g, discharged);
	scale = div64_s64(charge * 10000000, (s64)design * (10000 - cap));
	if (scale < FG_STATE_SCALE_MIN || scale > FG_STATE_SCALE_MAX)
		return false;

	/* Use one quarter of the measured change per qualified cycle. */
	scale = DIV_ROUND_CLOSEST(g->full_scale * 3 + (int)scale,
				  4 * FG_STATE_SCALE_STEP) * FG_STATE_SCALE_STEP;
	if (scale == g->full_scale)
		return false;
	mt6359_gauge_set_full(g, scale);
	dev_info(g->dev, "learned full charge %d uAh\n", g->full_uah);
	return true;
}

/* Low battery: correct the reference and learn from a qualified discharge. */
static void mt6359_gauge_check_low(struct mt6359_gauge *g,
				   const struct mt6359_gauge_sample *s)
{
	int cap = mt6359_gauge_cap_clamped(g, s->car);
	int vcap, temp;
	bool correct, learn;

	if (g->status == POWER_SUPPLY_STATUS_CHARGING ||
	    g->status == POWER_SUPPLY_STATUS_FULL || s->cic2 >= 0)
		goto clear;
	vcap = mt6359_gauge_ocv_cap(g, s, false, &temp);
	if (vcap < 0 || vcap >= FG_LOW_CAP)
		goto clear;
	correct = cap - vcap > FG_LOW_DIFF;
	learn = g->learn_active && g->status == POWER_SUPPLY_STATUS_DISCHARGING &&
		mt6359_gauge_learning_temp(temp) &&
		-mt6359_gauge_ua(g, s->cic2) <= g->info->charge_full_design_uah / 10;
	if (!correct && !learn)
		goto clear;
	if (!g->low_pending || (learn && !g->low_learn && !correct)) {
		g->low_pending = true;
		g->low_learn = learn;
		g->low_nter = s->nter;
		return;
	}
	if (((s->nter - g->low_nter) & FG_NTER_MASK) < FG_POLL_MS / FG_TICK_MS)
		return;
	if (correct)
		dev_info(g->dev, "battery voltage shows %d %%, counter %d %%: following the voltage\n",
			 vcap / 100, cap / 100);
	if (learn && g->low_learn)
		learn = mt6359_gauge_learn(g, s->car, vcap);
	else
		learn = false;
	if (correct || learn)
		mt6359_gauge_anchor(g, s->car, vcap);
clear:
	g->low_pending = false;
}

/*
 * The charger reports full: that is 100 %, as for the vendor gauge, unless the
 * voltage shows much less. The MT6360 ends charging at about 4.40 V while
 * 300..450 mA still flow into the battery (CV 4.45 V);
 * relaxed that is 4.37 V or 95 % in the OCV table. A full report from the warm
 * zone (CV 4.2 V) ends at about 80 % and is not taken.
 */
static void mt6359_gauge_check_full(struct mt6359_gauge *g,
				    const struct mt6359_gauge_sample *s)
{
	int temp;
	int vcap = mt6359_gauge_ocv_cap(g, s, false, &temp);

	if (vcap < 0)
		return;
	g->full_checked = true;
	g->learn_active = false;
	if (vcap >= FG_FULL_CAP) {
		mt6359_gauge_anchor(g, s->car, 10000);
		g->learn_active = mt6359_gauge_learning_temp(temp);
		g->learn_full_car = s->car;
		dev_info(g->dev, "charger reports full: capacity 100 %%\n");
	} else {
		dev_info(g->dev, "charger reports full, but the voltage shows %d %%: capacity stays %d %%\n",
			 vcap / 100, mt6359_gauge_cap_clamped(g, s->car) / 100);
	}
}

/*
 * Charge thresholds: charging stops at the end threshold and starts again
 * below the start threshold, or FG_THR_HYST below the end if none is set. A
 * charger that is plugged in between the two does not start charging. At the
 * default end of 100 % the charger terminates on its own. Lock held.
 */
static void mt6359_gauge_check_thresholds(struct mt6359_gauge *g, int cap, bool supplied)
{
	int start = g->thr_start ?: max(g->thr_end - FG_THR_HYST, 1);

	if (g->thr_end >= 100)
		g->thr_hold = false;
	else if (cap >= g->thr_end * 100)
		g->thr_hold = true;
	else if (cap < start * 100)
		g->thr_hold = false;
	else if (!supplied)
		g->thr_hold = g->thr_start;
}

static struct power_supply *mt6359_gauge_get_charger(struct mt6359_gauge *g)
{
	struct power_supply *chg = power_supply_get_by_reference(dev_fwnode(g->dev),
								 "power-supplies");

	return IS_ERR(chg) ? NULL : chg;
}

/* Bring the charger in line; it ignores a behaviour that is already set */
static void mt6359_gauge_apply_hold(struct mt6359_gauge *g, bool hold)
{
	union power_supply_propval val = {
		.intval = hold ? POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
				 POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO,
	};
	struct power_supply *chg = mt6359_gauge_get_charger(g);
	int ret;

	if (!chg)
		return;
	ret = power_supply_set_property(chg, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &val);
	if (ret)
		dev_warn_ratelimited(g->dev, "cannot %s charging: %d\n",
				     hold ? "hold" : "release", ret);
	power_supply_put(chg);
}

/* One line when external power comes and one when it goes. Lock held. */
static void mt6359_gauge_report_supply(struct mt6359_gauge *g, s32 car, int cap, bool supplied)
{
	s64 s;

	if (supplied == g->ext_on)
		return;
	g->ext_on = supplied;
	if (supplied) {
		g->ext_car = car;
		g->ext_cap = cap;
		g->ext_t = ktime_get_boottime();
		dev_info(g->dev, "on external power at %d %%\n", cap);
		return;
	}
	s = ktime_ms_delta(ktime_get_boottime(), g->ext_t) / MSEC_PER_SEC;
	dev_info(g->dev, "on battery: %lld mAh charged in %lld:%02lld min, %d -> %d %%\n",
		 div_s64(mt6359_gauge_uah(g, mt6359_gauge_car_delta(car, g->ext_car)), 1000),
		 s / 60, s % 60, g->ext_cap, cap);
}

static void mt6359_gauge_work(struct work_struct *work)
{
	struct mt6359_gauge *g = container_of(to_delayed_work(work),
					      struct mt6359_gauge, work);
	struct mt6359_gauge_sample s;
	bool changed = false, thr_used = false, thr_old, hold = false;
	int status, cap, full_uah;
	ktime_t t;
	s64 ms;

	status = mt6359_gauge_get_status(g);

	mutex_lock(&g->lock);
	if (status != READ_ONCE(g->status)) {
		WRITE_ONCE(g->status, status);
		g->full_checked = false;
		changed = true;
	}
	if (status == POWER_SUPPLY_STATUS_CHARGING)
		g->learn_active = false;
	if (g->fg_on && !mt6359_gauge_latch(g, &s, NULL)) {
		t = ktime_get_boottime();
		ms = ktime_ms_delta(t, g->win_t);
		if (ms >= 1000) {
			if (mt6359_gauge_counter_running(s.nter, g->win_nter, ms)) {
				s32 delta = mt6359_gauge_car_delta(s.car, g->win_car);

				g->avg_ua = div64_s64(mt6359_gauge_uah(g, delta) * 3600 * 1000,
						      ms);
			} else {
				g->avg_ua = mt6359_gauge_ua(g, s.cic2);
				g->learn_active = false;
				g->low_pending = false;
			}
			g->win_car = s.car;
			g->win_nter = s.nter;
			g->win_t = t;
		}

		full_uah = g->full_uah;
		if (status == POWER_SUPPLY_STATUS_FULL && !g->full_checked)
			mt6359_gauge_check_full(g, &s);
		mt6359_gauge_check_low(g, &s);

		thr_old = g->thr_hold;
		mt6359_gauge_check_thresholds(g, mt6359_gauge_cap_clamped(g, s.car),
					      status != POWER_SUPPLY_STATUS_DISCHARGING);
		thr_used = thr_old || g->thr_hold;
		hold = g->thr_hold;

		cap = mt6359_gauge_ui_cap(g, s.car);
		mt6359_gauge_report_supply(g, s.car, cap, status != POWER_SUPPLY_STATUS_DISCHARGING);
		if (thr_used && hold != thr_old)
			dev_info(g->dev, "charge threshold: charging %s at %d %%\n",
				 hold ? "held" : "released", cap);
		if (cap != g->last_cap || full_uah != g->full_uah) {
			g->last_cap = cap;
			changed = true;
		}
	}
	mutex_unlock(&g->lock);

	/* a charger the thresholds never held is left to user space */
	if (thr_used)
		mt6359_gauge_apply_hold(g, hold);

	if (changed)
		power_supply_changed(g->psy);
	queue_delayed_work(system_freezable_power_efficient_wq, &g->work,
			   msecs_to_jiffies(FG_POLL_MS));
}

static void mt6359_gauge_external_power_changed(struct power_supply *psy)
{
	struct mt6359_gauge *g = power_supply_get_drvdata(psy);

	/* The supply can notify us before probe has initialized the gauge. */
	if (smp_load_acquire(&g->ready))
		mod_delayed_work(system_freezable_power_efficient_wq, &g->work, 0);
}

static void mt6359_gauge_disable_work(void *data)
{
	struct mt6359_gauge *g = data;

	disable_delayed_work_sync(&g->work);
}

static const enum power_supply_property mt6359_gauge_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

/* Estimate energy using the mean voltage of the rated discharge curve. */
static int mt6359_gauge_energy(struct mt6359_gauge *g, int cap)
{
	if (g->info->energy_full_design_uwh <= 0)
		return -ENODATA;

	return div64_s64((s64)g->info->energy_full_design_uwh * g->full_scale * cap,
			 1000 * 10000);
}

static int mt6359_gauge_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct mt6359_gauge *g = power_supply_get_drvdata(psy);
	struct mt6359_gauge_sample s;
	int ret = 0, uv;

	/* User space can read properties as soon as the supply is registered. */
	if (!smp_load_acquire(&g->ready))
		return -EAGAIN;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = READ_ONCE(g->status);
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return mt6359_gauge_voltage(g, &val->intval);
	case POWER_SUPPLY_PROP_TEMP:
		return mt6359_gauge_temp(g, &val->intval);
	case POWER_SUPPLY_PROP_TECHNOLOGY:
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		return power_supply_battery_info_get_prop(g->info, psp, val);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = READ_ONCE(g->thr_start);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = READ_ONCE(g->thr_end);
		return 0;
	default:
		break;
	}

	mutex_lock(&g->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = g->full_uah;
		goto out;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		val->intval = mt6359_gauge_energy(g, 10000);
		ret = min(val->intval, 0);
		goto out;
	default:
		break;
	}
	if (!g->fg_on) {
		ret = -ENODATA;
		goto out;
	}
	if (psp == POWER_SUPPLY_PROP_CURRENT_AVG) {
		val->intval = g->avg_ua;
		goto out;
	}
	ret = mt6359_gauge_latch(g, &s, NULL);
	if (ret)
		goto out;
	switch (psp) {
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = mt6359_gauge_ua(g, s.cic2);
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		ret = mt6359_gauge_voltage(g, &uv);
		if (!ret)
			val->intval = div_s64((s64)uv * mt6359_gauge_ua(g, s.cic2), 1000000);
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		/* the hardware counter, continuous across reboots and sleep */
		val->intval = mt6359_gauge_uah(g, s.car);
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		val->intval = div_s64((s64)mt6359_gauge_cap_clamped(g, s.car) *
				      g->full_uah, 10000);
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		val->intval = mt6359_gauge_energy(g, mt6359_gauge_cap_clamped(g, s.car));
		ret = min(val->intval, 0);
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = mt6359_gauge_ui_cap(g, s.car);
		break;
	default:
		ret = -EINVAL;
	}
out:
	mutex_unlock(&g->lock);
	return ret;
}

/*
 * User space sets the two thresholds one after the other in either order. A
 * value that crosses the other threshold therefore resets that one to its
 * default (start 0, end 100) instead of failing.
 */
static int mt6359_gauge_set_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     const union power_supply_propval *val)
{
	struct mt6359_gauge *g = power_supply_get_drvdata(psy);
	int ret = 0;

	if (!smp_load_acquire(&g->ready))
		return -EAGAIN;

	mutex_lock(&g->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		if (val->intval < 0 || val->intval >= 100)
			ret = -EINVAL;
		else
			WRITE_ONCE(g->thr_start, val->intval);
		if (!ret && g->thr_end <= g->thr_start)
			WRITE_ONCE(g->thr_end, 100);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 1 || val->intval > 100)
			ret = -EINVAL;
		else
			WRITE_ONCE(g->thr_end, val->intval);
		if (!ret && g->thr_start >= g->thr_end)
			WRITE_ONCE(g->thr_start, 0);
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&g->lock);

	if (!ret)
		mod_delayed_work(system_freezable_power_efficient_wq, &g->work, 0);
	return ret;
}

static int mt6359_gauge_property_is_writeable(struct power_supply *psy,
					      enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

static const struct power_supply_desc mt6359_gauge_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6359_gauge_props,
	.num_properties = ARRAY_SIZE(mt6359_gauge_props),
	.get_property = mt6359_gauge_get_property,
	.set_property = mt6359_gauge_set_property,
	.property_is_writeable = mt6359_gauge_property_is_writeable,
	.external_power_changed = mt6359_gauge_external_power_changed,
};

static int mt6359_gauge_raw_show(struct seq_file *sf, void *data)
{
	struct mt6359_gauge *g = dev_get_drvdata(sf->private);
	struct mt6359_gauge_sample s;
	unsigned int con0;
	int offset, ret, full_uah;
	s32 car_zero;

	mutex_lock(&g->lock);
	ret = regmap_read(g->regmap, MT6359_FGADC_CON0, &con0);
	if (!ret)
		ret = mt6359_gauge_latch(g, &s, &offset);
	car_zero = g->car_zero;
	full_uah = g->full_uah;
	mutex_unlock(&g->lock);
	if (ret)
		return ret;
	seq_printf(sf, "time %lld con0 0x%04x car %d nter %u cur %d cic2 %d offset %d car_zero %d full_uah %d\n",
		   ktime_to_ms(ktime_get_boottime()), con0, s.car, s.nter, s.cur,
		   s.cic2, offset, car_zero, full_uah);
	return 0;
}

static void mt6359_gauge_debugfs_remove(void *dir)
{
	debugfs_remove_recursive(dir);
}

static int mt6359_gauge_probe(struct platform_device *pdev)
{
	struct mt6397_chip *pmic = dev_get_drvdata(pdev->dev.parent);
	struct power_supply_config cfg = {};
	struct device *dev = &pdev->dev;
	struct mt6359_gauge *g;
	unsigned int con0;
	int ret;

	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->dev = dev;
	g->regmap = pmic ? pmic->regmap : NULL;
	if (!g->regmap)
		return dev_err_probe(dev, -ENODEV, "no PMIC regmap\n");
	g->status = POWER_SUPPLY_STATUS_UNKNOWN;
	g->last_cap = -1;
	g->thr_end = 100;
	ret = devm_mutex_init(dev, &g->lock);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, g);

	g->shunt_uohm = FG_REF_SHUNT_UOHM;
	device_property_read_u32(dev, "shunt-resistor-micro-ohms", &g->shunt_uohm);
	if (!g->shunt_uohm)
		return dev_err_probe(dev, -EINVAL, "invalid shunt-resistor-micro-ohms\n");

	g->voltage = devm_iio_channel_get(dev, "voltage");
	if (IS_ERR(g->voltage))
		return dev_err_probe(dev, PTR_ERR(g->voltage), "no voltage channel\n");
	g->temperature = devm_iio_channel_get(dev, "temperature");
	if (IS_ERR(g->temperature)) {
		ret = PTR_ERR(g->temperature);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "no temperature channel\n");
		g->temperature = NULL;
	}

	ret = regmap_read(g->regmap, MT6359_FGADC_CON0, &con0);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read FGADC_CON0\n");
	g->fg_on = con0 & FG_ON;
	if (!g->fg_on)
		dev_warn(dev, "gauge not enabled by the bootloader (FGADC_CON0 0x%04x): no current, charge or capacity\n",
			 con0);

	INIT_DELAYED_WORK(&g->work, mt6359_gauge_work);

	cfg.drv_data = g;
	cfg.fwnode = dev_fwnode(dev);
	g->psy = devm_power_supply_register(dev, &mt6359_gauge_desc, &cfg);
	if (IS_ERR(g->psy))
		return dev_err_probe(dev, PTR_ERR(g->psy), "cannot register the power supply\n");

	ret = devm_add_action_or_reset(dev, mt6359_gauge_disable_work, g);
	if (ret)
		return ret;
	g->info = g->psy->battery_info;
	if (!g->info || g->info->charge_full_design_uah <= 0 ||
	    !g->info->ocv_table_size[0])
		return dev_err_probe(dev, -EINVAL,
				     "battery needs a design capacity and an OCV table\n");
	mt6359_gauge_set_full(g, FG_STATE_SCALE_DESIGN);
	if (g->full_lsb < (1 << FG_STATE_REF_SHIFT) || g->full_lsb > S32_MAX / 2)
		return dev_err_probe(dev, -EINVAL, "design charge out of counter range\n");

	if (g->fg_on) {
		mutex_lock(&g->lock);
		ret = mt6359_gauge_init_ref(g);
		mutex_unlock(&g->lock);
		if (ret)
			return dev_err_probe(dev, ret, "cannot read the gauge\n");
		g->debugfs = debugfs_create_dir("mt6359-gauge", NULL);
		debugfs_create_devm_seqfile(dev, "raw", g->debugfs,
					    mt6359_gauge_raw_show);
		/* registered last: the directory goes before the file data */
		ret = devm_add_action_or_reset(dev, mt6359_gauge_debugfs_remove,
					       g->debugfs);
		if (ret)
			return ret;
	}

	/* Publish the initialized gauge to sysfs and the supply notifier. */
	smp_store_release(&g->ready, true);
	power_supply_changed(g->psy);
	queue_delayed_work(system_freezable_power_efficient_wq, &g->work, 0);
	dev_info(dev, "sense resistor %u uOhm, design %d uAh\n", g->shunt_uohm,
		 g->info->charge_full_design_uah);
	return 0;
}

/*
 * Nothing watches the end threshold while the system sleeps. Until it wakes
 * up the charger gets the open circuit voltage of the threshold as charge
 * voltage, which it cannot charge past.
 */
static int mt6359_gauge_suspend(struct device *dev)
{
	struct mt6359_gauge *g = dev_get_drvdata(dev);
	union power_supply_propval cv, val;
	struct power_supply *chg;
	int ocv;

	g->sleep_cv_uv = 0;
	if (g->thr_end >= 100 || !g->fg_on)
		return 0;
	ocv = mt6359_gauge_cap_to_ocv(g->info, g->thr_end);
	chg = mt6359_gauge_get_charger(g);
	if (!chg)
		return 0;
	if (ocv > 0 &&
	    !power_supply_get_property(chg, POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE, &cv) &&
	    cv.intval > ocv) {
		val.intval = ocv;
		if (power_supply_set_property(chg, POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
					      &val))
			dev_warn(dev, "cannot limit the charge voltage for sleep\n");
		else
			g->sleep_cv_uv = g->info->constant_charge_voltage_max_uv;
	}
	power_supply_put(chg);
	return 0;
}

static int mt6359_gauge_resume(struct device *dev)
{
	struct mt6359_gauge *g = dev_get_drvdata(dev);
	union power_supply_propval val = { .intval = g->sleep_cv_uv };
	struct power_supply *chg;

	if (!g->sleep_cv_uv)
		return 0;
	chg = mt6359_gauge_get_charger(g);
	if (!chg)
		return 0;
	if (power_supply_set_property(chg, POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE, &val))
		dev_warn(dev, "cannot restore the charge voltage\n");
	power_supply_put(chg);
	return 0;
}

/* charge drawn while the system sleeps, between the noirq phases */
static int mt6359_gauge_suspend_noirq(struct device *dev)
{
	struct mt6359_gauge *g = dev_get_drvdata(dev);
	struct mt6359_gauge_sample s;

	if (!g->fg_on)
		return 0;
	mutex_lock(&g->lock);
	g->sleep_valid = !mt6359_gauge_latch(g, &s, NULL);
	if (g->sleep_valid) {
		g->sleep_car = s.car;
		g->sleep_cic2 = s.cic2;
		g->sleep_nter = s.nter;
		g->sleep_t = ktime_get_boottime();
	}
	mutex_unlock(&g->lock);
	return 0;
}

/*
 * Charge in CAR LSB between the suspend latch (car_s, cic2_s, nter_s) and the
 * resume latch s, ms apart. The ticks before the latches start at T_s and T_r;
 * CAR + FG_CIC2 covers [T_s, T_r) exactly. The latches lie x and x + d after
 * them, with d = ms - ticks * 0.5 s known and both offsets within one tick;
 * x is taken from the middle of the range that allows.
 */
static s64 mt6359_gauge_sleep_lsb(struct mt6359_gauge *g,
				  const struct mt6359_gauge_sample *s, s64 ms)
{
	u32 ticks = (s->nter - g->sleep_nter) & FG_NTER_MASK;
	s64 d = ms - (s64)ticks * FG_TICK_MS;
	s64 lo = max_t(s64, 0, -d), hi = min_t(s64, FG_TICK_MS, FG_TICK_MS - d);
	s64 x = lo < hi ? (lo + hi) / 2 : FG_TICK_MS / 2;
	s64 lsb;

	lsb = (s64)mt6359_gauge_car_delta(s->car, g->sleep_car) +
	      s->cic2 - g->sleep_cic2;
	lsb -= div_s64((s64)g->sleep_cic2 * x, FG_TICK_MS);
	lsb += div_s64((s64)s->cic2 * clamp_t(s64, x + d, 0, FG_TICK_MS),
		       FG_TICK_MS);
	return lsb;
}

static int mt6359_gauge_resume_noirq(struct device *dev)
{
	struct mt6359_gauge *g = dev_get_drvdata(dev);
	struct mt6359_gauge_sample s;
	s64 uah, ms;

	if (!g->fg_on || !g->sleep_valid)
		return 0;
	mutex_lock(&g->lock);
	g->sleep_valid = false;
	if (!mt6359_gauge_latch(g, &s, NULL)) {
		ms = ktime_ms_delta(ktime_get_boottime(), g->sleep_t);
		uah = mt6359_gauge_uah(g, mt6359_gauge_sleep_lsb(g, &s, ms));
		if (ms > 0 && mt6359_gauge_counter_running(s.nter, g->sleep_nter, ms))
			dev_info(dev, "asleep %lld ms, %lld uAh, average %lld uA, last tick %d uA\n",
				 ms, uah, div64_s64(uah * 3600 * 1000, ms),
				 mt6359_gauge_ua(g, s.cic2));
	}
	mutex_unlock(&g->lock);
	return 0;
}

static const struct dev_pm_ops mt6359_gauge_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(mt6359_gauge_suspend, mt6359_gauge_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(mt6359_gauge_suspend_noirq,
				  mt6359_gauge_resume_noirq)
};

static const struct of_device_id mt6359_gauge_of_match[] = {
	{ .compatible = "mediatek,mt6359-gauge" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6359_gauge_of_match);

static struct platform_driver mt6359_gauge_driver = {
	.driver = {
		.name = "mt6359-gauge",
		.of_match_table = mt6359_gauge_of_match,
		.pm = pm_sleep_ptr(&mt6359_gauge_pm_ops),
	},
	.probe = mt6359_gauge_probe,
};
module_platform_driver(mt6359_gauge_driver);

MODULE_DESCRIPTION("MediaTek MT6359 fuel gauge");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
