// SPDX-License-Identifier: GPL-2.0
/*
 * Southchip SC8551A 2:1 charge pump and direct charging from a USB PD source
 * with a programmable supply (PPS).
 *
 * The pump halves the input voltage and doubles the current. It does not
 * regulate: the battery current follows from the input voltage, which the
 * driver of the primary pump therefore keeps adjusting at the PPS source. A
 * second pump can share the current. The main (buck) charger stays on with a
 * low current. It precharges, takes over at the end of the charge and after
 * any fault, and its own checks (temperature, charge thresholds) end direct
 * charging as well.
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/thermal.h>
#include <linux/unaligned.h>

#define SC8551_BAT_OVP			0x00
#define SC8551_BAT_OCP			0x02
#define   SC8551_PROT_DIS		BIT(7)	/* registers 00, 02 and 08 */
#define SC8551_AC_OVP			0x05
#define   SC8551_VDROP_400MV		BIT(4)
#define   SC8551_VDROP_DG_5MS		BIT(3)
#define   SC8551_AC_OVP_TH		GENMASK(2, 0)
#define SC8551_BUS_OVP			0x06
#define   SC8551_BUS_OVP_TH		GENMASK(6, 0)
#define SC8551_BUS_OCP			0x08
#define   SC8551_BUS_OCP_TH		GENMASK(3, 0)
#define SC8551_CONV_STAT		0x0a
#define   SC8551_TSHUT_FLAG		BIT(7)
#define   SC8551_VBUS_LOW_STAT		BIT(5)
#define   SC8551_VBUS_HIGH_STAT		BIT(4)
#define   SC8551_SS_TIMEOUT_FLAG	BIT(3)
#define   SC8551_SWITCHING_STAT		BIT(2)
#define   SC8551_CONV_OCP_FLAG		BIT(1)
#define   SC8551_PIN_DIAG_FLAG		BIT(0)
#define SC8551_CTRL			0x0b
#define   SC8551_FSW			GENMASK(6, 4)
#define   SC8551_FSW_500KHZ		4
#define   SC8551_WD_FLAG		BIT(3)
#define   SC8551_WD_DIS			BIT(2)
#define   SC8551_WD_TIMEOUT		GENMASK(1, 0)
#define   SC8551_WD_5S			2
#define SC8551_CHG_CTRL			0x0c
#define   SC8551_CHG_EN			BIT(7)
#define   SC8551_MODE			GENMASK(6, 5)
#define   SC8551_MODE_SECONDARY		1
#define   SC8551_MODE_PRIMARY		2
#define   SC8551_TSBUS_DIS		BIT(2)
#define   SC8551_TSBAT_DIS		BIT(1)
#define   SC8551_TDIE_DIS		BIT(0)
#define SC8551_INT_MASK			0x0f
#define   SC8551_INT_ALL		GENMASK(2, 0)	/* adapter, battery, ADC done */
#define SC8551_FLT_FLAG			0x11
#define   SC8551_FLT_BAT_OVP		BIT(7)
#define   SC8551_FLT_BAT_OCP		BIT(6)
#define   SC8551_FLT_BUS_OVP		BIT(5)
#define   SC8551_FLT_BUS_OCP		BIT(4)
#define   SC8551_FLT_TDIE		BIT(0)
#define SC8551_DEVICE_ID		0x13
#define   SC8551A_ID			0x51
#define SC8551_ADC_CTRL			0x14
#define   SC8551_ADC_EN			BIT(7)
#define   SC8551_ADC_IBUS_DIS		BIT(0)
#define SC8551_ADC_FN_DIS		0x15
#define   SC8551_ADC_TS_DIS		GENMASK(2, 1)	/* read-only, set by the pin function */
#define SC8551_ADC_IBUS			0x16
#define SC8551_ADC_VBUS			0x18
#define SC8551_ADC_VOUT			0x1c
#define SC8551_ADC_VBAT			0x1e
#define SC8551_ADC_IBAT			0x20
#define SC8551_ADC_TDIE			0x26
#define SC8551_REG_CTRL			0x2b
#define   SC8551_SS_TIMEOUT		GENMASK(7, 5)
#define   SC8551_SS_TIMEOUT_1500MS	6
#define   SC8551_IBAT_SNS_5MOHM		BIT(1)
#define SC8551_IBUS_DG			0x2e
#define   SC8551_IBUS_LOW_DG_5MS	BIT(3)
#define SC8551_ADC_TRIM			0x34
#define   SC8551_ADC_TRIM_EN		BIT(0)

#define SC8551_FLT_FATAL	(SC8551_FLT_BAT_OVP | SC8551_FLT_BAT_OCP | \
				 SC8551_FLT_BUS_OVP | SC8551_FLT_BUS_OCP | SC8551_FLT_TDIE)
#define SC8551_CONV_FATAL	(SC8551_TSHUT_FLAG | SC8551_SS_TIMEOUT_FLAG | \
				 SC8551_CONV_OCP_FLAG | SC8551_PIN_DIAG_FLAG)

/* thresholds of the hardware protection */
#define SC8551_BAT_OVP_SEL(uv)	(((uv) - 3475000) / 25000)
#define SC8551_BAT_OCP_SEL(ua)	(((ua) - 2000000) / 100000)
#define SC8551_BUS_OVP_SEL(uv)	(((uv) - 5950000) / 50000)
#define SC8551_BUS_OCP_SEL(ua)	(((ua) - 1000000) / 250000)
#define SC8551_AC_OVP_SEL(v)	((v) - 11)

#define SC8551_BUS_OVP_UV	10500000
/*
 * Per pump, with 1.5 A in regular operation. This also bounds the battery
 * current (8 A) on boards that do not connect the pumps to the battery shunt.
 */
#define SC8551_BUS_OCP_UA	2000000
#define SC8551_AC_OVP_V		12
/* headroom of the battery protection above the charge limits */
#define SC8551_BAT_OVP_MARGIN_UV	100000
#define SC8551_BAT_OCP_MARGIN_UA	2000000

/* regulation */
#define DC_VBAT_MIN_UV		3600000	/* below, the main charger works alone */
#define DC_ENTRY_CAPACITY	90
#define DC_ENTRY_UA		2500000	/* a lower limit is left to the main charger */
#define DC_EXIT_UA		2500000	/* taper current at which the main charger takes over */
#define DC_FLOOR_UA		2000000	/* lowest limit requested by thermal cooling */
#define DC_COOL_STEP_UA		500000
#define DC_MAIN_UA		500000	/* main charger while the pumps run */
#define DC_DUAL_UA		3000000	/* both pumps from this limit on */
#define DC_DUAL_IBUS_UA		1200000	/* ... once each gets enough for its undercurrent check */
#define DC_START_UV		500000	/* input above twice the battery voltage */
#define DC_START_UA		1500000	/* input current limit of the first request */
#define DC_MAX_OVER_UV		1000000	/* never more above twice the battery voltage */
#define DC_VSTEP_UV		20000
#define DC_ISTEP_UA		50000
#define DC_VMAX_UV		10000000
#define DC_IMAX_UA		3000000	/* cables without e-marker */
#define DC_TEMP_HYST		10	/* 0.1 C */
#define DC_KEEPALIVE_MS		5000	/* a PPS source gives up after 10 s of silence */
#define DC_POLL_RAMP_MS		200
#define DC_POLL_MS		1000
#define DC_TAPER_COUNT		5
#define DC_ERROR_COUNT		3
#define DC_MAX_FAILURES		3	/* per connected source */
#define DC_MAX_LOST		5	/* connections lost at the start, more count as failures */
#define DC_SRC_GONE_MS		5000	/* a hard reset is over in about 2 s */
#define DC_DROP_GONE_MS		60000	/* ... but an overloaded source may take longer */
#define DC_MAX_REPLUGS		3	/* fresh starts in a row before that counts */
#define DC_STABLE_MS		120000	/* a source that lasts this long is not a weak one */
#define DC_READY_MS		3000	/* for the first contract with the source */
#define DC_RETRY_MS		5000	/* after a failed start */

#define DC_MAX_STEPS		6

/* values of the online property of the TCPM source */
#define DC_SRC_FIXED		1
#define DC_SRC_PPS		2

static bool direct_charge = true;
module_param(direct_charge, bool, 0644);
MODULE_PARM_DESC(direct_charge, "charge through the pumps from USB PD PPS sources (default: on)");

struct sc8551_limit {
	u32 at;		/* upper end of the range: uV or C */
	u32 ua;
};

struct sc8551_reading {
	int vbus_uv;
	int ibus_ua;
	int vbat_uv;
	int vout_uv;
	int ibat_ua;
	int tdie_mc;
};

struct sc8551 {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	bool primary;
	bool active;
	/* the rest is used by the primary only */
	struct sc8551 *second;
	struct mutex lock;		/* the state of direct charging */
	struct delayed_work work;
	struct notifier_block nb;
	struct wakeup_source *ws;
	struct power_supply *src;
	struct power_supply *chg;
	struct power_supply *bat;
	struct sc8551_limit vsteps[DC_MAX_STEPS];
	struct sc8551_limit tsteps[DC_MAX_STEPS];
	int nvsteps;
	int ntsteps;
	int vidx;
	int tidx;
	unsigned long cool_state;
	bool running;
	bool done;			/* finished, the main charger tops up */
	int failures;
	int lost;
	bool src_gone;
	bool dropped;			/* a failure ended direct charging */
	int replugs;			/* fresh starts since the last stable run */
	ktime_t src_gone_since;
	ktime_t started;
	int errors;
	int taper;
	int req_uv;
	int req_ua;
	int src_max_uv;
	int src_max_ua;
	int src_cap_ua;			/* of a source that dropped out, 0 without */
	int in_ua;			/* last measured input current */
	int term_ua;			/* of the main charger, to restore */
	unsigned long req_time;
	struct dentry *debugfs;
};

static const struct regmap_config sc8551_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SC8551_ADC_TRIM,
};

static int sc8551_read_adc(struct sc8551 *cp, unsigned int reg, int lsb_nano, int *val)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(cp->regmap, reg, buf, sizeof(buf));
	if (ret)
		return ret;
	*val = div_s64((s64)(s16)get_unaligned_be16(buf) * lsb_nano, 1000);
	return 0;
}

static int sc8551_read_all(struct sc8551 *cp, struct sc8551_reading *r)
{
	const struct {
		unsigned int reg;
		int lsb_nano;
		int *val;
	} ch[] = {
		{ SC8551_ADC_VBUS, 3750000, &r->vbus_uv },
		{ SC8551_ADC_IBUS, 1562500, &r->ibus_ua },
		{ SC8551_ADC_VBAT, 1250000, &r->vbat_uv },
		{ SC8551_ADC_VOUT, 1250000, &r->vout_uv },
		{ SC8551_ADC_IBAT, 3125000, &r->ibat_ua },
		{ SC8551_ADC_TDIE, 500000, &r->tdie_mc },
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(ch); i++) {
		ret = sc8551_read_adc(cp, ch[i].reg, ch[i].lsb_nano, ch[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

static int sc8551_adc_enable(struct sc8551 *cp, bool on)
{
	return regmap_update_bits(cp->regmap, SC8551_ADC_CTRL, SC8551_ADC_EN,
				  on ? SC8551_ADC_EN : 0);
}

/* Clears the flags that are latched until they are read */
static int sc8551_read_faults(struct sc8551 *cp, unsigned int *flt, unsigned int *conv,
			      unsigned int *ctrl)
{
	int ret;

	ret = regmap_read(cp->regmap, SC8551_FLT_FLAG, flt);
	if (!ret)
		ret = regmap_read(cp->regmap, SC8551_CONV_STAT, conv);
	if (!ret)
		ret = regmap_read(cp->regmap, SC8551_CTRL, ctrl);
	return ret;
}

static int sc8551_disable(struct sc8551 *cp)
{
	int ret;

	ret = regmap_update_bits(cp->regmap, SC8551_CHG_CTRL, SC8551_CHG_EN, 0);
	/* the watchdog would only raise its flag while the pump is off */
	if (!ret)
		ret = regmap_update_bits(cp->regmap, SC8551_CTRL, SC8551_WD_DIS, SC8551_WD_DIS);
	if (!ret)
		ret = sc8551_adc_enable(cp, false);
	if (ret)
		dev_err(cp->dev, "cannot switch the pump off: %d\n", ret);
	cp->active = false;
	return ret;
}

/*
 * Protection thresholds, with the pump off. They are written and read back
 * before every start, since nothing else limits the battery current should
 * the software loop stop.
 */
static int sc8551_setup(struct sc8551 *cp, u32 max_uv, u32 max_ua)
{
	const struct {
		u8 reg;
		u8 mask;
		u8 val;
	} cfg[] = {
		{ SC8551_CHG_CTRL, 0xff,
		  FIELD_PREP(SC8551_MODE, cp->primary ? SC8551_MODE_PRIMARY :
							SC8551_MODE_SECONDARY) |
		  SC8551_TSBUS_DIS | SC8551_TSBAT_DIS },
		/* only the primary pump senses the battery voltage */
		{ SC8551_BAT_OVP, 0xff, (cp->primary ? 0 : SC8551_PROT_DIS) |
		  SC8551_BAT_OVP_SEL(max_uv + SC8551_BAT_OVP_MARGIN_UV) },
		{ SC8551_BAT_OCP, 0xff, SC8551_BAT_OCP_SEL(max_ua + SC8551_BAT_OCP_MARGIN_UA) },
		{ SC8551_BUS_OVP, SC8551_BUS_OVP_TH, SC8551_BUS_OVP_SEL(SC8551_BUS_OVP_UV) },
		{ SC8551_BUS_OCP, SC8551_PROT_DIS | SC8551_BUS_OCP_TH,
		  SC8551_BUS_OCP_SEL(SC8551_BUS_OCP_UA) },
		{ SC8551_AC_OVP, SC8551_VDROP_400MV | SC8551_VDROP_DG_5MS | SC8551_AC_OVP_TH,
		  SC8551_VDROP_400MV | SC8551_VDROP_DG_5MS | SC8551_AC_OVP_SEL(SC8551_AC_OVP_V) },
		{ SC8551_INT_MASK, SC8551_INT_ALL, SC8551_INT_ALL },
		{ SC8551_REG_CTRL, 0xff,
		  FIELD_PREP(SC8551_SS_TIMEOUT, SC8551_SS_TIMEOUT_1500MS) |
		  SC8551_IBAT_SNS_5MOHM },
		{ SC8551_IBUS_DG, SC8551_IBUS_LOW_DG_5MS, SC8551_IBUS_LOW_DG_5MS },
		{ SC8551_ADC_TRIM, SC8551_ADC_TRIM_EN, SC8551_ADC_TRIM_EN },
		{ SC8551_ADC_CTRL, SC8551_ADC_IBUS_DIS, 0 },
		{ SC8551_ADC_FN_DIS, (u8)~SC8551_ADC_TS_DIS, 0 },
		{ SC8551_CTRL, SC8551_FSW | SC8551_WD_DIS | SC8551_WD_TIMEOUT,
		  FIELD_PREP(SC8551_FSW, SC8551_FSW_500KHZ) | SC8551_WD_DIS |
		  FIELD_PREP(SC8551_WD_TIMEOUT, SC8551_WD_5S) },
	};
	unsigned int val;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(cfg); i++) {
		ret = regmap_update_bits(cp->regmap, cfg[i].reg, cfg[i].mask, cfg[i].val);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(cfg); i++) {
		ret = regmap_read(cp->regmap, cfg[i].reg, &val);
		if (ret)
			return ret;
		if ((val & cfg[i].mask) != cfg[i].val) {
			dev_err(cp->dev, "register %02x reads %02x, expected %02x (mask %02x)\n",
				cfg[i].reg, val, cfg[i].val, cfg[i].mask);
			return -EIO;
		}
	}
	return 0;
}

static int sc8551_enable(struct sc8551 *cp)
{
	unsigned int flt, conv, ctrl;
	int ret;

	ret = sc8551_read_faults(cp, &flt, &conv, &ctrl);
	if (ret)
		return ret;
	if (conv & (SC8551_VBUS_LOW_STAT | SC8551_VBUS_HIGH_STAT)) {
		dev_warn(cp->dev, "input voltage does not fit the battery (%02x)\n", conv);
		return -ERANGE;
	}
	ret = regmap_update_bits(cp->regmap, SC8551_CTRL, SC8551_WD_DIS, 0);
	if (ret)
		return ret;
	cp->active = true;
	ret = regmap_update_bits(cp->regmap, SC8551_CHG_CTRL, SC8551_CHG_EN, SC8551_CHG_EN);
	if (ret)
		return ret;
	msleep(300);
	ret = sc8551_read_faults(cp, &flt, &conv, &ctrl);
	if (ret)
		return ret;
	if (!(conv & SC8551_SWITCHING_STAT)) {
		dev_warn(cp->dev, "pump does not start (fault %02x, converter %02x)\n", flt, conv);
		return -EIO;
	}
	return 0;
}

static int sc8551_check(struct sc8551 *cp)
{
	unsigned int flt, conv, ctrl, chg;
	int ret;

	ret = sc8551_read_faults(cp, &flt, &conv, &ctrl);
	if (!ret)
		ret = regmap_read(cp->regmap, SC8551_CHG_CTRL, &chg);
	if (ret)
		return ret;
	if ((chg & SC8551_CHG_EN) && (conv & SC8551_SWITCHING_STAT) &&
	    !(flt & SC8551_FLT_FATAL) && !(conv & SC8551_CONV_FATAL))
		return 0;
	dev_warn(cp->dev, "pump stopped: fault %02x, converter %02x, control %02x/%02x\n",
		 flt, conv, ctrl, chg);
	return -EIO;
}

static int dc_get(struct power_supply *psy, enum power_supply_property psp, int *val)
{
	union power_supply_propval v;
	int ret = power_supply_get_property(psy, psp, &v);

	if (!ret)
		*val = v.intval;
	return ret;
}

static int dc_set(struct power_supply *psy, enum power_supply_property psp, int val)
{
	union power_supply_propval v = { .intval = val };

	return power_supply_set_property(psy, psp, &v);
}

static void dc_put_supplies(struct sc8551 *cp)
{
	struct power_supply **psy[] = { &cp->src, &cp->chg, &cp->bat };
	int i;

	for (i = 0; i < ARRAY_SIZE(psy); i++) {
		if (*psy[i])
			power_supply_put(*psy[i]);
		*psy[i] = NULL;
	}
}

static int dc_get_supplies(struct sc8551 *cp)
{
	const struct {
		struct power_supply **psy;
		const char *prop;
	} ref[] = {
		{ &cp->src, "southchip,pps-source" },
		{ &cp->chg, "southchip,main-charger" },
		{ &cp->bat, "southchip,fuel-gauge" },
	};
	struct power_supply *psy;
	int i;

	for (i = 0; i < ARRAY_SIZE(ref); i++) {
		psy = power_supply_get_by_reference(dev_fwnode(cp->dev), ref[i].prop);
		if (IS_ERR_OR_NULL(psy)) {
			dc_put_supplies(cp);
			return -ENODEV;
		}
		*ref[i].psy = psy;
	}
	return 0;
}

/* Battery current allowed at this temperature; more only DC_TEMP_HYST inside a range */
static u32 dc_temp_limit(struct sc8551 *cp, int temp)
{
	const struct sc8551_limit *t = cp->tsteps;
	int i;

	for (i = 0; i < cp->ntsteps && temp > (int)t[i].at * 10; i++)
		;
	if (i == cp->ntsteps) {
		cp->tidx = i;
		return 0;
	}
	if (cp->tidx >= 0 && i != cp->tidx &&
	    (cp->tidx == cp->ntsteps || t[i].ua > t[cp->tidx].ua)) {
		int edge = (int)t[i < cp->tidx ? i : i - 1].at * 10;

		if (abs(temp - edge) < DC_TEMP_HYST)
			return cp->tidx == cp->ntsteps ? 0 : t[cp->tidx].ua;
	}
	cp->tidx = i;
	return t[i].ua;
}

/* Battery current allowed by voltage, temperature and cooling; 0 to stop */
static u32 dc_limit(struct sc8551 *cp, int vbat, int temp)
{
	u32 off = READ_ONCE(cp->cool_state) * DC_COOL_STEP_UA;
	u32 lim, tlim;

	/* a voltage step is final: the voltage drops with the current */
	while (cp->vidx < cp->nvsteps - 1 && vbat >= (int)cp->vsteps[cp->vidx].at)
		cp->vidx++;
	tlim = dc_temp_limit(cp, temp);
	if (!tlim)
		return 0;
	lim = min(cp->vsteps[cp->vidx].ua, tlim);
	if (off)
		lim = min(lim, max(cp->vsteps[0].ua, off + DC_FLOOR_UA) - off);
	return lim;
}

static int dc_request(struct sc8551 *cp, int uv, int ua)
{
	int ret = 0;

	uv = rounddown(uv, DC_VSTEP_UV);
	ua = clamp(roundup(ua, DC_ISTEP_UA), DC_START_UA, cp->src_max_ua);
	if (ua != cp->req_ua) {
		ret = dc_set(cp->src, POWER_SUPPLY_PROP_CURRENT_NOW, ua);
		if (ret)
			return ret;
		cp->req_ua = ua;
		cp->req_time = jiffies;
	}
	if (uv != cp->req_uv ||
	    time_after(jiffies, cp->req_time + msecs_to_jiffies(DC_KEEPALIVE_MS))) {
		ret = dc_set(cp->src, POWER_SUPPLY_PROP_VOLTAGE_NOW, uv);
		if (ret)
			return ret;
		cp->req_uv = uv;
		cp->req_time = jiffies;
	}
	return 0;
}

/* Give the end of the charge back to the main charger */
static int dc_restore_term(struct sc8551 *cp)
{
	int ret;

	if (cp->term_ua <= 0)
		return 0;
	ret = dc_set(cp->chg, POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT, cp->term_ua);
	if (!ret)
		cp->term_ua = 0;
	return ret;
}

static void dc_stop(struct sc8551 *cp, const char *why, bool failed)
{
	int val;

	lockdep_assert_held(&cp->lock);

	sc8551_disable(cp);
	if (cp->second)
		sc8551_disable(cp->second);

	if (!dc_get(cp->src, POWER_SUPPLY_PROP_ONLINE, &val) && val == DC_SRC_PPS &&
	    dc_set(cp->src, POWER_SUPPLY_PROP_ONLINE, DC_SRC_FIXED))
		dev_warn(cp->dev, "source does not return to a fixed voltage\n");
	if (dc_get(cp->chg, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX, &val) ||
	    dc_set(cp->chg, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT, val))
		dev_err(cp->dev, "cannot restore the current of the main charger\n");
	/* kept after an error: the next pass of the work tries again */
	if (dc_restore_term(cp))
		dev_err(cp->dev, "cannot restore the termination of the main charger\n");

	if (failed) {
		/*
		 * Unplugging looks like a fault of the pump or the source, and
		 * a source with several ports negotiates anew when something
		 * is plugged into another one. Add up only what follows soon
		 * after the start.
		 */
		if (cp->running &&
		    ktime_ms_delta(ktime_get_boottime(), cp->started) >= DC_STABLE_MS) {
			cp->failures = 0;
			cp->replugs = 0;
		}
		cp->failures++;
		cp->dropped |= cp->running;
		/*
		 * Once may have been the plug. If it happens again, the source
		 * or the cable does not carry the current: ask for less.
		 */
		if (cp->running && cp->failures > 1) {
			cp->src_cap_ua = max(cp->in_ua * 2 / 3, DC_START_UA);
			dev_info(cp->dev, "input limited to %d mA for this source\n",
				 cp->src_cap_ua / 1000);
		}
	}
	if (cp->running)
		dev_info(cp->dev, "direct charging ended: %s\n", why);
	else
		dev_info(cp->dev, "direct charging not started: %s\n", why);
	cp->running = false;
	__pm_relax(cp->ws);
	power_supply_changed(cp->psy);
}

/*
 * The online property of the source, 0 without one. A source that comes back
 * soon has only gone through a hard reset; after a longer absence it counts as
 * a new one, which starts afresh. A source that switches off for a while under
 * the load of direct charging looks the same as one that is plugged in again.
 * Give the user the benefit of the doubt, but not without end.
 */
static int dc_src_online(struct sc8551 *cp)
{
	int online;
	s64 gone;

	if (dc_get(cp->src, POWER_SUPPLY_PROP_ONLINE, &online) || online <= 0) {
		if (!cp->src_gone)
			cp->src_gone_since = ktime_get_boottime();
		cp->src_gone = true;
		return 0;
	}
	gone = cp->src_gone ? ktime_ms_delta(ktime_get_boottime(), cp->src_gone_since) : 0;
	if (gone >= DC_DROP_GONE_MS ||
	    (gone >= DC_SRC_GONE_MS && (!cp->dropped || cp->replugs < DC_MAX_REPLUGS))) {
		if (gone >= DC_DROP_GONE_MS)
			cp->replugs = 0;
		else if (cp->dropped)
			cp->replugs++;
		cp->failures = 0;
		cp->lost = 0;
		cp->dropped = false;
		cp->src_cap_ua = 0;
		cp->done = false;
	}
	cp->src_gone = false;
	return online;
}

static bool dc_wanted(struct sc8551 *cp)
{
	int online, type, status, cap, vbat, temp;

	online = dc_src_online(cp);
	if (!online)
		return false;
	if (!READ_ONCE(direct_charge) || cp->done || cp->failures >= DC_MAX_FAILURES)
		return false;
	if (online != DC_SRC_FIXED ||
	    dc_get(cp->src, POWER_SUPPLY_PROP_USB_TYPE, &type) ||
	    (type != POWER_SUPPLY_USB_TYPE_PD_PPS &&
	     type != POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS))
		return false;
	if (dc_get(cp->chg, POWER_SUPPLY_PROP_STATUS, &status) ||
	    status != POWER_SUPPLY_STATUS_CHARGING)
		return false;
	if (dc_get(cp->bat, POWER_SUPPLY_PROP_CAPACITY, &cap) || cap >= DC_ENTRY_CAPACITY ||
	    dc_get(cp->bat, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbat) || vbat < DC_VBAT_MIN_UV ||
	    dc_get(cp->bat, POWER_SUPPLY_PROP_TEMP, &temp))
		return false;
	/* the temperature range is kept: a stop by temperature needs the hysteresis */
	cp->vidx = 0;
	return dc_limit(cp, vbat, temp) >= DC_ENTRY_UA;
}

/* Right after plugging in, the source port is still busy with the first contract */
static int dc_activate_pps(struct sc8551 *cp)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(DC_READY_MS);
	int ret;

	for (;;) {
		ret = dc_set(cp->src, POWER_SUPPLY_PROP_ONLINE, DC_SRC_PPS);
		if (ret != -EAGAIN || time_after(jiffies, timeout))
			return ret;
		msleep(100);
	}
}

/* ... and it may answer a question of the source after the switch to PPS */
static int dc_request_first(struct sc8551 *cp, int uv, int ua)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(DC_READY_MS);
	int ret;

	for (;;) {
		ret = dc_request(cp, uv, ua);
		if (ret != -EAGAIN || time_after(jiffies, timeout))
			return ret;
		msleep(100);
	}
}

static int dc_start(struct sc8551 *cp)
{
	const struct sc8551_limit *last = &cp->vsteps[cp->nvsteps - 1];
	struct sc8551_reading r;
	int vbat, ret;

	__pm_stay_awake(cp->ws);
	cp->errors = 0;
	cp->taper = 0;
	cp->req_uv = 0;
	cp->req_ua = 0;
	cp->in_ua = 0;

	ret = sc8551_setup(cp, last->at, cp->vsteps[0].ua);
	if (!ret && cp->second)
		ret = sc8551_setup(cp->second, last->at, cp->vsteps[0].ua);
	if (ret) {
		dc_stop(cp, "pump setup failed", true);
		return ret;
	}
	/*
	 * The pumps raise the battery to where the main charger regulates its
	 * voltage. Its current falls below the termination current long before
	 * the battery is full, so the end is up to dc_regulate() alone.
	 */
	ret = dc_get(cp->chg, POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT, &cp->term_ua);
	if (!ret)
		ret = dc_set(cp->chg, POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT, 0);
	if (!ret)
		ret = dc_set(cp->chg, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT, DC_MAIN_UA);
	if (!ret)
		ret = dc_get(cp->bat, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbat);
	if (ret) {
		dc_stop(cp, "main charger or battery does not respond", true);
		return ret;
	}
	ret = dc_activate_pps(cp);
	if (!ret)
		ret = dc_get(cp->src, POWER_SUPPLY_PROP_VOLTAGE_MAX, &cp->src_max_uv);
	if (!ret)
		ret = dc_get(cp->src, POWER_SUPPLY_PROP_CURRENT_MAX, &cp->src_max_ua);
	if (ret) {
		dc_stop(cp, "source refuses the programmable supply", true);
		return ret;
	}
	cp->src_max_uv = min(cp->src_max_uv, DC_VMAX_UV);
	cp->src_max_ua = min(cp->src_max_ua, DC_IMAX_UA);
	if (cp->src_cap_ua)
		cp->src_max_ua = min(cp->src_max_ua, cp->src_cap_ua);
	if (cp->src_max_uv < 2 * (int)last->at + DC_START_UV ||
	    cp->src_max_ua < DC_START_UA) {
		cp->done = true;
		dc_stop(cp, "source voltage or current too low", false);
		return -ERANGE;
	}

	ret = dc_request_first(cp, 2 * vbat + DC_START_UV, DC_START_UA);
	if (!ret)
		ret = sc8551_adc_enable(cp, true);
	if (!ret && cp->second)
		ret = sc8551_adc_enable(cp->second, true);
	if (ret) {
		dev_info(cp->dev, "request of the start voltage: %d\n", ret);
		/* not connected any more: a bouncing plug or a hard reset */
		dc_stop(cp, "source refuses the start voltage",
			ret != -ENOTCONN || ++cp->lost > DC_MAX_LOST);
		return ret;
	}
	msleep(300);
	ret = sc8551_read_all(cp, &r);
	if (ret || abs(r.vbus_uv - cp->req_uv) > DC_START_UV) {
		dev_warn(cp->dev, "%d uV requested, %d uV measured\n", cp->req_uv, r.vbus_uv);
		dc_stop(cp, "input voltage does not follow", true);
		return ret ?: -EIO;
	}
	ret = sc8551_enable(cp);
	if (ret) {
		dc_stop(cp, "primary pump failed", true);
		return ret;
	}
	cp->running = true;
	cp->started = ktime_get_boottime();
	dev_info(cp->dev, "direct charging: source up to %d mV, %d mA; start at %d mV\n",
		 cp->src_max_uv / 1000, cp->src_max_ua / 1000, cp->req_uv / 1000);
	power_supply_changed(cp->psy);
	return 0;
}

/* One pass of the regulation; returns the time to the next one in ms, 0 when stopped */
static unsigned int dc_regulate(struct sc8551 *cp)
{
	const struct sc8551_limit *last = &cp->vsteps[cp->nvsteps - 1];
	int status, temp, vbat, ibat, ibus, main_ua, gauge_ua, uv, old_uv, ret;
	struct sc8551_reading a = {}, b = {};
	u32 lim;

	if (!READ_ONCE(direct_charge)) {
		dc_stop(cp, "switched off", false);
		return 0;
	}
	if (sc8551_check(cp) || (cp->second && cp->second->active && sc8551_check(cp->second))) {
		dc_stop(cp, "pump fault", true);
		return 0;
	}
	/* unplugged, reset or negotiated anew */
	if (dc_src_online(cp) != DC_SRC_PPS) {
		dc_stop(cp, "source gone", true);
		return 0;
	}

	ret = sc8551_read_all(cp, &a);
	if (!ret && cp->second && cp->second->active)
		ret = sc8551_read_all(cp->second, &b);
	if (!ret)
		ret = dc_get(cp->chg, POWER_SUPPLY_PROP_STATUS, &status);
	if (!ret)
		ret = dc_get(cp->bat, POWER_SUPPLY_PROP_TEMP, &temp);
	if (!ret)
		ret = dc_get(cp->bat, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbat);
	if (!ret)
		ret = dc_get(cp->bat, POWER_SUPPLY_PROP_CURRENT_NOW, &gauge_ua);
	if (ret) {
		dc_stop(cp, "measurement failed", true);
		return 0;
	}
	/* the main charger is connected to the same input */
	if (dc_get(cp->chg, POWER_SUPPLY_PROP_CURRENT_NOW, &main_ua) || main_ua <= 0)
		main_ua = DC_MAIN_UA;
	if (status != POWER_SUPPLY_STATUS_CHARGING) {
		cp->done = status == POWER_SUPPLY_STATUS_FULL;
		dc_stop(cp, "main charger stopped charging", false);
		return 0;
	}

	vbat = max(vbat, a.vbat_uv);
	ibus = a.ibus_ua + b.ibus_ua;
	cp->in_ua = ibus + main_ua;
	/* the pumps double the input current; the gauge also sees the main charger and the load */
	ibat = max(2 * ibus + DC_MAIN_UA, gauge_ua);
	lim = dc_limit(cp, vbat, temp);
	if (!lim) {
		dc_stop(cp, "battery temperature", false);
		return 0;
	}
	if (vbat > (int)last->at + SC8551_BAT_OVP_MARGIN_UV) {
		dc_stop(cp, "battery voltage too high", true);
		return 0;
	}

	/* end of the constant voltage phase */
	if (cp->vidx == cp->nvsteps - 1 && vbat >= (int)last->at - 20000 && ibat < DC_EXIT_UA) {
		if (++cp->taper >= DC_TAPER_COUNT) {
			cp->done = true;
			dc_stop(cp, "taper current reached", false);
			return 0;
		}
	} else {
		cp->taper = 0;
	}

	if (cp->second && !cp->second->active && lim >= DC_DUAL_UA && ibus >= DC_DUAL_IBUS_UA) {
		ret = sc8551_enable(cp->second);
		if (ret) {
			dc_stop(cp, "secondary pump failed", true);
			return 0;
		}
		return DC_POLL_RAMP_MS;
	}

	uv = cp->req_uv;
	old_uv = uv;
	if (vbat >= (int)last->at || ibat > (int)lim + 100000 || ibus + main_ua > cp->src_max_ua)
		uv -= ibat > (int)lim + 500000 ? 3 * DC_VSTEP_UV : DC_VSTEP_UV;
	else if (ibat < (int)lim - 150000 && ibus + main_ua < cp->src_max_ua - 150000)
		uv += DC_VSTEP_UV;
	uv = min3(uv, cp->src_max_uv, 2 * vbat + DC_MAX_OVER_UV);

	/* the current limit of the source follows as a second bound */
	ret = dc_request(cp, uv, (int)lim / 2 + DC_MAIN_UA + 250000);
	if (ret) {
		if (++cp->errors >= DC_ERROR_COUNT) {
			dc_stop(cp, "source does not answer", true);
			return 0;
		}
	} else {
		cp->errors = 0;
	}

	dev_dbg(cp->dev,
		"VBAT %d mV, IBAT %d mA (limit %u), VBUS %d/%d mV, IBUS %d+%d mA, %d dC, die %d/%d C\n",
		vbat / 1000, ibat / 1000, lim / 1000, a.vbus_uv / 1000, cp->req_uv / 1000,
		a.ibus_ua / 1000, b.ibus_ua / 1000, temp, a.tdie_mc / 1000, b.tdie_mc / 1000);

	/* slow again once the source is at its limit */
	return uv != old_uv && abs(ibat - (int)lim) > 300000 ? DC_POLL_RAMP_MS : DC_POLL_MS;
}

static void dc_work(struct work_struct *work)
{
	struct sc8551 *cp = container_of(to_delayed_work(work), struct sc8551, work);
	unsigned int next = 0;
	bool tried = false;

	mutex_lock(&cp->lock);
	if (!cp->running && !dc_get_supplies(cp)) {
		if (!dc_restore_term(cp) && dc_wanted(cp))
			tried = !!dc_start(cp);
		if (cp->running)
			next = DC_POLL_RAMP_MS;
		else
			dc_put_supplies(cp);
		/* there may be no event to wait for */
		if (tried && !cp->running)
			next = DC_RETRY_MS;
	} else if (cp->running) {
		next = dc_regulate(cp);
		if (!cp->running) {
			dc_put_supplies(cp);
			/* look for the source again: its events were ignored */
			next = DC_POLL_MS;
		}
	}
	/* the main charger still has to get its termination back */
	if (!cp->running && cp->term_ua > 0)
		next = DC_KEEPALIVE_MS;
	mutex_unlock(&cp->lock);

	if (next)
		mod_delayed_work(system_freezable_wq, &cp->work, msecs_to_jiffies(next));
}

/* Every change of a supply can make direct charging possible or end it */
static int dc_notifier(struct notifier_block *nb, unsigned long event, void *data)
{
	struct sc8551 *cp = container_of(nb, struct sc8551, nb);
	struct power_supply *psy = data;

	/* while running, the regulation looks at the supplies itself */
	if (event == PSY_EVENT_PROP_CHANGED && psy != cp->psy && !READ_ONCE(cp->running))
		mod_delayed_work(system_freezable_wq, &cp->work, msecs_to_jiffies(1000));
	return NOTIFY_OK;
}

static void dc_unreg_notifier(void *data)
{
	power_supply_unreg_notifier(data);
}

static void dc_shutdown(void *data)
{
	struct sc8551 *cp = data;

	disable_delayed_work_sync(&cp->work);
	mutex_lock(&cp->lock);
	if (cp->running) {
		dc_stop(cp, "driver removed", false);
		dc_put_supplies(cp);
	}
	mutex_unlock(&cp->lock);
}

static int dc_cool_get_max(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct sc8551 *cp = cdev->devdata;

	*state = (max(cp->vsteps[0].ua, DC_FLOOR_UA) - DC_FLOOR_UA) / DC_COOL_STEP_UA;
	return 0;
}

static int dc_cool_get_cur(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct sc8551 *cp = cdev->devdata;

	*state = READ_ONCE(cp->cool_state);
	return 0;
}

static int dc_cool_set_cur(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct sc8551 *cp = cdev->devdata;
	unsigned long max;

	dc_cool_get_max(cdev, &max);
	if (state > max)
		return -EINVAL;
	/* taken into account by the next pass of the regulation */
	WRITE_ONCE(cp->cool_state, state);
	return 0;
}

static const struct thermal_cooling_device_ops dc_cool_ops = {
	.get_max_state = dc_cool_get_max,
	.get_cur_state = dc_cool_get_cur,
	.set_cur_state = dc_cool_set_cur,
};

static int dc_read_limits(struct sc8551 *cp, const char *prop, struct sc8551_limit *lim, int *num)
{
	int i, n = device_property_count_u32(cp->dev, prop);
	int ret;

	if (n < 2 || n % 2 || n / 2 > DC_MAX_STEPS)
		return dev_err_probe(cp->dev, -EINVAL, "%s: invalid length\n", prop);
	ret = device_property_read_u32_array(cp->dev, prop, (u32 *)lim, n);
	if (ret)
		return ret;
	*num = n / 2;
	for (i = 1; i < *num; i++)
		if (lim[i].at <= lim[i - 1].at)
			return dev_err_probe(cp->dev, -EINVAL, "%s: not ascending\n", prop);
	return 0;
}

static struct sc8551 *dc_find_second(struct sc8551 *cp)
{
	struct fwnode_handle *fwnode;
	struct i2c_client *client;
	struct sc8551 *second;

	fwnode = fwnode_find_reference(dev_fwnode(cp->dev), "southchip,secondary", 0);
	if (IS_ERR(fwnode))
		return PTR_ERR(fwnode) == -ENOENT ? NULL : ERR_CAST(fwnode);
	client = i2c_find_device_by_fwnode(fwnode);
	fwnode_handle_put(fwnode);
	if (!client)
		return ERR_PTR(-EPROBE_DEFER);
	second = i2c_get_clientdata(client);
	/* unbinds the primary before the secondary goes away */
	if (!second ||
	    !device_link_add(cp->dev, &client->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		second = ERR_PTR(-EPROBE_DEFER);
	put_device(&client->dev);
	return second;
}

static void dc_unreg_ws(void *data)
{
	wakeup_source_unregister(data);
}

static int dc_init(struct sc8551 *cp)
{
	struct thermal_cooling_device *cdev;
	struct device *dev = cp->dev;
	int ret;

	cp->second = dc_find_second(cp);
	if (IS_ERR(cp->second))
		return dev_err_probe(dev, PTR_ERR(cp->second), "secondary pump\n");
	ret = dc_read_limits(cp, "southchip,voltage-current-limits", cp->vsteps, &cp->nvsteps);
	if (!ret)
		ret = dc_read_limits(cp, "southchip,temperature-current-limits", cp->tsteps,
				     &cp->ntsteps);
	if (ret)
		return ret;
	/* the protection thresholds have to stay within their registers */
	if (cp->vsteps[cp->nvsteps - 1].at > 4500000 || cp->vsteps[cp->nvsteps - 1].at < 4000000 ||
	    cp->vsteps[0].ua > 8000000 || cp->vsteps[0].ua < DC_ENTRY_UA)
		return dev_err_probe(dev, -EINVAL, "charge limits out of range\n");

	/* also set before each start; here it shows early if a pump does not take the values */
	ret = sc8551_setup(cp, cp->vsteps[cp->nvsteps - 1].at, cp->vsteps[0].ua);
	if (!ret && cp->second)
		ret = sc8551_setup(cp->second, cp->vsteps[cp->nvsteps - 1].at, cp->vsteps[0].ua);
	if (ret)
		return dev_err_probe(dev, ret, "cannot set the protection\n");

	cp->ws = wakeup_source_register(dev, "sc8551-direct-charge");
	if (!cp->ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, dc_unreg_ws, cp->ws);
	if (ret)
		return ret;
	cp->tidx = -1;
	INIT_DELAYED_WORK(&cp->work, dc_work);
	ret = devm_add_action_or_reset(dev, dc_shutdown, cp);
	if (ret)
		return ret;
	if (device_property_present(dev, "#cooling-cells")) {
		cdev = devm_thermal_of_cooling_device_register(dev, 0, "sc8551", cp, &dc_cool_ops);
		if (IS_ERR(cdev))
			return dev_err_probe(dev, PTR_ERR(cdev), "cooling device\n");
	}
	cp->nb.notifier_call = dc_notifier;
	ret = power_supply_reg_notifier(&cp->nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, dc_unreg_notifier, &cp->nb);
	if (ret)
		return ret;
	mod_delayed_work(system_freezable_wq, &cp->work, 0);
	return 0;
}

static irqreturn_t sc8551_irq(int irq, void *data)
{
	struct sc8551 *cp = data;

	/* the pump protects itself; the regulation reads the flags and cleans up */
	if (cp->primary && READ_ONCE(cp->running))
		mod_delayed_work(system_freezable_wq, &cp->work, 0);
	return IRQ_HANDLED;
}

static const enum power_supply_property sc8551_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
};

static int sc8551_get_property(struct power_supply *psy, enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct sc8551 *cp = power_supply_get_drvdata(psy);
	bool active = READ_ONCE(cp->active);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = active;
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Southchip";
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "SC8551A";
		return 0;
	default:
		break;
	}

	/* the ADC only runs with the pump */
	if (!active)
		return -ENODATA;
	switch (psp) {
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return sc8551_read_adc(cp, SC8551_ADC_VBUS, 3750000, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return sc8551_read_adc(cp, SC8551_ADC_IBUS, 1562500, &val->intval);
	case POWER_SUPPLY_PROP_TEMP:
		ret = sc8551_read_adc(cp, SC8551_ADC_TDIE, 500000, &val->intval);
		val->intval /= 100;
		return ret;
	default:
		return -EINVAL;
	}
}

/* Measures even with the pump off, to compare the pump with the gauge */
static int sc8551_adc_show(struct seq_file *sf, void *data)
{
	struct sc8551 *cp = dev_get_drvdata(sf->private);
	bool active = READ_ONCE(cp->active);
	struct sc8551_reading r;
	int ret;

	if (!active) {
		ret = sc8551_adc_enable(cp, true);
		if (ret)
			return ret;
		msleep(200);
	}
	ret = sc8551_read_all(cp, &r);
	if (!active && !READ_ONCE(cp->active))
		sc8551_adc_enable(cp, false);
	if (ret)
		return ret;
	seq_printf(sf, "vbus_uv %d\nibus_ua %d\nvbat_uv %d\nvout_uv %d\nibat_ua %d\ntdie_mc %d\n",
		   r.vbus_uv, r.ibus_ua, r.vbat_uv, r.vout_uv, r.ibat_ua, r.tdie_mc);
	return 0;
}

static void sc8551_debugfs_remove(void *dir)
{
	debugfs_remove_recursive(dir);
}

static int sc8551_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config cfg = {};
	struct power_supply_desc *desc;
	struct sc8551 *cp;
	unsigned int id;
	int ret;

	cp = devm_kzalloc(dev, sizeof(*cp), GFP_KERNEL);
	desc = devm_kzalloc(dev, sizeof(*desc), GFP_KERNEL);
	if (!cp || !desc)
		return -ENOMEM;
	cp->dev = dev;
	cp->primary = device_property_present(dev, "southchip,pps-source");
	ret = devm_mutex_init(dev, &cp->lock);
	if (ret)
		return ret;
	cp->regmap = devm_regmap_init_i2c(client, &sc8551_regmap_config);
	if (IS_ERR(cp->regmap))
		return dev_err_probe(dev, PTR_ERR(cp->regmap), "regmap\n");
	ret = regmap_read(cp->regmap, SC8551_DEVICE_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read the device ID\n");
	if (id != SC8551A_ID)
		return dev_err_probe(dev, -ENODEV, "unknown device ID %02x\n", id);
	/* whatever ran before: the pump is off until direct charging starts it */
	ret = sc8551_disable(cp);
	if (ret)
		return ret;

	desc->name = devm_kasprintf(dev, GFP_KERNEL, "sc8551-%s",
				    cp->primary ? "primary" : "secondary");
	if (!desc->name)
		return -ENOMEM;
	desc->type = POWER_SUPPLY_TYPE_MAINS;
	desc->properties = sc8551_props;
	desc->num_properties = ARRAY_SIZE(sc8551_props);
	desc->get_property = sc8551_get_property;
	desc->no_thermal = true;	/* the ADC only runs while the pump does */
	cfg.drv_data = cp;
	cfg.fwnode = dev_fwnode(dev);
	cp->psy = devm_power_supply_register(dev, desc, &cfg);
	if (IS_ERR(cp->psy))
		return dev_err_probe(dev, PTR_ERR(cp->psy), "cannot register the power supply\n");

	if (cp->primary) {
		ret = dc_init(cp);
		if (ret)
			return ret;
	}
	if (client->irq > 0) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL, sc8551_irq, IRQF_ONESHOT,
						dev_name(dev), cp);
		if (ret)
			return dev_err_probe(dev, ret, "cannot request the interrupt\n");
	}
	i2c_set_clientdata(client, cp);

	cp->debugfs = debugfs_create_dir(desc->name, NULL);
	debugfs_create_devm_seqfile(dev, "adc", cp->debugfs, sc8551_adc_show);
	return devm_add_action_or_reset(dev, sc8551_debugfs_remove, cp->debugfs);
}

static int sc8551_prepare(struct device *dev)
{
	struct sc8551 *cp = dev_get_drvdata(dev);

	/* the pumps need the regulation; the wakeup source normally prevents this */
	return READ_ONCE(cp->running) ? -EBUSY : 0;
}

/* before any device is suspended for nothing */
static const struct dev_pm_ops sc8551_pm_ops = {
	.prepare = sc8551_prepare,
};

static void sc8551_shutdown(struct i2c_client *client)
{
	struct sc8551 *cp = i2c_get_clientdata(client);

	if (cp && cp->primary)
		dc_shutdown(cp);
}

static const struct of_device_id sc8551_of_match[] = {
	{ .compatible = "southchip,sc8551a" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc8551_of_match);

static struct i2c_driver sc8551_driver = {
	.driver = {
		.name = "sc8551",
		.of_match_table = sc8551_of_match,
		.pm = pm_sleep_ptr(&sc8551_pm_ops),
	},
	.probe = sc8551_probe,
	.shutdown = sc8551_shutdown,
};
module_i2c_driver(sc8551_driver);

MODULE_DESCRIPTION("Southchip SC8551A charge pump and PPS direct charging");
MODULE_LICENSE("GPL");
