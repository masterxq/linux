// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus Dash charging
 *
 * A Dash adapter is connected to the battery directly, past the converter of
 * the charger, and regulates the current by itself. A microcontroller (MCU) in
 * the phone talks to the adapter over the USB data lines and switches the
 * connection. It reads the fuel gauge as a second master on the I2C bus, and
 * asks this driver for permission: at the start and with every reading of the
 * battery.
 *
 * Without the converter none of the limits of the charger apply. What protects
 * the battery is the adapter, the MCU and this driver, which therefore ends
 * charging whenever something is not as expected. It does so by taking the data
 * lines away from the MCU. That works from atomic context, and a timer does it
 * if the worker of this driver stalls.
 *
 * MCU protocol: one line for a clock driven by the phone, one for data. The MCU
 * announces a message with a rising edge of data. The phone clocks in 7 bits,
 * MSB first, and answers with 3 bits. The MCU also has an I2C interface to its
 * boot loader, which this driver does not use.
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/panic_notifier.h>
#include <linux/pm.h>
#include <linux/pm_qos.h>
#include <linux/pm_wakeup.h>
#include <linux/power/bq27xxx_battery.h>
#include <linux/power/qcom_smbx.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/timer.h>
#include <linux/usb/tcpm.h>
#include <linux/workqueue.h>

/* Messages of the MCU */
#define DASH_MSG_ADAPTER		0x52	/* adapter found, may it start? */
#define DASH_MSG_GONE			0x54	/* adapter gone or stopped */
#define DASH_MSG_BATTERY		0x58	/* battery to be checked, go on? */
#define DASH_MSG_FAULT			0x59	/* bad contact or too much current */
#define DASH_MSG_CHARGED		0x5a
#define DASH_MSG_ADAPTER_UPDATE		0x5b	/* wants to update the adapter */
#define DASH_MSG_BATTERY_HOT		0x5c
#define DASH_MSG_CONNECTOR_HOT		0x5d
#define DASH_MSG_ADAPTER_ID		0x5e	/* next message is the adapter ID */
#define DASH_MSG_GROUP			GENMASK(6, 4)	/* 0: line noise */

#define DASH_MSG_BITS			7
#define DASH_CLK_LOW_US			1000
#define DASH_CLK_HIGH_US		19000

/*
 * Answers, first bit on the line is the most significant one: two bits of code,
 * one for the gauge. For DASH_MSG_BATTERY the code sets the charge power:
 *
 *   00  the MCU resets itself, never to be sent
 *   01  go on, current limit 20
 *   10  go on, current limit 40
 *   11  stop
 *
 * The limits are in units of 0.1 A for the adapter. With 40 up to 2.8 A arrived
 * in the battery, with 20 1.6 A, both next to the consumption of the phone. A
 * USB-A adapter did not go back from 20 to 40. The MCU applies the lowest
 * of this one and its own: 36 when started below 16 degC, 30 from 41 degC, 20
 * from 42 degC or when started from 76 % on. So 40 is the most to ask for. The
 * adapter gets the limit from the MCU and may stay below it. The phone cannot
 * set the voltage: the adapter follows the battery voltage it is told by the
 * MCU. The permission for all other messages is 10.
 */
#define DASH_ANSWER_BITS		3
#define DASH_ANSWER_ALLOW		(BIT(2) | DASH_ANSWER_BQ27411)
#define DASH_ANSWER_REDUCED		(BIT(1) | DASH_ANSWER_BQ27411)
#define DASH_ANSWER_REJECT		(BIT(2) | BIT(1) | DASH_ANSWER_BQ27411)
#define DASH_ANSWER_BQ27411		BIT(0)	/* gauge, 0 for a bq27541 */

/* Limits. Temperatures in 0.1 degC, as in the power supply class */
#define DASH_TEMP_MIN			125
#define DASH_TEMP_MAX			430
#define DASH_TEMP_START_MIN		165
#define DASH_TEMP_RESTART_MAX		400	/* after it got too hot */
#define DASH_CAPACITY_START_MAX		90
#define DASH_CAPACITY_END		95
#define DASH_VBAT_START_MIN_UV		3450000
#define DASH_VBAT_MAX_UV		4400000
#define DASH_IBAT_MAX_UA		4500000

/*
 * From here on with DASH_ANSWER_REDUCED: less voltage drops in the battery, so it
 * takes longer to reach the final voltage. The rest is for the charger, which
 * can hold a voltage. At a source that gives it enough current, the charger is
 * faster than the reduced Dash charging and takes over right here.
 */
#define DASH_CAPACITY_REDUCED		80
#define DASH_VBAT_REDUCED_UV		4350000
#define DASH_CHARGER_FAST_UA		2000000	/* input current */

/* A hard reset of a USB PD source leaves the phone to its battery */
#define DASH_PD_RESET_CAPACITY		10

#define DASH_MAX_FAILURES		3	/* per plug-in */
#define DASH_MAX_SILENT			2	/* of them without any message */
#define DASH_MAX_NOISE			5	/* in a row */
#define DASH_MAX_IDLE_REPORTS		5	/* in a row without charge current */

#define DASH_ACTIVE_POLL_MS		1000
#define DASH_IDLE_POLL_MS		30000
#define DASH_NO_POLL			UINT_MAX	/* wait for an event */

static bool enable = true;

static bool detect_only;
module_param(detect_only, bool, 0644);
MODULE_PARM_DESC(detect_only, "Reject every adapter, to test the detection (default: off)");

static unsigned int time_limit = 5400;
module_param(time_limit, uint, 0644);
MODULE_PARM_DESC(time_limit, "End Dash charging after this time in seconds (default: 5400)");

static bool reduced_current;
module_param(reduced_current, bool, 0644);
MODULE_PARM_DESC(reduced_current, "Charge with less power, can be changed while charging (default: off)");

enum dash_state {
	DASH_IDLE,	/* data lines at the USB PHY */
	DASH_DETECT,	/* data lines at the MCU, no permission given */
	DASH_CHARGE,	/* permission given */
	DASH_SETTLE,	/* ended, the adapter returns to 5 V */
};

enum dash_end {
	DASH_END_RETRY,		/* conditions not met, try again later */
	DASH_END_COOLDOWN,	/* too hot, try again once cooled down */
	DASH_END_FAILED,	/* try again, but not too often */
	DASH_END_DONE,		/* not again before the next plug-in */
};

/* All in ms */
struct dash_timing {
	unsigned int detect;	/* until the MCU has found an adapter */
	unsigned int watchdog;	/* between two messages while charging */
	unsigned int settle;	/* until the adapter is back at 5 V */
	unsigned int retry;
	unsigned int cooldown;
	unsigned int unplug;	/* longer than VBUS is away in a hard reset */
	unsigned int pd_off;	/* hard reset and detection of the charger */
};

static const struct dash_timing dash_default_timing = {
	.detect = 10000,
	.watchdog = 15000,
	.settle = 4000,
	.retry = 5000,
	.cooldown = 60000,
	.unplug = 3000,
	.pd_off = 6000,
};

struct dash_charger_ops {
	int (*check)(struct power_supply *psy);
	int (*start)(struct power_supply *psy);
	void (*stop)(struct power_supply *psy);
};

static const struct dash_charger_ops dash_smbx_ops = {
	.check = qcom_smbx_direct_charge_check,
	.start = qcom_smbx_direct_charge_start,
	.stop = qcom_smbx_direct_charge_stop,
};

/* dash->events */
#define DASH_EVENT_MSG			0
#define DASH_EVENT_WATCHDOG		1

/**
 * struct dash - driver data
 * @dev: device
 * @list: entry in dash_list
 * @charger_ops: interface of the charger
 * @timing: times
 * @reset: reset of the MCU
 * @sw: switches of the data lines, 1 for the MCU and 0 for the USB PHY
 * @clk: clock to the MCU
 * @data: data from and to the MCU
 * @irq: interrupt of @data
 * @psy: own power supply
 * @gauge: power supply of the fuel gauge
 * @charger: power supply of the charger
 * @port: power supply of the USB Type-C port
 * @psy_nb: notifier for changes of @charger and @port
 * @panic_nb: panic notifier
 * @ws: keeps the system awake as long as the MCU has the data lines
 * @qos: keeps the latency low for the same time
 * @watchdog: ends charging if the worker does not restart it
 * @port_work: takes back what the port was told if the worker stalls
 * @events: DASH_EVENT_*
 * @work: the worker, everything below belongs to it
 * @state: state
 * @deadline: end of DASH_DETECT, or in DASH_IDLE the time of the next try
 * @charge_end: time_limit of this charge
 * @settle_end: end of DASH_SETTLE
 * @unplug_end: when the source counts as unplugged, if @vbus_gone
 * @vbus_gone: no VBUS
 * @irq_requested: listening for a message
 * @reported: the MCU has asked for a check of the battery since the start
 * @charged: the adapter has charged the battery since the last plug-in
 * @got_msg: the MCU sent something since it has the data lines
 * @expect_id: the next message is the adapter ID
 * @cooldown: it got too hot since the last plug-in
 * @done: no more tries before the next plug-in
 * @pd_off: USB PD is switched off at the port
 * @failures: since the last plug-in
 * @silent: detections without any message since the last plug-in
 * @noise: invalid messages in a row
 * @idle_reports: messages without charge current in a row
 * @reduced: the battery only gets the lower current until the next start
 * @charger_fast: the charger can do better than the lower current
 */
struct dash {
	struct device *dev;
	struct list_head list;
	const struct dash_charger_ops *charger_ops;
	struct dash_timing timing;

	struct gpio_desc *reset;
	struct gpio_descs *sw;
	struct gpio_desc *clk;
	struct gpio_desc *data;
	int irq;

	struct power_supply *psy;
	struct power_supply *gauge;
	struct power_supply *charger;
	struct power_supply *port;
	struct notifier_block psy_nb;
	struct notifier_block panic_nb;
	struct wakeup_source *ws;
	struct pm_qos_request qos;

	struct timer_list watchdog;
	struct delayed_work port_work;
	unsigned long events;

	struct delayed_work work;
	enum dash_state state;
	unsigned long deadline;
	unsigned long charge_end;
	unsigned long settle_end;
	unsigned long unplug_end;
	bool vbus_gone;
	bool irq_requested;
	bool reported;
	bool charged;
	bool got_msg;
	bool expect_id;
	bool cooldown;
	bool done;
	bool pd_off;
	unsigned int failures;
	unsigned int silent;
	unsigned int noise;
	unsigned int idle_reports;
	bool reduced;
	bool charger_fast;
};

struct dash_battery {
	int temp;
	int capacity;
	int vbat;
	int ibat;
};

static DEFINE_MUTEX(dash_list_lock);
static LIST_HEAD(dash_list);

static void dash_kick(struct dash *dash)
{
	mod_delayed_work(system_highpri_wq, &dash->work, 0);
}

static int dash_set_enable(const char *val, const struct kernel_param *kp)
{
	struct dash *dash;
	int ret;

	ret = param_set_bool(val, kp);
	if (ret)
		return ret;

	guard(mutex)(&dash_list_lock);
	list_for_each_entry(dash, &dash_list, list)
		dash_kick(dash);

	return 0;
}

static const struct kernel_param_ops dash_enable_ops = {
	.flags = KERNEL_PARAM_OPS_FL_NOARG,
	.set = dash_set_enable,
	.get = param_get_bool,
};

module_param_cb(enable, &dash_enable_ops, &enable, 0644);
MODULE_PARM_DESC(enable, "Use Dash charging (default: on)");

static int dash_get(struct power_supply *psy, enum power_supply_property psp,
		    int *val)
{
	union power_supply_propval v;
	int ret = power_supply_get_property(psy, psp, &v);

	if (!ret)
		*val = v.intval;
	return ret;
}

/* Takes the data lines away from the MCU. Callable from any context. */
static void dash_cut(struct dash *dash)
{
	unsigned int i;

	for (i = 0; i < dash->sw->ndescs; i++)
		gpiod_set_value(dash->sw->desc[i], 0);
}

/*
 * The worker did not get a message in time, or did not get around to it. The
 * MCU stays in reset until the worker takes over.
 */
static void dash_watchdog(struct timer_list *t)
{
	struct dash *dash = timer_container_of(dash, t, watchdog);

	dash_cut(dash);
	gpiod_set_value(dash->reset, 1);
	set_bit(DASH_EVENT_WATCHDOG, &dash->events);
	queue_delayed_work(system_unbound_wq, &dash->port_work,
			   msecs_to_jiffies(dash->timing.settle));
	dash_kick(dash);
}

/*
 * Normally dash_settled() does this. After the watchdog it must not depend on
 * the worker, or the port would never again notice a missing VBUS.
 */
static void dash_port_work(struct work_struct *work)
{
	struct dash *dash = container_of(work, struct dash, port_work.work);

	tcpm_psy_ignore_vbus_loss(dash->port, false);
}

static int dash_panic(struct notifier_block *nb, unsigned long event, void *p)
{
	struct dash *dash = container_of(nb, struct dash, panic_nb);

	dash_cut(dash);
	gpiod_set_value(dash->reset, 1);

	return NOTIFY_DONE;
}

static irqreturn_t dash_irq(int irq, void *data)
{
	struct dash *dash = data;

	set_bit(DASH_EVENT_MSG, &dash->events);
	dash_kick(dash);

	return IRQ_HANDLED;
}

/*
 * The data line toggles with every bit, so the interrupt is only requested
 * between two messages. The interrupt controller of the wakeup lines latches an
 * edge even without a handler and delivers it with the request. So request it
 * while the MCU cannot send yet, then drop what has come in with
 * dash_drop_events().
 */
static int dash_listen(struct dash *dash)
{
	int ret;

	clear_bit(DASH_EVENT_MSG, &dash->events);
	ret = request_irq(dash->irq, dash_irq, IRQF_TRIGGER_RISING,
			  dev_name(dash->dev), dash);
	if (ret)
		dev_err(dash->dev, "cannot request the interrupt: %d\n", ret);
	else
		dash->irq_requested = true;

	return ret;
}

static void dash_drop_events(struct dash *dash)
{
	synchronize_irq(dash->irq);
	clear_bit(DASH_EVENT_MSG, &dash->events);
}

static void dash_unlisten(struct dash *dash)
{
	if (dash->irq_requested)
		free_irq(dash->irq, dash);
	dash->irq_requested = false;
}

static void dash_clock(struct dash *dash)
{
	gpiod_set_value_cansleep(dash->clk, 0);
	usleep_range(DASH_CLK_LOW_US, DASH_CLK_LOW_US + 50);
	gpiod_set_value_cansleep(dash->clk, 1);
	usleep_range(DASH_CLK_HIGH_US, DASH_CLK_HIGH_US + 100);
}

static int dash_receive(struct dash *dash)
{
	int i, bit, msg = 0;

	msleep(25);
	for (i = 0; i < DASH_MSG_BITS; i++) {
		dash_clock(dash);
		bit = gpiod_get_value_cansleep(dash->data);
		if (bit < 0)
			return bit;
		msg = msg << 1 | bit;
	}

	return msg;
}

static void dash_answer(struct dash *dash, unsigned int answer)
{
	int i;

	usleep_range(2000, 2100);
	gpiod_direction_output(dash->data, 0);
	for (i = DASH_ANSWER_BITS - 1; i >= 0; i--) {
		gpiod_set_value_cansleep(dash->data, !!(answer & BIT(i)));
		dash_clock(dash);
	}
	gpiod_direction_input(dash->data);
}

/* Ready for the next message */
static int dash_next(struct dash *dash)
{
	int ret;

	gpiod_set_value_cansleep(dash->clk, 0);
	ret = dash_listen(dash);
	usleep_range(10000, 11000);
	if (!ret)
		dash_drop_events(dash);
	gpiod_set_value_cansleep(dash->clk, 1);

	return ret;
}

static void dash_reset_mcu(struct dash *dash)
{
	gpiod_set_value_cansleep(dash->clk, 1);
	gpiod_set_value_cansleep(dash->reset, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(dash->reset, 0);
	usleep_range(5000, 5500);
}

static unsigned int dash_remaining(unsigned long deadline)
{
	return time_before(jiffies, deadline) ?
	       jiffies_to_msecs(deadline - jiffies) + 1 : 0;
}

static bool dash_may_reset_pd(struct dash *dash)
{
	int capacity;

	return !dash_get(dash->gauge, POWER_SUPPLY_PROP_CAPACITY, &capacity) &&
	       capacity >= DASH_PD_RESET_CAPACITY;
}

/* Without a hard reset the attached source stays without USB PD */
static void dash_restore_pd(struct dash *dash, bool may_reset)
{
	if (dash->pd_off &&
	    tcpm_psy_set_sink_pd(dash->port, true, may_reset) != -EAGAIN)
		dash->pd_off = false;
}

static void dash_go_idle(struct dash *dash)
{
	cpu_latency_qos_update_request(&dash->qos, PM_QOS_DEFAULT_VALUE);
	__pm_relax(dash->ws);
	WRITE_ONCE(dash->state, DASH_IDLE);
}

/* The adapter is off the battery and had its time to return to 5 V */
static void dash_settled(struct dash *dash)
{
	bq27xxx_battery_release_bus(dash->gauge);
	dash->charger_ops->stop(dash->charger);
	tcpm_psy_ignore_vbus_loss(dash->port, false);
	dash_go_idle(dash);
	power_supply_changed(dash->psy);
}

/*
 * Every way out of DASH_DETECT and DASH_CHARGE. The data lines come first, they
 * are what ends the current.
 */
static void dash_stop(struct dash *dash, enum dash_end end, bool answer,
		      const char *why)
{
	bool charging = dash->state == DASH_CHARGE;

	dash_cut(dash);
	timer_delete_sync(&dash->watchdog);
	dash_unlisten(dash);
	if (answer)
		dash_answer(dash, DASH_ANSWER_REJECT);
	dash_reset_mcu(dash);
	dash->events = 0;

	dash->deadline = jiffies + msecs_to_jiffies(dash->timing.retry);
	switch (end) {
	case DASH_END_RETRY:
		break;
	case DASH_END_COOLDOWN:
		dash->cooldown = true;
		dash->deadline = jiffies + msecs_to_jiffies(dash->timing.cooldown);
		break;
	case DASH_END_FAILED:
		dash->failures++;
		if (dash->failures >= DASH_MAX_FAILURES)
			dash->done = true;
		break;
	case DASH_END_DONE:
		dash->done = true;
		break;
	}

	dev_info(dash->dev, "%s: %s\n", charging ? "stopped" : "not started", why);

	if (charging) {
		WRITE_ONCE(dash->state, DASH_SETTLE);
		dash->settle_end = jiffies + msecs_to_jiffies(dash->timing.settle);
	} else {
		dash_go_idle(dash);
	}
}

/* Reads the battery and checks it. Returns the reason why not, or NULL. */
static const char *dash_check_battery(struct dash *dash, bool start,
				      enum dash_end *end,
				      struct dash_battery *bat)
{
	int temp_min, temp_max;

	*end = DASH_END_FAILED;
	if (dash_get(dash->gauge, POWER_SUPPLY_PROP_TEMP, &bat->temp) ||
	    dash_get(dash->gauge, POWER_SUPPLY_PROP_CAPACITY, &bat->capacity) ||
	    dash_get(dash->gauge, POWER_SUPPLY_PROP_VOLTAGE_NOW, &bat->vbat) ||
	    dash_get(dash->gauge, POWER_SUPPLY_PROP_CURRENT_NOW, &bat->ibat))
		return "gauge not readable";

	dev_dbg(dash->dev, "battery %d %%, %d uV, %d uA, %d/10 degC\n",
		bat->capacity, bat->vbat, bat->ibat, bat->temp);

	*end = DASH_END_DONE;
	if (bat->vbat > DASH_VBAT_MAX_UV)
		return "battery voltage too high";
	if (bat->ibat > DASH_IBAT_MAX_UA)
		return "battery current too high";

	if (start) {
		*end = DASH_END_RETRY;
		temp_min = DASH_TEMP_START_MIN;
		temp_max = dash->cooldown ? DASH_TEMP_RESTART_MAX : DASH_TEMP_MAX;
		if (bat->vbat < DASH_VBAT_START_MIN_UV)
			return "battery voltage too low";
	} else {
		*end = DASH_END_COOLDOWN;
		temp_min = DASH_TEMP_MIN;
		temp_max = DASH_TEMP_MAX;
	}
	if (bat->temp > temp_max)
		return "battery too hot";
	if (bat->temp < temp_min)
		return "battery too cold";

	*end = DASH_END_DONE;
	if (bat->capacity >= (start ? DASH_CAPACITY_START_MAX :
				      DASH_CAPACITY_END))
		return "battery charged";

	return NULL;
}

/* The same for the charger and the port */
static const char *dash_check_charger(struct dash *dash, enum dash_end *end)
{
	int ret, online;

	ret = dash->charger_ops->check(dash->charger);
	if (ret) {
		dev_dbg(dash->dev, "charger: %d\n", ret);
		*end = DASH_END_RETRY;
		return "charger does not permit it";
	}

	*end = DASH_END_FAILED;
	if (dash_get(dash->port, POWER_SUPPLY_PROP_ONLINE, &online) || !online)
		return "no source at the port";

	return NULL;
}

/* Only valid while the charger works itself */
static bool dash_charger_fast(struct dash *dash)
{
	int ua;

	return !dash_get(dash->charger, POWER_SUPPLY_PROP_CURRENT_MAX, &ua) &&
	       ua >= DASH_CHARGER_FAST_UA;
}

static bool dash_wants_reduced(const struct dash_battery *bat)
{
	return bat->capacity >= DASH_CAPACITY_REDUCED ||
	       bat->vbat >= DASH_VBAT_REDUCED_UV;
}

/* Hands the battery over and permits the start */
static void dash_begin(struct dash *dash)
{
	struct dash_battery bat;
	enum dash_end end;
	const char *why;
	int ret;

	if (READ_ONCE(detect_only)) {
		dash_stop(dash, DASH_END_DONE, true, "adapter found, detect_only");
		return;
	}

	why = dash_check_charger(dash, &end);
	if (!why)
		why = dash_check_battery(dash, true, &end, &bat);
	if (why) {
		dash_stop(dash, end, true, why);
		return;
	}

	/* From here on dash_settled() has something to take back */
	WRITE_ONCE(dash->state, DASH_CHARGE);
	power_supply_changed(dash->psy);
	dash->reported = false;
	dash->idle_reports = 0;
	dash->reduced = false;
	dash->charger_fast = dash_charger_fast(dash);
	dash->charge_end = jiffies + secs_to_jiffies(READ_ONCE(time_limit));
	cancel_delayed_work_sync(&dash->port_work);

	ret = tcpm_psy_ignore_vbus_loss(dash->port, true);
	if (!ret)
		ret = bq27xxx_battery_hold_bus(dash->gauge);
	if (!ret)
		ret = dash->charger_ops->start(dash->charger);
	if (ret) {
		dev_err(dash->dev, "cannot hand the battery over: %d\n", ret);
		dash_stop(dash, DASH_END_FAILED, true, "preparation failed");
		return;
	}

	mod_timer(&dash->watchdog,
		  jiffies + msecs_to_jiffies(dash->timing.watchdog));
	dash_answer(dash, DASH_ANSWER_ALLOW);
	dev_info(dash->dev, "started\n");
}

/* The MCU has read the battery and stays off the bus until the answer */
static void dash_check(struct dash *dash)
{
	struct dash_battery bat;
	enum dash_end end;
	const char *why;
	bool reduced;

	dash->reported = true;
	if (bq27xxx_battery_refresh(dash->gauge)) {
		dash_stop(dash, DASH_END_FAILED, true, "gauge not readable");
		return;
	}

	why = dash_check_battery(dash, false, &end, &bat);
	if (!why)
		why = dash_check_charger(dash, &end);
	if (why) {
		dash_stop(dash, end, true, why);
		return;
	}

	/* The current is an average and lags behind the start */
	if (bat.ibat > 0) {
		dash->idle_reports = 0;
	} else if (++dash->idle_reports >= DASH_MAX_IDLE_REPORTS) {
		dash_stop(dash, DASH_END_FAILED, true, "no charge current");
		return;
	}

	/* Fails if the watchdog has already expired */
	if (!mod_timer_pending(&dash->watchdog, jiffies +
			       msecs_to_jiffies(dash->timing.watchdog))) {
		dash_stop(dash, DASH_END_FAILED, false, "answer too late");
		return;
	}

	reduced = READ_ONCE(reduced_current);
	/* Not back again: the voltage drops with the current */
	if (!dash->reduced && dash_wants_reduced(&bat)) {
		if (dash->charger_fast && !reduced) {
			dash_stop(dash, DASH_END_DONE, true,
				  "the charger is faster from now on");
			return;
		}
		dev_dbg(dash->dev, "less current from now on\n");
		dash->reduced = true;
	}
	reduced |= dash->reduced;

	dash_answer(dash, reduced ? DASH_ANSWER_REDUCED : DASH_ANSWER_ALLOW);
	if (bat.ibat > 0)
		dash->charged = true;
}

/*
 * Some adapters are announced first and identify themselves after the start. Up
 * to the first check of the battery this belongs to the start. It does not
 * extend the watchdog.
 */
static bool dash_identify(struct dash *dash)
{
	if (dash->state == DASH_CHARGE) {
		if (dash->reported) {
			dash_stop(dash, DASH_END_FAILED, true, "adapter restarted");
			return false;
		}
		if (!timer_pending(&dash->watchdog)) {
			dash_stop(dash, DASH_END_FAILED, false, "answer too late");
			return false;
		}
	}
	dash_answer(dash, DASH_ANSWER_ALLOW);

	return true;
}

static void dash_message(struct dash *dash)
{
	bool charging = dash->state == DASH_CHARGE;
	int msg;

	dash_unlisten(dash);
	msg = dash_receive(dash);
	dev_dbg(dash->dev, "message %#04x\n", msg);
	if (msg < 0) {
		dash_stop(dash, DASH_END_FAILED, false, "data line not readable");
		return;
	}

	dash->got_msg = true;
	if (dash->expect_id) {
		dash->expect_id = false;
		/*
		 * 0 is a valid ID. Without an answer from the adapter the line
		 * stays high at some point: 0x0f, 0x1f, 0x3f, 0x7f.
		 */
		if (msg >= 0x0f && !(msg & (msg + 1))) {
			dash_stop(dash, DASH_END_FAILED, false, "invalid adapter ID");
			return;
		}
		dev_info(dash->dev, "adapter ID %#04x\n", msg);
		if (charging)
			dash_identify(dash);
		else
			dash_begin(dash);
		goto next;
	}

	if (!(msg & DASH_MSG_GROUP)) {
		if (++dash->noise >= DASH_MAX_NOISE) {
			dash_stop(dash, DASH_END_FAILED, false, "line noise");
			return;
		}
		goto next;
	}
	dash->noise = 0;

	switch (msg) {
	case DASH_MSG_ADAPTER:
		if (charging)
			dash_stop(dash, DASH_END_FAILED, true, "adapter restarted");
		else
			dash_begin(dash);
		break;
	case DASH_MSG_ADAPTER_ID:
		dash->expect_id = dash_identify(dash);
		break;
	case DASH_MSG_BATTERY:
		if (charging)
			dash_check(dash);
		else
			dash_stop(dash, DASH_END_FAILED, true, "charging without permission");
		break;
	case DASH_MSG_GONE:
		/*
		 * Some adapters start only once per plug-in. More tries would
		 * only interrupt the normal charging.
		 */
		if (charging && dash->charged && !dash->reported)
			dash_stop(dash, DASH_END_DONE, true, "adapter does not start again");
		else
			dash_stop(dash, DASH_END_FAILED, true, "adapter gone");
		break;
	case DASH_MSG_FAULT:
		dash_stop(dash, DASH_END_DONE, false, "bad contact");
		break;
	case DASH_MSG_CHARGED:
		dash_stop(dash, DASH_END_DONE, false, "battery charged");
		break;
	case DASH_MSG_ADAPTER_UPDATE:
		dash_stop(dash, DASH_END_DONE, true, "adapter update rejected");
		break;
	case DASH_MSG_BATTERY_HOT:
		dash_stop(dash, DASH_END_COOLDOWN, false, "battery too hot for the MCU");
		break;
	case DASH_MSG_CONNECTOR_HOT:
		dash_stop(dash, DASH_END_DONE, true, "connector too hot");
		break;
	default:
		dev_warn(dash->dev, "unknown message %#04x\n", msg);
		dash_stop(dash, DASH_END_FAILED, false, "unknown message");
		break;
	}

next:
	if ((dash->state == DASH_DETECT || dash->state == DASH_CHARGE) &&
	    dash_next(dash))
		dash_stop(dash, DASH_END_FAILED, false, "no interrupt");
}

/* Gives the data lines to the MCU, which then looks for an adapter */
static void dash_detect(struct dash *dash)
{
	unsigned int i;
	int ret;

	__pm_stay_awake(dash->ws);
	/* Interrupt and clock must not wait for the exit of a deep idle state */
	cpu_latency_qos_update_request(&dash->qos, 100);

	WRITE_ONCE(dash->state, DASH_DETECT);
	dash->deadline = jiffies + msecs_to_jiffies(dash->timing.detect);
	dash->events = 0;
	dash->got_msg = false;
	dash->expect_id = false;
	dash->noise = 0;

	gpiod_set_value_cansleep(dash->clk, 1);
	gpiod_set_value_cansleep(dash->reset, 1);
	usleep_range(10000, 11000);
	for (i = 0; i < dash->sw->ndescs; i++)
		gpiod_set_value_cansleep(dash->sw->desc[i], 1);
	usleep_range(20000, 21000);
	ret = dash_listen(dash);
	gpiod_set_value_cansleep(dash->reset, 0);
	usleep_range(5000, 5500);

	if (!ret)
		dash_drop_events(dash);
	else
		dash_stop(dash, DASH_END_DONE, false, "no interrupt");
}

/*
 * VBUS can be away for a moment. Only a longer time counts as unplugged and
 * permits new tries. Returns true if there is VBUS.
 */
static bool dash_track_plug(struct dash *dash, unsigned int *delay)
{
	int present;

	if (!dash_get(dash->charger, POWER_SUPPLY_PROP_PRESENT, &present) &&
	    present) {
		dash->vbus_gone = false;
		return true;
	}

	if (!dash->vbus_gone) {
		dash->vbus_gone = true;
		dash->unplug_end = jiffies + msecs_to_jiffies(dash->timing.unplug);
	}
	*delay = dash_remaining(dash->unplug_end);
	if (*delay)
		return false;

	dash->failures = 0;
	dash->silent = 0;
	dash->charged = false;
	dash->cooldown = false;
	dash->done = false;
	dash->deadline = jiffies;
	/* Whatever comes next starts with USB PD anyway */
	dash_restore_pd(dash, false);
	*delay = DASH_NO_POLL;

	return false;
}

/* Returns the time in ms after which to look again */
static unsigned int dash_idle(struct dash *dash)
{
	struct dash_battery bat;
	unsigned int delay;
	enum dash_end end;
	int type, ret;

	if (!dash_track_plug(dash, &delay))
		return delay;

	if (dash->done || !READ_ONCE(enable)) {
		dash_restore_pd(dash, dash_may_reset_pd(dash));
		return dash->pd_off ? DASH_ACTIVE_POLL_MS : DASH_NO_POLL;
	}

	delay = dash_remaining(dash->deadline);
	if (delay)
		return delay;

	if (dash_get(dash->charger, POWER_SUPPLY_PROP_USB_TYPE, &type) ||
	    type != POWER_SUPPLY_USB_TYPE_DCP ||
	    dash_check_charger(dash, &end) ||
	    dash_check_battery(dash, true, &end, &bat))
		return DASH_IDLE_POLL_MS;

	/* Not worth it, see DASH_CAPACITY_REDUCED */
	if (dash_wants_reduced(&bat) && dash_charger_fast(dash) &&
	    !READ_ONCE(reduced_current))
		return DASH_IDLE_POLL_MS;

	/*
	 * The phones that adapters with USB PD and Dash are made for do not
	 * negotiate USB PD, so the port must not have a contract with it.
	 */
	if (!dash->pd_off) {
		ret = tcpm_psy_set_sink_pd(dash->port, false,
					   dash_may_reset_pd(dash));
		if (ret == -EAGAIN)
			return DASH_ACTIVE_POLL_MS;
		if (ret < 0)
			return DASH_IDLE_POLL_MS;
		dash->pd_off = true;
		if (ret) {
			dash->deadline = jiffies +
					 msecs_to_jiffies(dash->timing.pd_off);
			return dash->timing.pd_off;
		}
	}

	dash_detect(dash);

	return DASH_ACTIVE_POLL_MS;
}

static void dash_detect_timeout(struct dash *dash)
{
	if (!dash->got_msg && ++dash->silent >= DASH_MAX_SILENT)
		dash_stop(dash, DASH_END_DONE, false, "no Dash adapter");
	else
		dash_stop(dash, DASH_END_FAILED, false, "no adapter found");
}

static void dash_work(struct work_struct *work)
{
	struct dash *dash = container_of(work, struct dash, work.work);
	unsigned int delay = DASH_ACTIVE_POLL_MS;
	enum dash_end end;
	const char *why;

	if (dash->state == DASH_DETECT || dash->state == DASH_CHARGE) {
		if (test_bit(DASH_EVENT_WATCHDOG, &dash->events))
			dash_stop(dash, DASH_END_FAILED, false, "no message in time");
		else if (!READ_ONCE(enable))
			dash_stop(dash, DASH_END_RETRY, false, "disabled");
		else if (test_and_clear_bit(DASH_EVENT_MSG, &dash->events))
			dash_message(dash);
	}

	switch (dash->state) {
	case DASH_IDLE:
		delay = dash_idle(dash);
		break;
	case DASH_DETECT:
		if (time_after_eq(jiffies, dash->deadline))
			dash_detect_timeout(dash);
		break;
	case DASH_CHARGE:
		why = dash_check_charger(dash, &end);
		if (why)
			dash_stop(dash, end, false, why);
		else if (time_after_eq(jiffies, dash->charge_end))
			dash_stop(dash, DASH_END_DONE, false, "time limit");
		break;
	case DASH_SETTLE:
		delay = dash_remaining(dash->settle_end);
		if (!delay)
			dash_settled(dash);
		break;
	}

	/* An event in the meantime has already queued it for an earlier time */
	if (delay != DASH_NO_POLL)
		queue_delayed_work(system_highpri_wq, &dash->work,
				   msecs_to_jiffies(delay));
}

static int dash_psy_notify(struct notifier_block *nb, unsigned long event,
			   void *data)
{
	struct dash *dash = container_of(nb, struct dash, psy_nb);

	if (event == PSY_EVENT_PROP_CHANGED &&
	    (data == dash->charger || data == dash->port))
		dash_kick(dash);

	return NOTIFY_DONE;
}

static const enum power_supply_property dash_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static int dash_get_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     union power_supply_propval *val)
{
	struct dash *dash = power_supply_get_drvdata(psy);
	enum dash_state state = READ_ONCE(dash->state);

	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;

	/*
	 * As long as the adapter can be at the battery and the gauge returns
	 * values from that time, no matter how much current there is: it also
	 * carries the load of the phone.
	 */
	val->intval = state == DASH_CHARGE || state == DASH_SETTLE;

	return 0;
}

static const struct power_supply_desc dash_psy_desc = {
	.name = "oneplus-dash",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = dash_properties,
	.num_properties = ARRAY_SIZE(dash_properties),
	.get_property = dash_get_property,
};

/* Waits until the charger has taken over again. The worker must be disabled. */
static void dash_stop_sync(struct dash *dash, enum dash_end end, const char *why)
{
	if (dash->state == DASH_DETECT || dash->state == DASH_CHARGE)
		dash_stop(dash, end, false, why);
	if (dash->state == DASH_SETTLE) {
		msleep(dash_remaining(dash->settle_end));
		dash_settled(dash);
	}
}

static void dash_quiesce(void *data)
{
	struct dash *dash = data;

	scoped_guard(mutex, &dash_list_lock)
		list_del_init(&dash->list);
	power_supply_unreg_notifier(&dash->psy_nb);
	disable_delayed_work_sync(&dash->work);

	dash_stop_sync(dash, DASH_END_DONE, "driver stopped");
	dash_restore_pd(dash, false);

	timer_shutdown_sync(&dash->watchdog);
	disable_delayed_work_sync(&dash->port_work);
}

static void dash_unreg_panic(void *data)
{
	struct dash *dash = data;

	atomic_notifier_chain_unregister(&panic_notifier_list, &dash->panic_nb);
}

static void dash_remove_qos(void *data)
{
	struct dash *dash = data;

	cpu_latency_qos_remove_request(&dash->qos);
}

static void dash_unreg_ws(void *data)
{
	wakeup_source_unregister(data);
}

/* The link makes this driver unbind before the one of the power supply */
static int dash_get_supply(struct dash *dash, const char *prop,
			   struct power_supply **psy)
{
	*psy = devm_power_supply_get_by_reference(dash->dev, prop);
	if (!*psy)
		return dev_err_probe(dash->dev, -EPROBE_DEFER,
				     "%s not ready\n", prop);
	if (IS_ERR(*psy))
		return dev_err_probe(dash->dev, PTR_ERR(*psy), "no %s\n", prop);

	if (!device_link_add(dash->dev, (*psy)->dev.parent,
			     DL_FLAG_AUTOREMOVE_CONSUMER))
		return dev_err_probe(dash->dev, -EINVAL, "no link to %s\n", prop);

	return 0;
}

static int dash_get_gpios(struct dash *dash)
{
	struct device *dev = dash->dev;
	unsigned int i;

	/* The switches first, in case somebody left the data lines at the MCU */
	dash->sw = devm_gpiod_get_array(dev, "switch", GPIOD_OUT_LOW);
	if (IS_ERR(dash->sw))
		return dev_err_probe(dev, PTR_ERR(dash->sw), "no switch GPIOs\n");
	dash->clk = devm_gpiod_get(dev, "clk", GPIOD_OUT_HIGH);
	if (IS_ERR(dash->clk))
		return dev_err_probe(dev, PTR_ERR(dash->clk), "no clk GPIO\n");
	dash->data = devm_gpiod_get(dev, "data", GPIOD_IN);
	if (IS_ERR(dash->data))
		return dev_err_probe(dev, PTR_ERR(dash->data), "no data GPIO\n");
	dash->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(dash->reset))
		return dev_err_probe(dev, PTR_ERR(dash->reset), "no reset GPIO\n");

	/* The watchdog needs them in its timer */
	for (i = 0; i < dash->sw->ndescs; i++)
		if (gpiod_cansleep(dash->sw->desc[i]))
			return dev_err_probe(dev, -EINVAL, "switch GPIOs can sleep\n");
	if (gpiod_cansleep(dash->reset))
		return dev_err_probe(dev, -EINVAL, "reset GPIO can sleep\n");

	dash->irq = gpiod_to_irq(dash->data);
	if (dash->irq < 0)
		return dev_err_probe(dev, dash->irq, "no data interrupt\n");

	return 0;
}

static int dash_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {};
	char **supplied_to;
	struct device *dev = &client->dev;
	struct dash *dash;
	int ret;

	dash = devm_kzalloc(dev, sizeof(*dash), GFP_KERNEL);
	if (!dash)
		return -ENOMEM;

	dash->dev = dev;
	dash->charger_ops = &dash_smbx_ops;
	dash->timing = dash_default_timing;
	dash->deadline = jiffies;
	INIT_LIST_HEAD(&dash->list);
	INIT_DELAYED_WORK(&dash->work, dash_work);
	INIT_DELAYED_WORK(&dash->port_work, dash_port_work);
	timer_setup(&dash->watchdog, dash_watchdog, 0);
	i2c_set_clientdata(client, dash);

	ret = dash_get_gpios(dash);
	if (ret)
		return ret;

	ret = dash_get_supply(dash, "oneplus,fuel-gauge", &dash->gauge);
	if (ret)
		return ret;
	ret = dash_get_supply(dash, "oneplus,charger", &dash->charger);
	if (ret)
		return ret;
	ret = dash_get_supply(dash, "oneplus,usb-c-port", &dash->port);
	if (ret)
		return ret;

	dash->ws = wakeup_source_register(dev, "oneplus-dash");
	if (!dash->ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, dash_unreg_ws, dash->ws);
	if (ret)
		return ret;

	cpu_latency_qos_add_request(&dash->qos, PM_QOS_DEFAULT_VALUE);
	ret = devm_add_action_or_reset(dev, dash_remove_qos, dash);
	if (ret)
		return ret;

	/* While it is online, it goes straight into the battery */
	supplied_to = devm_kzalloc(dev, sizeof(*supplied_to), GFP_KERNEL);
	if (!supplied_to)
		return -ENOMEM;
	supplied_to[0] = devm_kstrdup(dev, dash->gauge->desc->name, GFP_KERNEL);
	if (!supplied_to[0])
		return -ENOMEM;

	cfg.drv_data = dash;
	cfg.fwnode = dev_fwnode(dev);
	cfg.supplied_to = supplied_to;
	cfg.num_supplicants = 1;
	dash->psy = devm_power_supply_register(dev, &dash_psy_desc, &cfg);
	if (IS_ERR(dash->psy))
		return dev_err_probe(dev, PTR_ERR(dash->psy),
				     "cannot register the power supply\n");

	dash->panic_nb.notifier_call = dash_panic;
	atomic_notifier_chain_register(&panic_notifier_list, &dash->panic_nb);
	ret = devm_add_action_or_reset(dev, dash_unreg_panic, dash);
	if (ret)
		return ret;

	dash_reset_mcu(dash);

	dash->psy_nb.notifier_call = dash_psy_notify;
	ret = power_supply_reg_notifier(&dash->psy_nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, dash_quiesce, dash);
	if (ret)
		return ret;

	scoped_guard(mutex, &dash_list_lock)
		list_add(&dash->list, &dash_list);
	dash_kick(dash);

	return 0;
}

static void dash_shutdown(struct i2c_client *client)
{
	/* Remove does not follow */
	dash_quiesce(i2c_get_clientdata(client));
}

/* The wakeup source is not enough, userspace can suspend regardless of it */
static int dash_prepare(struct device *dev)
{
	struct dash *dash = dev_get_drvdata(dev);

	return READ_ONCE(dash->state) == DASH_IDLE ? 0 : -EBUSY;
}

/* Started after dash_prepare(). The charger and the gauge suspend later. */
static int dash_suspend(struct device *dev)
{
	struct dash *dash = dev_get_drvdata(dev);

	disable_delayed_work_sync(&dash->work);
	dash_stop_sync(dash, DASH_END_RETRY, "system sleep");

	return 0;
}

static int dash_resume(struct device *dev)
{
	struct dash *dash = dev_get_drvdata(dev);

	enable_delayed_work(&dash->work);
	dash_kick(dash);

	return 0;
}

static const struct dev_pm_ops dash_pm_ops = {
	.prepare = pm_sleep_ptr(dash_prepare),
	SYSTEM_SLEEP_PM_OPS(dash_suspend, dash_resume)
};

static const struct of_device_id dash_of_match[] = {
	{ .compatible = "oneplus,enchilada-dash" },
	{ }
};
MODULE_DEVICE_TABLE(of, dash_of_match);

static const struct i2c_device_id dash_id[] = {
	{ "enchilada-dash" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, dash_id);

static struct i2c_driver dash_driver = {
	.driver = {
		.name = "oneplus-dash",
		.of_match_table = dash_of_match,
		.pm = pm_ptr(&dash_pm_ops),
	},
	.probe = dash_probe,
	.shutdown = dash_shutdown,
	.id_table = dash_id,
};
module_i2c_driver(dash_driver);

MODULE_DESCRIPTION("OnePlus Dash charging");
MODULE_LICENSE("GPL");

#if IS_ENABLED(CONFIG_CHARGER_ONEPLUS_DASH_KUNIT_TEST)
#include "oneplus_dash_test.c"
#endif
