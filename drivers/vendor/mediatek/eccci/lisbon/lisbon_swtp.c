// SPDX-License-Identifier: GPL-2.0
/*
 * lisbon (Motorola Moto G60s, MT6785): SWTP, the transmit power state the
 * application processor reports to the modem. Replaces the vendor file
 * eccci/port/ccci_swtp.c, which uses the 4.14 GPIO/EINT interfaces and a DT
 * node of its own.
 *
 * Vendor behaviour on lisbon (kernel-mtk f249d37c8e9f; port/Makefile defines
 * none of SAIPAN_SWTP_CONFIG, AUSTIN_SWTP_CONFIG, KYOTO_SWTP_CUST for the
 * product lisbon, so MAX_PIN_NUM is 2 and no project rule applies), checked
 * against the 4.14 boot log (swtp_* and sysmsg lines):
 *  - one line: dtbo node swtp, GPIO13, armed level low, debounce
 *    512 ms; the node swtp1 does not exist ("can't find swtp1", ret -3)
 *  - every debounced level change toggles the pin state (low = plug in) and
 *    sends MD_SW_MD1_TX_POWER (0x10e) on the system channel with the mode in
 *    the reserved word of the CCCI header (ID_UPDATE_TX_POWER)
 *  - the mode is always SWTP_NO_TX_POWER (1): the board vendor replaced the
 *    MediaTek rule "a pin plugged in -> SWTP_DO_TX_POWER" by per project
 *    rules, none of which is built for lisbon. 4.14 log: line low at boot,
 *    "swtp_send_tx_power to MD1,state=1"
 *  - the modem asks with MD_SW_MD1_TX_POWER_REQ (0x110) right after READY and
 *    gets the same message
 *  - a failed send (modem not ready, -304) is retried after 5 s, then every
 *    2 s, at most 30 times
 *  - the mode also goes to the pin broadcast (inject_pin_status_event,
 *    name "RF_cable")
 *
 * Differences to the vendor file:
 *  - the line is the GPIO mediatek,swtp-gpios of the modem node (active low,
 *    so the logical value is the vendor pin state, 1 = plug in)
 *  - both edges with a 512 ms software debounce and the level read after it,
 *    instead of a level interrupt whose type is flipped in the hard interrupt
 *    handler (the EINT hardware debounce works only for level triggers)
 *  - sends run in process context (work, ccci_sys thread) under a mutex; the
 *    retries are a re-armed delayed work instead of msleep() in one work
 *  - the class swtp/swtp_gpio_state (legacy GPIO number) is replaced by
 *    debugfs lisbon-modem/swtp
 * Like the rest of the port there is no teardown: GPIO and interrupt stay
 * requested until reboot (the module cannot be removed).
 */

#include <linux/debugfs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/seq_file.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>

#include "mt-plat/mtk_ccci_common.h"
#include "ccci_swtp.h"
#include "lisbon_plat.h"

#define SWTP_DEBOUNCE_MS	512	/* dtbo node swtp: debounce = <512000> us */
#define SWTP_FIRST_RETRY_MS	5000	/* vendor: schedule_delayed_work(5 * HZ) */
#define SWTP_RETRY_MS		2000	/* vendor: msleep(2000) */
#define SWTP_MAX_RETRY		30	/* vendor: MAX_RETRY_CNT */
#define SWTP_HIST		32

enum swtp_reason {
	SWTP_R_EDGE,
	SWTP_R_MD_REQ,
	SWTP_R_RETRY,
};

static const char *const swtp_reason_name[] = {
	[SWTP_R_EDGE] = "line change",
	[SWTP_R_MD_REQ] = "md request",
	[SWTP_R_RETRY] = "retry",
};

struct swtp_ev {
	u64 ns;
	u8 reason;
	s8 level;
	int mode;
	int ret;
};

static struct {
	struct mutex lock;	/* state, counters, history, sends */
	bool init;
	int md_id;
	struct gpio_desc *gpio;
	int irq;
	int irq_err;
	int pin;		/* vendor gpio_state[0], 1 = plug in */
	int level;		/* last logical level read, -1 = none */
	int tx_power_mode;
	unsigned int irqs;	/* edges (written in hard irq context) */
	unsigned int changes;
	unsigned int md_req;
	u64 md_req_ns;
	unsigned int sent_ok;
	unsigned int sent_fail;
	int last_ret;
	int tries;
	struct delayed_work debounce_work;
	struct delayed_work tx_work;
	struct swtp_ev hist[SWTP_HIST];
	unsigned int head;
	unsigned int count;
} sw = {
	.lock = __MUTEX_INITIALIZER(sw.lock),
	.irq = -1,
	.level = -1,
	.tx_power_mode = SWTP_NO_TX_POWER,
};

/* vendor swtp_send_tx_power(); called with sw.lock held */
static int swtp_send_locked(enum swtp_reason reason)
{
	int mode = sw.tx_power_mode;
	struct swtp_ev *e;
	int ret;

	lockdep_assert_held(&sw.lock);
	ret = exec_ccci_kern_func_by_md_id(sw.md_id, ID_UPDATE_TX_POWER,
					   (char *)&mode, sizeof(mode));
	if (ret)
		sw.sent_fail++;
	else
		sw.sent_ok++;
	sw.last_ret = ret;

	e = &sw.hist[sw.head];
	e->ns = ktime_get_boottime_ns();
	e->reason = reason;
	e->level = sw.level;
	e->mode = mode;
	e->ret = ret;
	sw.head = (sw.head + 1) % SWTP_HIST;
	if (sw.count < SWTP_HIST)
		sw.count++;
	return ret;
}

/* vendor swtp_send_tx_power_state(): one try, retries in tx_work */
static void swtp_send_state_locked(enum swtp_reason reason)
{
	int ret = swtp_send_locked(reason);

	if (ret < 0 && schedule_delayed_work(&sw.tx_work,
				msecs_to_jiffies(SWTP_FIRST_RETRY_MS))) {
		sw.tries = 0;
		lisbon_diag_event("swtp: send mode %d (%s) failed %d, retry in 5 s",
				  sw.tx_power_mode, swtp_reason_name[reason],
				  ret);
	}
}

/* vendor swtp_tx_delayed_work() */
static void swtp_tx_work(struct work_struct *work)
{
	int ret;

	mutex_lock(&sw.lock);
	ret = swtp_send_locked(SWTP_R_RETRY);
	if (!ret) {
		lisbon_diag_event("swtp: mode %d sent (retry %d)",
				  sw.tx_power_mode, sw.tries + 1);
		sw.tries = 0;
	} else if (++sw.tries < SWTP_MAX_RETRY) {
		schedule_delayed_work(&sw.tx_work,
				      msecs_to_jiffies(SWTP_RETRY_MS));
	} else {
		lisbon_diag_event("swtp: mode %d not sent after %d tries (%d)",
				  sw.tx_power_mode, sw.tries, ret);
		sw.tries = 0;
	}
	mutex_unlock(&sw.lock);
}

/* vendor swtp_switch_state() + swtp_send_tx_power_state() after the debounce */
static void swtp_debounce_work(struct work_struct *work)
{
	int level;

	mutex_lock(&sw.lock);
	level = gpiod_get_value_cansleep(sw.gpio);
	if (level < 0) {
		lisbon_diag_event("swtp: line read failed %d", level);
		goto out;
	}
	sw.level = level;
	if (level == sw.pin)
		goto out;
	sw.pin = level ? SWTP_EINT_PIN_PLUG_IN : SWTP_EINT_PIN_PLUG_OUT;
	sw.changes++;
	/* lisbon build of the vendor rule: always no tx power reduction */
	sw.tx_power_mode = SWTP_NO_TX_POWER;
	inject_pin_status_event(sw.tx_power_mode, "RF_cable");
	lisbon_diag_event("swtp: line %s, mode %d", level ? "low (plug in)" :
			  "high (plug out)", sw.tx_power_mode);
	swtp_send_state_locked(SWTP_R_EDGE);
out:
	mutex_unlock(&sw.lock);
}

static irqreturn_t swtp_irq(int irq, void *data)
{
	WRITE_ONCE(sw.irqs, sw.irqs + 1);
	mod_delayed_work(system_percpu_wq, &sw.debounce_work,
			 msecs_to_jiffies(SWTP_DEBOUNCE_MS));
	return IRQ_HANDLED;
}

/* vendor swtp_md_tx_power_req_hdlr(): MD_SW_MD1_TX_POWER_REQ, ccci_sys thread */
static int swtp_md_req(int md_id, int data)
{
	if (md_id != sw.md_id)
		return -1;
	mutex_lock(&sw.lock);
	sw.md_req++;
	sw.md_req_ns = ktime_get_boottime_ns();
	swtp_send_state_locked(SWTP_R_MD_REQ);
	lisbon_diag_event("swtp: md request (0x%x), mode %d sent %d",
			  data, sw.tx_power_mode, sw.last_ret);
	mutex_unlock(&sw.lock);
	return 0;
}

/* called by port_sys_init() for MD1, after lisbon_plat_probe() */
int swtp_init(int md_id)
{
	struct device *dev = lisbon_plat_dev();
	int ret;

	if (md_id != MD_SYS1 || sw.init)
		return -1;
	sw.md_id = md_id;
	sw.pin = SWTP_EINT_PIN_PLUG_OUT;	/* vendor initial gpio_state */
	INIT_DELAYED_WORK(&sw.debounce_work, swtp_debounce_work);
	INIT_DELAYED_WORK(&sw.tx_work, swtp_tx_work);
	sw.init = true;

	ret = register_ccci_sys_call_back(md_id, MD_SW_MD1_TX_POWER_REQ,
					  swtp_md_req);
	if (ret)
		lisbon_diag_event("swtp: md request callback not registered %d",
				  ret);

	if (!dev) {
		lisbon_diag_event("swtp: no platform device, md requests only");
		return 0;
	}
	sw.gpio = gpiod_get_optional(dev, "mediatek,swtp", GPIOD_IN);
	if (IS_ERR(sw.gpio)) {
		ret = PTR_ERR(sw.gpio);
		sw.gpio = NULL;
		lisbon_diag_event("swtp: line not available %d, md requests only",
				  ret);
		return 0;
	}
	if (!sw.gpio) {
		lisbon_diag_event("swtp: no mediatek,swtp-gpios, md requests only");
		return 0;
	}
	ret = gpiod_to_irq(sw.gpio);
	if (ret < 0) {
		sw.irq_err = ret;
		lisbon_diag_event("swtp: no interrupt for the line %d", ret);
	} else {
		sw.irq = ret;
		ret = request_irq(sw.irq, swtp_irq,
				  IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
				  "lisbon-swtp", &sw);
		if (ret) {
			sw.irq_err = ret;
			sw.irq = -1;
			lisbon_diag_event("swtp: interrupt request failed %d",
					  ret);
		}
	}
	/*
	 * vendor: the level low interrupt fires once after the debounce when
	 * the line is low at init, the state then goes to the modem
	 */
	schedule_delayed_work(&sw.debounce_work,
			      msecs_to_jiffies(SWTP_DEBOUNCE_MS));
	lisbon_diag_event("swtp: line gpio irq %d, initial check in %d ms",
			  sw.irq, SWTP_DEBOUNCE_MS);
	return 0;
}

static int swtp_show(struct seq_file *m, void *v)
{
	unsigned int i, idx;
	int raw = -1;

	mutex_lock(&sw.lock);
	seq_printf(m, "init: %s, md%d\n", sw.init ? "yes" : "no", sw.md_id + 1);
	if (sw.gpio)
		raw = gpiod_get_raw_value_cansleep(sw.gpio);
	seq_printf(m, "line: %s, irq %d (error %d), raw level now %d\n",
		   sw.gpio ? "mediatek,swtp-gpios" : "none", sw.irq,
		   sw.irq_err, raw);
	seq_printf(m, "pin state: %d (%s), last debounced level %d, edges %u, changes %u\n",
		   sw.pin, sw.pin == SWTP_EINT_PIN_PLUG_IN ? "plug in" :
		   "plug out", sw.level, READ_ONCE(sw.irqs), sw.changes);
	seq_printf(m, "tx_power_mode: %d (%s)\n", sw.tx_power_mode,
		   sw.tx_power_mode == SWTP_NO_TX_POWER ? "SWTP_NO_TX_POWER" :
		   "SWTP_DO_TX_POWER");
	seq_printf(m, "md requests (0x%x): %u", MD_SW_MD1_TX_POWER_REQ,
		   sw.md_req);
	if (sw.md_req)
		seq_printf(m, ", last [%llu.%03llu]",
			   sw.md_req_ns / NSEC_PER_SEC,
			   (sw.md_req_ns % NSEC_PER_SEC) / NSEC_PER_MSEC);
	seq_printf(m, "\nsends (0x%x): ok %u, failed %u, last ret %d, retry %s (try %d)\n",
		   MD_SW_MD1_TX_POWER, sw.sent_ok, sw.sent_fail, sw.last_ret,
		   delayed_work_pending(&sw.tx_work) ? "pending" : "idle",
		   sw.tries);
	seq_puts(m, "history (time, reason, level, mode, ret):\n");
	idx = (sw.head + SWTP_HIST - sw.count) % SWTP_HIST;
	for (i = 0; i < sw.count; i++) {
		struct swtp_ev *e = &sw.hist[(idx + i) % SWTP_HIST];

		seq_printf(m, "[%5llu.%03llu] %-11s %2d %d %d\n",
			   e->ns / NSEC_PER_SEC,
			   (e->ns % NSEC_PER_SEC) / NSEC_PER_MSEC,
			   swtp_reason_name[e->reason], e->level, e->mode,
			   e->ret);
	}
	mutex_unlock(&sw.lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(swtp);

void lisbon_swtp_debugfs(struct dentry *dir)
{
	debugfs_create_file("swtp", 0444, dir, NULL, &swtp_fops);
}
