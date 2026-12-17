// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 system sleep through the SPM firmware of the vendor TF-A.
 *
 * The vendor TF-A loads the SPM PCM firmware from its partition but leaves it stopped until the
 * kernel starts it with the SiP call SPM_ARGS(SPMFW_IDX_KICK, firmware index, DRAM data rate).
 * The start also loads the SPM Vcore DVFS tables and runs the firmware with Vcore DVS and DRAM
 * DFS disabled, so Vcore and the DRAM rate stay as the bootloader left them until the DVFSRC
 * driver enables them. The DVFSRC driver probes before this driver's late initcall and starts the
 * firmware itself through mtk_lisbon_spm_start(); the start happens only once.
 *
 * The TF-A reports PSCI SYSTEM_SUSPEND, but implements it as a power down of the last cluster
 * without the SPM sleep sequence. The SPM sleep (26 MHz clock and PLLs off, DRAM in self-refresh,
 * Vcore at its sleep voltage, CPU bucks off) is entered on the last online CPU with
 *   - SPM_ARGS(PCM_WDT, 1, 30): arm the PCM watchdog on the way into the TF-A,
 *   - SPM_PWR_CTRL_ARGS(suspend, wake source, mask): the SPM wake-up events,
 *   - SPM_SUSPEND_ARGS(pcm_flags, pcm_flags1, PCM timer, resource requests),
 *   - PSCI CPU_SUSPEND with the power state 0x01010005 (cluster power down, state id 5).
 * The TF-A arms the PCM watchdog to the PCM timer plus 30 s before the WFI. After the wake-up
 * SPM_ARGS(PCM_WDT, 0, 0) disarms it again right after the last sleep (on the error paths in
 * the finish callback); the SPM reports the wake-up event, the sleep time
 * and the time with the 26 MHz clock off in its software reserved registers.
 *
 * The PCM timer bounds every sleep, so that a sleep that does not end in a wake-up ends in a reset
 * by the PCM watchdog (through the TOPRGU, see mtk_wdt). A wake-up by the PCM timer alone is not a
 * system wake-up: the driver sends the SoC back to sleep without resuming the devices. The PCM
 * timer also ends the sleep at the next alarm of the RTC that backs the alarm timers: with the
 * 26 MHz clock off, the RTC alarm interrupt of the MT6359 reaches the SPM up to about 17 s late,
 * while the PCM timer runs on the 32 kHz clock of the SPM.
 *
 * The SSPM keeps INFRA, VRF18 and DRAM requested until it gets the SPM_SUSPEND command through its
 * mailbox; without it the SPM keeps the infra bus, VRF18 and the 26 MHz clock on. SPM_RESUME
 * after the wake-up gives it back its normal operation. Without the SSPM node its SRAM has to
 * stay on (DISABLE_SSPM_SRAM_SLEEP).
 *
 * The infra MTCMOS stays on (DISABLE_INFRA_PDN): powering it down loses the state of the infra
 * peripherals, among them the USB device port, which does not come back.
 *
 * The SPM wake-up events of devices are derived from the interrupts Linux has enabled for wake-up:
 * every wake-up interrupt is traced back to the GIC SPI that carries it (through chained interrupt
 * controllers such as the EINT block or the PMIC), and the SPI selects the SPM event of its
 * block. Interrupts of blocks without an SPM event cannot wake the system from this state. The
 * other events keep the default of the firmware; among them is the event that wakes the CPU
 * after the SPM resumed the system, without it the system does not come back.
 *
 * The SiP function IDs, argument layouts and flag values follow the vendor kernel (GPL-2.0).
 */

#define pr_fmt(fmt) "mt6785-spm: " fmt

#include <clocksource/arm_arch_timer.h>
#include <linux/alarmtimer.h>
#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/cpumask.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/irqdomain.h>
#include <linux/mfd/syscon.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/psci.h>
#include <linux/regmap.h>
#include <linux/rtc.h>
#include <linux/seq_file.h>
#include <linux/soc/mediatek/mtk-lisbon-spm.h>
#include <linux/suspend.h>
#include <linux/timerqueue.h>

#define MTK_SIP_SPM_SUSPEND_ARGS	0xc2000220
#define MTK_SIP_SPM_FIRMWARE_STATUS	0xc2000221
#define MTK_SIP_SPM_PWR_CTRL_ARGS	0xc2000224
#define MTK_SIP_SPM_ARGS		0xc200022a
#define MTK_SIP_SPM_GET_PWR_CTRL_ARGS	0xc200022b

/* SPM_ARGS commands */
#define SPM_ARGS_SPMFW_IDX_KICK		0
#define SPM_ARGS_PCM_WDT		8

/* SPM_(GET_)PWR_CTRL_ARGS: scenario and field */
#define SPM_PWR_CTRL_SUSPEND		17
#define PW_WAKE_SRC			12

/* SPM_FIRMWARE_STATUS */
#define SPM_FW_LOADED			1
#define SPM_FW_RUNNING			2

/* PSCI power state of the SPM suspend: power down, affinity level 1, state id 5 */
#define MT6785_SPM_SUSPEND_STATE	0x01010005

/* pcm_flags */
#define SPM_FLAG_DISABLE_INFRA_PDN	BIT(1)
#define SPM_FLAG_DISABLE_VCORE_DVS	BIT(3)
#define SPM_FLAG_DISABLE_VCORE_DFS	BIT(4)
#define SPM_FLAG_DISABLE_SSPM_SRAM_SLEEP BIT(17)
/* pcm_flags1 */
#define SPM_FLAG1_ENABLE_BIG_BUCK_OFF	BIT(7)
#define SPM_FLAG1_ENABLE_BIG_BUCK_ON	BIT(8)
#define SPM_FLAG1_FORCE_CPU_BUCK_OFF	BIT(9)
#define SPM_FLAG1_DISABLE_VS1_VOTER	BIT(22)
#define SPM_FLAG1_DISABLE_VS2_VOTER	BIT(23)

/* PCM timer: 32 kHz ticks; the PCM watchdog fires 30 s after the timer */
#define PCM_32K_HZ			32768
#define PCM_WDT_TIMEOUT			(30 * PCM_32K_HZ)
#define PCM_TIMER_MAX			(U32_MAX - PCM_WDT_TIMEOUT)
/* a remaining sleep shorter than this ends the sleep */
#define PCM_WAKE_SLACK			(PCM_32K_HZ / 32)

/* SPM wake-up events (PCM_REG12 bits) */
#define WAKE_PCM_TIMER			BIT(0)
#define WAKE_KP				BIT(2)
#define WAKE_CONN2AP			BIT(5)
#define WAKE_EINT			BIT(6)
#define WAKE_CONN_WDT			BIT(7)
#define WAKE_CCIF0			BIT(8)
#define WAKE_SCP			BIT(11)
#define WAKE_CCIF1			BIT(18)
#define WAKE_MD2AP_PEER			BIT(23)
#define WAKE_MD1_WDT			BIT(25)
#define WAKE_AP2AP_PEER			BIT(26)
#define WAKE_SPM_CPU			BIT(28)	/* the TF-A request to sleep, still set at the wake-up */

/* events of blocks with a Linux interrupt; all others follow the firmware default */
#define WAKE_DEVICE_EVENTS		(WAKE_KP | WAKE_CONN2AP | WAKE_EINT | WAKE_CONN_WDT | \
					 WAKE_CCIF0 | WAKE_SCP | WAKE_CCIF1 | WAKE_MD2AP_PEER | \
					 WAKE_MD1_WDT | WAKE_AP2AP_PEER)

/* events that stand for exactly one edge-triggered interrupt */
#define WAKE_EDGE_EVENTS		(WAKE_KP | WAKE_MD1_WDT)

/* SPM registers */
#define SPM_SRC_REQ			0x0b8
#define SPM_PCM_REG13_DATA		0x110
#define SPM_SRC_REQ_STA(n)		(0x114 + 4 * (n))
#define SPM_WAKEUP_STA			0x140
#define SPM_PWR_STATUS			0x160
#define SPM_PWR_STATUS_2ND		0x164
#define SPM_PC_STA			0x1a4
#define SPM_SW_FLAG_0			0x600
#define SPM_SW_RSV_0			0x608	/* wake-up events of the last sleep */
#define SPM_SW_RSV_4			0x618	/* time with 26 MHz off, 32 kHz ticks */
#define SPM_SW_RSV_5			0x61c	/* wake-up misc */
#define SPM_SW_RSV_6			0x620	/* sleep time, 32 kHz ticks */
#define SPM_DVFS_LEVEL			0x708
#define SPM_DVFS_STA			0x70c
#define SPM_PCM_WDT_LATCH_SPARE_0	0x89c	/* firmware debug flags */
#define SPM_PCM_WDT_LATCH_SPARE_1	0x8a0

/* SSPM mailbox 1: the SPM command pin uses slots 2..9 and interrupt bit 1 */
#define SSPM_MBOX_IN_IRQ		0x0
#define SSPM_MBOX_OUT_IRQ		0x4
#define SSPM_SPM_SLOT			2
#define SSPM_SPM_SLOTS			8
#define SSPM_SPM_IRQ			BIT(1)
#define SSPM_SPM_TAG			0x4d010708	/* 'M', send mailbox, pin 7, 8 slots */
#define SSPM_CMD_SUSPEND		0
#define SSPM_CMD_RESUME			1

struct mt6785_spm_wake_irq {
	u16 spi;
	u32 events;
};

/* GIC SPI of a block -> its SPM wake-up events */
static const struct mt6785_spm_wake_irq mt6785_spm_wake_irqs[] = {
	{  75, WAKE_KP },				/* keypad */
	{  77, WAKE_MD1_WDT | WAKE_MD2AP_PEER },	/* modem watchdog */
	{  78, WAKE_CONN_WDT },				/* connsys watchdog */
	{ 174, WAKE_CCIF0 },				/* AP CCIF, channel 0 */
	{ 175, WAKE_CCIF1 },				/* AP CCIF, channel 1 */
	{ 199, WAKE_AP2AP_PEER },			/* DPMAIF */
	{ 201, WAKE_SCP },				/* SCP */
	{ 204, WAKE_EINT },				/* EINT */
	{ 321, WAKE_CONN2AP },				/* connsys BGF */
	{ 322, WAKE_CONN2AP },				/* connsys WLAN */
	{ 323, WAKE_CONN2AP },				/* connsys */
};

struct mt6785_spm_status {
	u32 events;		/* SPM_SW_RSV_0 */
	u32 misc;		/* SPM_SW_RSV_5 */
	u32 sleep_ticks;	/* SPM_SW_RSV_6 */
	u32 off26m_ticks;	/* SPM_SW_RSV_4 */
	u32 debug0;
	u32 debug1;
	u32 reg13;
	u32 req_sta[5];		/* resource requests at the wake-up */
	u32 wake_src;		/* mask the sleep was entered with */
	u64 asleep_ticks;	/* all sleeps of this suspend */
	u64 off26m_total;	/* time with 26 MHz off in all sleeps */
	unsigned int sleeps;	/* SPM sleeps of this suspend */
	bool rtc_alarm;		/* the PCM timer ended the sleep at the RTC alarm */
	u32 pwr_status;		/* MTCMOS status at the entry */
	u32 pwr_status_2nd;
	int ret;		/* CPU_SUSPEND result */
	int sspm_suspend;	/* SSPM answers */
	int sspm_resume;
	u64 woke_at;		/* arch counter at the last wake-up */
	u64 gap_min;		/* shortest wake-up to next entry, arch counter ticks */
	bool valid;
};

static bool kick = true;
module_param(kick, bool, 0444);
MODULE_PARM_DESC(kick, "start the SPM firmware at boot (default=1)");

static unsigned int spmfw_idx;
module_param(spmfw_idx, uint, 0444);
MODULE_PARM_DESC(spmfw_idx, "SPM firmware index passed with the start (default=0)");

static unsigned int dram_rate = 4266;
module_param(dram_rate, uint, 0444);
MODULE_PARM_DESC(dram_rate, "DRAM data rate passed with the start (default=4266)");

static unsigned int pcm_flags = SPM_FLAG_DISABLE_INFRA_PDN | SPM_FLAG_DISABLE_VCORE_DVS |
				SPM_FLAG_DISABLE_VCORE_DFS;
module_param(pcm_flags, uint, 0644);
MODULE_PARM_DESC(pcm_flags, "SPM pcm_flags for system suspend");

static unsigned int pcm_flags1 = SPM_FLAG1_ENABLE_BIG_BUCK_OFF | SPM_FLAG1_ENABLE_BIG_BUCK_ON |
				 SPM_FLAG1_FORCE_CPU_BUCK_OFF | SPM_FLAG1_DISABLE_VS1_VOTER |
				 SPM_FLAG1_DISABLE_VS2_VOTER;
module_param(pcm_flags1, uint, 0644);
MODULE_PARM_DESC(pcm_flags1, "SPM pcm_flags1 for system suspend");

static unsigned int wake_period = 120;
module_param(wake_period, uint, 0644);
MODULE_PARM_DESC(wake_period,
		 "longest SPM sleep in seconds, the PCM watchdog resets 30 s later (default=120)");

static unsigned int resources;
module_param(resources, uint, 0644);
MODULE_PARM_DESC(resources, "SPM resources kept on during system suspend (default=0: none)");

static unsigned int suspend_state = MT6785_SPM_SUSPEND_STATE;
module_param(suspend_state, uint, 0644);
MODULE_PARM_DESC(suspend_state, "PSCI power state for system suspend (default=0x01010005)");

static unsigned int wake_extra;
module_param(wake_extra, uint, 0644);
MODULE_PARM_DESC(wake_extra, "SPM wake-up events added to the ones derived from the wake-up interrupts");

/* test aids, settable only with CONFIG_MTK_LISBON_SPM_TEST */
static bool pcm_wdt_test;
static unsigned int loop_delay_us;
static bool loop_sspm = true;
static unsigned int period_ms;
static unsigned int pending_test;

#ifdef CONFIG_MTK_LISBON_SPM_TEST
module_param(pcm_wdt_test, bool, 0644);
MODULE_PARM_DESC(pcm_wdt_test,
		 "test aid: sleep without the PCM timer wake-up, the PCM watchdog must reset after 31 s");
module_param(loop_delay_us, uint, 0644);
MODULE_PARM_DESC(loop_delay_us, "test aid: delay before the next sleep after a PCM timer wake-up");
module_param(loop_sspm, bool, 0644);
MODULE_PARM_DESC(loop_sspm, "test aid: SSPM resume and suspend between two sleeps of one suspend");
module_param(period_ms, uint, 0644);
MODULE_PARM_DESC(period_ms, "test aid: longest sleep in ms instead of wake_period (0 = wake_period)");
module_param(pending_test, uint, 0644);
MODULE_PARM_DESC(pending_test,
		 "test aid: mark this interrupt pending before the second sleep of the next suspend (once)");
#endif

static void __iomem *sspm_mbox;
static void __iomem *sspm_mbox_ctrl;
static struct regmap *spm_regmap;
static struct irq_domain *gic_domain;
static struct device_node *gic_np;
static struct mt6785_spm_status last;
static u32 sleep_wake_src;
static u64 rtc_alarm_ticks;	/* PCM ticks until the next RTC alarm, 0 without one */
static u32 fw_wake_src;		/* firmware default, read before the first change */
static struct dentry *spm_dir;

static unsigned long mt6785_spm_fw_status(void)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_SPM_FIRMWARE_STATUS, 0, 0, 0, 0, 0, 0, 0, &res);
	return res.a0;
}

static unsigned long mt6785_spm_args(unsigned long cmd, unsigned long a1, unsigned long a2)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_SPM_ARGS, cmd, a1, a2, 0, 0, 0, 0, &res);
	return res.a0;
}

static DEFINE_MUTEX(start_lock);
static bool start_done;

/**
 * mtk_lisbon_spm_start() - start the SPM firmware once
 *
 * Reads the default wake-up sources of the firmware and starts the loaded firmware unless the
 * module parameter kick is off. Later calls only report the state.
 *
 * Return: true when the SPM firmware runs.
 */
bool mtk_lisbon_spm_start(void)
{
	struct arm_smccc_res res;
	unsigned long status;

	if (!of_machine_is_compatible("mediatek,mt6785"))
		return false;

	mutex_lock(&start_lock);
	if (!start_done) {
		arm_smccc_smc(MTK_SIP_SPM_GET_PWR_CTRL_ARGS, SPM_PWR_CTRL_SUSPEND, PW_WAKE_SRC, 0,
			      0, 0, 0, 0, &res);
		fw_wake_src = res.a0;

		status = mt6785_spm_fw_status();
		if (status == SPM_FW_LOADED && kick) {
			mt6785_spm_args(SPM_ARGS_SPMFW_IDX_KICK, spmfw_idx, dram_rate);
			pr_info("SPM firmware started (index %u, DRAM %u): status %lu\n",
				spmfw_idx, dram_rate, mt6785_spm_fw_status());
		}
		start_done = true;
	}
	status = mt6785_spm_fw_status();
	mutex_unlock(&start_lock);

	return status == SPM_FW_RUNNING;
}
EXPORT_SYMBOL_GPL(mtk_lisbon_spm_start);

static u32 mt6785_spm_read(unsigned int reg)
{
	u32 val = 0;

	regmap_read(spm_regmap, reg, &val);
	return val;
}

static int mt6785_spm_sspm_cmd(u32 cmd)
{
	unsigned int i;
	u32 val;
	int ret;

	if (!sspm_mbox)
		return -ENODEV;
	/*
	 * Nothing services the answer interrupt: an answer that came only after
	 * an earlier command timed out is still flagged. Acknowledge it, else
	 * every later command would find the pin busy and the SSPM would never
	 * see another SPM_SUSPEND.
	 */
	if (readl(sspm_mbox_ctrl + SSPM_MBOX_OUT_IRQ) & SSPM_SPM_IRQ) {
		pr_warn_once("SSPM: late answer to an earlier command\n");
		writel(SSPM_SPM_IRQ, sspm_mbox_ctrl + SSPM_MBOX_OUT_IRQ);
	}

	writel(cmd, sspm_mbox + SSPM_SPM_SLOT * 4);
	for (i = 1; i < SSPM_SPM_SLOTS; i++)
		writel(0, sspm_mbox + (SSPM_SPM_SLOT + i) * 4);
	writel(SSPM_SPM_IRQ, sspm_mbox_ctrl + SSPM_MBOX_IN_IRQ);

	ret = readl_poll_timeout_atomic(sspm_mbox_ctrl + SSPM_MBOX_OUT_IRQ, val,
					val & SSPM_SPM_IRQ, 1, 200000);
	if (ret)
		return ret;
	writel(SSPM_SPM_IRQ, sspm_mbox_ctrl + SSPM_MBOX_OUT_IRQ);

	return (int)readl(sspm_mbox + SSPM_SPM_SLOT * 4);
}

static void mt6785_spm_sspm_init(void)
{
	struct device_node *np;
	unsigned int i;
	u32 tag;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6785-sspm");
	if (!np || !of_device_is_available(np)) {
		pr_info("no SSPM, its SRAM stays on in system suspend\n");
		of_node_put(np);
		return;
	}
	sspm_mbox = of_iomap(np, of_property_match_string(np, "reg-names", "mbox1"));
	sspm_mbox_ctrl = of_iomap(np, of_property_match_string(np, "reg-names", "mbox1-ctrl"));
	of_node_put(np);
	if (!sspm_mbox || !sspm_mbox_ctrl)
		goto err;

	for (i = 0; i < SSPM_SPM_SLOTS; i++) {
		tag = readl(sspm_mbox + (SSPM_SPM_SLOT + i) * 4);
		if (tag != SSPM_SPM_TAG) {
			pr_warn("SSPM mailbox slot %u: 0x%08x, no SSPM commands\n",
				SSPM_SPM_SLOT + i, tag);
			goto err;
		}
	}
	pr_info("SSPM mailbox ready\n");
	return;

err:
	if (sspm_mbox)
		iounmap(sspm_mbox);
	if (sspm_mbox_ctrl)
		iounmap(sspm_mbox_ctrl);
	sspm_mbox = NULL;
	sspm_mbox_ctrl = NULL;
}

/* GIC SPI of the interrupt of a device tree node, following chained controllers */
static int mt6785_spm_node_spi(struct device_node *np, int depth)
{
	struct of_phandle_args args;
	int spi = -ENOENT;

	if (depth > 4 || of_irq_parse_one(np, 0, &args))
		return -ENOENT;

	if (args.np == gic_np || of_device_is_compatible(args.np, "mediatek,mt6577-sysirq")) {
		/* GIC binding: <type number flags>, type 0 is an SPI */
		if (args.args_count == 3 && args.args[0] == 0)
			spi = args.args[1];
	} else {
		spi = mt6785_spm_node_spi(args.np, depth + 1);
	}
	of_node_put(args.np);

	return spi;
}

/* GIC SPI that carries a Linux interrupt */
static int mt6785_spm_irq_spi(struct irq_data *d)
{
	struct device_node *np;

	while (d->parent_data)
		d = d->parent_data;

	if (d->domain == gic_domain)
		return d->hwirq >= 32 ? (int)d->hwirq - 32 : -ENOENT;

	/* chained controller: the interrupt of the controller's own node */
	np = d->domain ? irq_domain_get_of_node(d->domain) : NULL;
	if (!np)
		return -ENOENT;

	return mt6785_spm_node_spi(np, 0);
}

static u32 mt6785_spm_spi_events(int spi)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt6785_spm_wake_irqs); i++)
		if (mt6785_spm_wake_irqs[i].spi == spi)
			return mt6785_spm_wake_irqs[i].events;

	return 0;
}

static u32 mt6785_spm_wake_events(struct seq_file *s)
{
	struct irq_desc *desc;
	unsigned int irq;
	u32 events = 0;

	irq_lock_sparse();
	for_each_irq_desc(irq, desc) {
		struct irq_data *d = irq_desc_get_irq_data(desc);
		u32 ev;
		int spi;

		if (!irqd_is_wakeup_set(d))
			continue;

		spi = mt6785_spm_irq_spi(d);
		ev = spi >= 0 ? mt6785_spm_spi_events(spi) : 0;
		events |= ev;
		if (s)
			seq_printf(s, "irq %u hwirq %lu spi %d events 0x%08x\n",
				   irq, d->hwirq, spi, ev);
	}
	irq_unlock_sparse();

	return events;
}

/*
 * PCM timer ticks until the next alarm of the RTC behind the alarm timers, 0 without one. The RTC
 * counts whole seconds. The alarm is programmed with the seconds of its expiry and the MT6359
 * raises the interrupt at the end of that second, when the counter moves on; the time read here
 * lacks the fraction of the running second. Counting whole seconds from the time read to the
 * second after the alarm second ends the sleep never before the alarm interrupt and less than one
 * second after it. Counting to the expiry itself ended it up to a second early whenever the
 * RTC moved on between the alarm timers programming the alarm and this function: a wake-up
 * without an interrupt of any device, ahead of the alarm.
 */
static u64 mt6785_spm_rtc_alarm_ticks(void)
{
	struct rtc_device *rtc = alarmtimer_get_rtcdev();
	struct timerqueue_node *next;
	struct rtc_time tm;
	ktime_t expires = 0;
	s64 secs;

	if (!rtc)
		return 0;

	mutex_lock(&rtc->ops_lock);
	next = timerqueue_getnext(&rtc->timerqueue);
	if (next)
		expires = next->expires;
	mutex_unlock(&rtc->ops_lock);
	if (!expires || rtc_read_time(rtc, &tm))
		return 0;

	secs = ktime_divns(expires, NSEC_PER_SEC) + 1 - rtc_tm_to_time64(&tm);
	if (secs <= 0)
		return 1;

	return secs * PCM_32K_HZ;
}

static int mt6785_spm_begin(suspend_state_t state)
{
	if (mt6785_spm_fw_status() != SPM_FW_RUNNING) {
		pr_err("SPM firmware not running, no system suspend\n");
		return -ENODEV;
	}

	return 0;
}

static int mt6785_spm_prepare_late(void)
{
	struct arm_smccc_res res;
	u32 events;

	events = mt6785_spm_wake_events(NULL) | READ_ONCE(wake_extra);
	if (!events) {
		pr_err("no wake-up source for system suspend\n");
		return -EINVAL;
	}
	/*
	 * The PCM timer always ends the sleep: the PCM watchdog runs 30 s behind it
	 * and must not fire while the system sleeps.
	 */
	events |= fw_wake_src & ~WAKE_DEVICE_EVENTS;
	events |= WAKE_PCM_TIMER;
	if (pcm_wdt_test) {
		pr_emerg("pcm_wdt_test: no PCM timer wake-up, the PCM watchdog must reset\n");
		events &= ~WAKE_PCM_TIMER;
	}

	sleep_wake_src = events;
	rtc_alarm_ticks = mt6785_spm_rtc_alarm_ticks();
	arm_smccc_smc(MTK_SIP_SPM_PWR_CTRL_ARGS, SPM_PWR_CTRL_SUSPEND, PW_WAKE_SRC, events,
		      0, 0, 0, 0, &res);

	/* the PCM watchdog covers the way into the TF-A and the sleep itself */
	mt6785_spm_args(SPM_ARGS_PCM_WDT, 1, 30);

	return 0;
}

/* one SPM sleep of at most @timer PCM ticks; the result in last */
static int mt6785_spm_sleep(u32 timer, bool sspm_suspend)
{
	struct arm_smccc_res res;
	unsigned int i;
	u32 flags;
	int ret;

	flags = READ_ONCE(pcm_flags);
	if (!sspm_mbox)
		flags |= SPM_FLAG_DISABLE_SSPM_SRAM_SLEEP;
	else if (sspm_suspend)
		last.sspm_suspend = mt6785_spm_sspm_cmd(SSPM_CMD_SUSPEND);

	/* power domains left on by Linux stay on through the sleep */
	last.pwr_status = mt6785_spm_read(SPM_PWR_STATUS);
	last.pwr_status_2nd = mt6785_spm_read(SPM_PWR_STATUS_2ND);

	arm_smccc_smc(MTK_SIP_SPM_SUSPEND_ARGS, flags, READ_ONCE(pcm_flags1),
		      timer, READ_ONCE(resources), 0, 0, 0, &res);

	pm_pr_dbg("spm sleep %u: enter 0x%08x, flags 0x%08x 0x%08x, timer %u, wake 0x%08x, SSPM %d, PC_STA 0x%08x, SW_FLAG_0 0x%08x\n",
		  last.sleeps + 1, READ_ONCE(suspend_state), flags, READ_ONCE(pcm_flags1), timer,
		  sleep_wake_src, last.sspm_suspend, mt6785_spm_read(SPM_PC_STA),
		  mt6785_spm_read(SPM_SW_FLAG_0));

	if (last.sleeps) {
		u64 gap = arch_timer_read_counter() - last.woke_at;

		if (!last.gap_min || gap < last.gap_min)
			last.gap_min = gap;
	}

	ret = psci_cpu_suspend_enter(READ_ONCE(suspend_state));
	last.woke_at = arch_timer_read_counter();

	/* request state of the wake-up itself, before the SSPM runs again */
	last.reg13 = mt6785_spm_read(SPM_PCM_REG13_DATA);
	for (i = 0; i < ARRAY_SIZE(last.req_sta); i++)
		last.req_sta[i] = mt6785_spm_read(SPM_SRC_REQ_STA(i));

	last.events = mt6785_spm_read(SPM_SW_RSV_0);
	last.misc = mt6785_spm_read(SPM_SW_RSV_5);
	last.sleep_ticks = mt6785_spm_read(SPM_SW_RSV_6);
	last.off26m_ticks = mt6785_spm_read(SPM_SW_RSV_4);
	last.debug0 = mt6785_spm_read(SPM_PCM_WDT_LATCH_SPARE_0);
	last.debug1 = mt6785_spm_read(SPM_PCM_WDT_LATCH_SPARE_1);
	last.ret = ret;

	pm_pr_dbg("spm sleep %u: woke %d, events 0x%08x, %u ticks, 26 MHz off %u, debug 0x%08x 0x%08x, PC_STA 0x%08x\n",
		  last.sleeps + 1, ret, last.events, last.sleep_ticks, last.off26m_ticks,
		  last.debug0, last.debug1, mt6785_spm_read(SPM_PC_STA));

	return ret;
}

static int mt6785_spm_enter(suspend_state_t state)
{
	u32 period = clamp(READ_ONCE(wake_period), 1U, PCM_TIMER_MAX / PCM_32K_HZ) * PCM_32K_HZ;
	unsigned int test_ms = READ_ONCE(period_ms);
	u64 left = rtc_alarm_ticks;
	bool sspm_suspended = false;
	bool again;
	u32 timer;
	int ret;

	if (num_online_cpus() != 1)
		return -EBUSY;
	if (test_ms)
		period = clamp(test_ms, 1U, 1000U) * PCM_32K_HZ / MSEC_PER_SEC;

	last.asleep_ticks = 0;
	last.off26m_total = 0;
	last.sleeps = 0;
	last.rtc_alarm = false;
	last.wake_src = sleep_wake_src;
	last.gap_min = 0;

	for (;;) {
		timer = pcm_wdt_test ? PCM_32K_HZ : period;
		if (left && left < timer)
			timer = left;

		ret = mt6785_spm_sleep(timer, !sspm_suspended);
		sspm_suspended = !!sspm_mbox;
		last.asleep_ticks += last.sleep_ticks;
		last.off26m_total += last.off26m_ticks;
		last.sleeps++;
		last.valid = true;

		/* only the PCM timer: no device asked for the system */
		again = !ret && (last.events & sleep_wake_src & ~WAKE_SPM_CPU) == WAKE_PCM_TIMER;
		if (again && left) {
			if (left <= last.sleep_ticks + PCM_WAKE_SLACK) {
				last.rtc_alarm = true;
				again = false;
			} else {
				left -= last.sleep_ticks;
			}
		}

		if (sspm_suspended && (!again || READ_ONCE(loop_sspm))) {
			last.sspm_resume = mt6785_spm_sspm_cmd(SSPM_CMD_RESUME);
			sspm_suspended = false;
		}
		if (!again)
			break;
		if (READ_ONCE(loop_delay_us))
			udelay(READ_ONCE(loop_delay_us));
		if (pending_test && last.sleeps == 1) {
			pr_emerg("pending_test: interrupt %u pending before sleep 2: %d\n", pending_test,
				 irq_set_irqchip_state(pending_test, IRQCHIP_STATE_PENDING, true));
			WRITE_ONCE(pending_test, 0);
		}
	}

	/*
	 * The SoC is awake: from here the watchdog of the TOPRGU (restarted by
	 * mtk_wdt in syscore resume) covers the resume, so that a reset tells
	 * a hang in the SPM sleep (SPM request) from one after it.
	 */
	mt6785_spm_args(SPM_ARGS_PCM_WDT, 0, 0);

	return ret;
}

/*
 * The GIC is powered down in this sleep and does not latch edges. The SPM wakes the system for an
 * edge-triggered wake-up interrupt (modem watchdog, keypad), but the interrupt itself is lost:
 * mark it pending at the GIC, like a level interrupt that is still asserted.
 */
static void mt6785_spm_wake(void)
{
	struct irq_desc *desc;
	unsigned int irq;
	int spi;

	if (!last.valid)
		return;

	irq_lock_sparse();
	for_each_irq_desc(irq, desc) {
		struct irq_data *d = irq_desc_get_irq_data(desc);

		if (!irqd_is_wakeup_set(d) || !(irqd_get_trigger_type(d) & IRQ_TYPE_EDGE_BOTH))
			continue;

		spi = mt6785_spm_irq_spi(d);
		if (spi < 0 ||
		    !(mt6785_spm_spi_events(spi) & WAKE_EDGE_EVENTS & last.events & last.wake_src))
			continue;

		pr_info("wake-up by edge interrupt %u (SPI %d)\n", irq, spi);
		irq_set_irqchip_state(irq, IRQCHIP_STATE_PENDING, true);
	}
	irq_unlock_sparse();
}

static void mt6785_spm_finish(void)
{
	u64 ms, off;

	mt6785_spm_args(SPM_ARGS_PCM_WDT, 0, 0);

	if (!last.valid)
		return;
	last.valid = false;

	ms = div_u64(last.asleep_ticks * MSEC_PER_SEC, PCM_32K_HZ);
	off = last.asleep_ticks ? div64_u64(last.off26m_total * 100, last.asleep_ticks) : 0;
	pr_info("suspend %d, wake-up events 0x%08x (misc 0x%08x, enabled 0x%08x), asleep %llu ms in %u sleeps%s, 26 MHz off %llu%%\n",
		last.ret, last.events, last.misc, last.wake_src, ms, last.sleeps,
		last.rtc_alarm ? " up to the RTC alarm" : "", off);
	pr_info("debug 0x%08x 0x%08x, r13 0x%08x, requests 0x%08x 0x%08x 0x%08x 0x%08x 0x%08x, SSPM %d %d\n",
		last.debug0, last.debug1, last.reg13, last.req_sta[0], last.req_sta[1],
		last.req_sta[2], last.req_sta[3], last.req_sta[4], last.sspm_suspend,
		last.sspm_resume);
	pr_info("power status at entry 0x%08x 0x%08x\n", last.pwr_status, last.pwr_status_2nd);
	/*
	 * The sleep ended at the RTC alarm without the interrupt of the RTC: with the 26 MHz clock
	 * off the interrupt of the PMIC reaches the SoC late. Whoever asks what woke the system
	 * finds the RTC, as with the interrupt.
	 */
	if (last.rtc_alarm) {
		struct rtc_device *rtc = alarmtimer_get_rtcdev();

		if (rtc && rtc->dev.parent)
			pm_wakeup_event(rtc->dev.parent, 0);
	}
	if (last.gap_min)
		pm_pr_dbg("shortest wake-up to sleep %llu us\n",
			  div_u64(last.gap_min * USEC_PER_SEC, arch_timer_get_rate()));
}

static const struct platform_suspend_ops mt6785_spm_suspend_ops = {
	.valid = suspend_valid_only_mem,
	.begin = mt6785_spm_begin,
	.prepare_late = mt6785_spm_prepare_late,
	.enter = mt6785_spm_enter,
	.wake = mt6785_spm_wake,
	.finish = mt6785_spm_finish,
};

static int fw_status_show(struct seq_file *s, void *unused)
{
	seq_printf(s, "%lu\n", mt6785_spm_fw_status());
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(fw_status);

static int wake_sources_show(struct seq_file *s, void *unused)
{
	struct arm_smccc_res res;
	u32 events = mt6785_spm_wake_events(s);

	arm_smccc_smc(MTK_SIP_SPM_GET_PWR_CTRL_ARGS, SPM_PWR_CTRL_SUSPEND, PW_WAKE_SRC, 0,
		      0, 0, 0, 0, &res);
	seq_printf(s, "derived 0x%08x extra 0x%08x firmware default 0x%08x current 0x%08lx\n",
		   events, READ_ONCE(wake_extra), fw_wake_src, res.a0);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(wake_sources);

static int registers_show(struct seq_file *s, void *unused)
{
	static const struct {
		const char *name;
		unsigned int reg;
	} regs[] = {
		{ "PC_STA", SPM_PC_STA },
		{ "PWR_STATUS", SPM_PWR_STATUS },
		{ "PWR_STATUS_2ND", SPM_PWR_STATUS_2ND },
		{ "SW_FLAG_0", SPM_SW_FLAG_0 },
		{ "SRC_REQ", SPM_SRC_REQ },
		{ "SRC_REQ_STA_0", SPM_SRC_REQ_STA(0) },
		{ "SRC_REQ_STA_1", SPM_SRC_REQ_STA(1) },
		{ "SRC_REQ_STA_2", SPM_SRC_REQ_STA(2) },
		{ "SRC_REQ_STA_3", SPM_SRC_REQ_STA(3) },
		{ "SRC_REQ_STA_4", SPM_SRC_REQ_STA(4) },
		{ "PCM_REG13_DATA", SPM_PCM_REG13_DATA },
		{ "WAKEUP_STA", SPM_WAKEUP_STA },
		{ "DVFS_LEVEL", SPM_DVFS_LEVEL },
		{ "DVFS_STA", SPM_DVFS_STA },
		{ "SW_RSV_0", SPM_SW_RSV_0 },
		{ "SW_RSV_4", SPM_SW_RSV_4 },
		{ "SW_RSV_5", SPM_SW_RSV_5 },
		{ "SW_RSV_6", SPM_SW_RSV_6 },
		{ "WDT_LATCH_SPARE_0", SPM_PCM_WDT_LATCH_SPARE_0 },
		{ "WDT_LATCH_SPARE_1", SPM_PCM_WDT_LATCH_SPARE_1 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		seq_printf(s, "%-18s 0x%08x\n", regs[i].name, mt6785_spm_read(regs[i].reg));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(registers);

static int __init mt6785_spm_init(void)
{
	if (!of_machine_is_compatible("mediatek,mt6785"))
		return -ENODEV;

	spm_regmap = syscon_regmap_lookup_by_compatible("mediatek,mt6785-scpsys");
	if (IS_ERR(spm_regmap)) {
		pr_err("no SPM registers: %ld\n", PTR_ERR(spm_regmap));
		return PTR_ERR(spm_regmap);
	}

	gic_np = of_find_compatible_node(NULL, NULL, "arm,gic-v3");
	if (gic_np)
		gic_domain = irq_find_matching_fwnode(of_fwnode_handle(gic_np), DOMAIN_BUS_ANY);
	if (!gic_domain) {
		pr_err("no GIC interrupt domain\n");
		of_node_put(gic_np);
		return -ENODEV;
	}

	mt6785_spm_sspm_init();

	if (mtk_lisbon_spm_start())
		suspend_set_ops(&mt6785_spm_suspend_ops);
	else
		pr_warn("SPM firmware status %lu, keeping the PSCI system suspend\n",
			mt6785_spm_fw_status());

	spm_dir = debugfs_create_dir("mt6785-spm", NULL);
	debugfs_create_file("fw_status", 0444, spm_dir, NULL, &fw_status_fops);
	debugfs_create_file("wake_sources", 0444, spm_dir, NULL, &wake_sources_fops);
	debugfs_create_file("registers", 0444, spm_dir, NULL, &registers_fops);

	return 0;
}
late_initcall(mt6785_spm_init);

MODULE_DESCRIPTION("MT6785 system sleep through the SPM firmware");
MODULE_LICENSE("GPL");
