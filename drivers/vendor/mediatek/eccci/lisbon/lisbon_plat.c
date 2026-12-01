// SPDX-License-Identifier: GPL-2.0
/*
 * lisbon (Motorola Moto G60s, MT6785): platform layer of the ECCCI port.
 *
 * Every register, value and order below comes from the 4.14 vendor tree
 * (Motorola kernel-mtk f249d37c8e9f); the source is
 * named at each function. Nothing here is guessed: if a value is unknown,
 * the function only reads and reports.
 *
 * Resources (DT node "mediatek,mt6785-ccci"):
 *   reg ap-ccif, md-ccif, md-ccif4, sec-ao, md-boot
 *   clocks ccif-ap ... ccif4-md (vendor clock-names infra-ccif*), aes (the
 *   infracfg AES engine gate: the modem does not finish its boot handshake
 *   while it is gated)
 *   resets ccif0 (INFRA_RST3 bit 8)
 *   optional, data path (DPMAIF): reg dpmaif-ao-ul ... dpmaif-sram,
 *   interrupt dpmaif, clock dpmaif, resets dpmaif-ao, dpmaif-pd
 *   mediatek,infracfg / mediatek,infracfg-nao / mediatek,scpsys (syscon),
 *   mediatek,pwrap
 *   vmodem-supply, vsram-md-supply
 *
 * The MD1 power domain is switched here with the vendor sequence instead of
 * genpd: the lisbon power controller runs with mediatek,keep-boot-state,
 * which registers a domain that is on at boot (MD, left on by lk after the
 * BROM stage) as always-on, so genpd could never switch it off for the
 * power cycle the vendor start needs. The MD domain node stays disabled in
 * the DT, nothing else touches MD1_PWR_CON or EXT_BUCK_ISO; the bus
 * protection uses the write-1 SET/CLR registers only.
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/mfd/mt6359/registers.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/timekeeping.h>

#include "ccci_config.h"
#include "ccci_core.h"
#include "ccci_fsm.h"
#include "ccci_modem.h"
#include "modem_sys.h"
#include "md_sys1_platform.h"
#include "lisbon_plat.h"

#define TAG "lisbon"

/* ---- vendor register map (clk-mt6785-pg.c, spm_mtcmos_ctrl_md1) ---- */
#define SPM_PWR_STATUS			0x160
#define SPM_PWR_STATUS_2ND		0x164
#define SPM_MD1_PWR_CON			0x318
#define SPM_MD_EXT_BUCK_ISO_CON		0x3b0
#define PWR_RST_B			BIT(0)
#define PWR_ON				BIT(2)
#define MD1_PWR_STA_MASK		BIT(0)
#define MD_EXT_BUCK_ISO_MASK		(BIT(0) | BIT(1))

#define INFRA_TOPAXI_PROTECTEN_SET	0x2a0
#define INFRA_TOPAXI_PROTECTEN_CLR	0x2a4
#define INFRA_TOPAXI_PROTECTEN_STA1	0x228
#define INFRA_TOPAXI_PROTECTEN_1_SET	0x2a8
#define INFRA_TOPAXI_PROTECTEN_1_CLR	0x2ac
#define INFRA_TOPAXI_PROTECTEN_STA1_1	0x258
#define MD1_PROT_STEP1_0_MASK		BIT(7)
#define MD1_PROT_STEP2_0_MASK		(BIT(3) | BIT(4))
#define MD1_PROT_STEP2_1_MASK		BIT(6)

/*
 * DPMAIF bus protection (eccci/hif/dpmaif_reg.h, dpmaif_hw_reset()):
 * INFRA_TOPAXI_PROTECTEN_1 bit 4, ready in INFRA_TOPAXI_PROTECT_READY_STA1_1
 */
#define DPMAIF_SLEEP_PROTECT_CTRL	BIT(4)

/* INFRA_RST3 set/clear (eccci/mt6785/ccci_platform.c ccci_reset_ccif_hw) */
#define INFRA_RST3_SET			0x150
#define INFRA_RST3_CLR			0x154
#define INFRA_RST3_CCIF0		BIT(8)

/*
 * MD1_CFG (eccci/mt6785/modem_reg_base.h): 0x1020e300 / 0x1020e700, inside
 * INFRACFG_NAO (0x1020e000, syscon infracfg_nao in mt6785.dtsi)
 */
#define MD1_CFG_BOOT_STATS		0x300
#define MD1_BOOT_STATS_SELECT		0x700

/* MT6359 (pmic/mt6359/v1/pmic.c, clkbuf_v1/mt6785, mfd/mt6358-misc.c) */
#define MT6359_DCXO_CW12		0x7a8
#define XO_BB_LPM_EN_SEL		BIT(0)
#ifndef MT6359_RTC_SPAR0
#define MT6359_RTC_SPAR0		(0x580 + 0x38)
#endif
#define RTC_SPAR0_32K_LESS		BIT(6)
#define VSRAM_MD_UV			993750	/* vsram_md_vosel 0x4F */

#define POLL_US				10
#define POLL_TIMEOUT_US			(100 * USEC_PER_MSEC)

/* test switch: SRAM tail also in the MD view of CCIF0, see ccci_platform.c */
int lisbon_md_tail_both;
module_param_named(md_tail_both, lisbon_md_tail_both, int, 0644);
MODULE_PARM_DESC(md_tail_both, "write the CCIF SRAM smem tail to the MD view too (test, default 0)");

/* AUXADC override for the RPC answer, see lisbon_md_adc_probe() */
static bool dpmaif = true;
module_param(dpmaif, bool, 0444);
MODULE_PARM_DESC(dpmaif, "use the DPMAIF data path when the DT describes it (default on)");

static int adc_channel = -1;
module_param(adc_channel, int, 0444);
MODULE_PARM_DESC(adc_channel, "AUXADC channel reported to the modem (default: from DT io-channels)");
static int adc_value = -1;
module_param(adc_value, int, 0444);
MODULE_PARM_DESC(adc_value, "AUXADC value reported to the modem (default: read once at probe)");

static const char * const lisbon_clk_names[LISBON_CLK_NUM] = {
	[LISBON_CLK_CCIF_AP] = "ccif-ap",
	[LISBON_CLK_CCIF_MD] = "ccif-md",
	[LISBON_CLK_CCIF1_AP] = "ccif1-ap",
	[LISBON_CLK_CCIF1_MD] = "ccif1-md",
	[LISBON_CLK_CCIF2_AP] = "ccif2-ap",
	[LISBON_CLK_CCIF2_MD] = "ccif2-md",
	[LISBON_CLK_CCIF4_MD] = "ccif4-md",
	[LISBON_CLK_AES] = "aes",
};

struct lisbon_plat {
	struct device *dev;
	void __iomem *ap_ccif;
	void __iomem *md_ccif;
	void __iomem *md_ccif4;
	void __iomem *sec_ao;
	void __iomem *md_boot;
	struct clk *clks[LISBON_CLK_NUM];
	int clk_on[LISBON_CLK_NUM];
	struct regmap *infracfg;
	struct regmap *infracfg_nao;
	struct regmap *scpsys;
	struct regmap *pwrap;
	struct reset_control *ccif0_rst;
	/* DPMAIF, only with dpmaif=1 and the DT resources */
	bool dpmaif;
	struct lisbon_dpmaif_res dp;
	struct clk *dpmaif_clk;
	int dpmaif_clk_on;
	struct reset_control *dpmaif_ao_rst;
	struct reset_control *dpmaif_pd_rst;
	struct regulator *vmodem;
	struct regulator *vsram_md;
	int vmodem_uv;
	bool supplies_enabled;
	u32 brom[4];
	bool brom_read;
	u32 boot_stat[2];
	bool boot_stat_read;
	bool xtal_32k_less;	/* RTC_SPAR0 bit 6, read once at probe */
	int mtcmos_err;
};

static struct lisbon_plat lp;

/* ------------------------------------------------------------------------ */
/* diagnostics: event ring, counters, last error (debugfs lisbon-modem/)    */
/* ------------------------------------------------------------------------ */

#define DIAG_EVENTS	256
#define DIAG_LEN	112
#define DIAG_RPC_OPS	16

struct lisbon_diag_ev {
	u64 ns;
	char text[DIAG_LEN];
};

static struct {
	spinlock_t lock;
	struct lisbon_diag_ev ev[DIAG_EVENTS];
	unsigned int head;
	unsigned int count;
	char last_error[DIAG_LEN];
	u64 last_error_ns;
	atomic_t ccif_irq;
	atomic_t ccif_empty;
	u32 last_rchnum;
	u64 hs_ns[3];		/* start, HS1, HS2 */
	u32 rpc_op[DIAG_RPC_OPS];
	u32 rpc_cnt[DIAG_RPC_OPS];
	u32 rpc_other;
	struct dentry *dir;
} diag = {
	.lock = __SPIN_LOCK_UNLOCKED(diag.lock),
};

static void diag_put(const char *fmt, va_list args, bool error)
{
	unsigned long flags;
	struct lisbon_diag_ev *e;

	spin_lock_irqsave(&diag.lock, flags);
	e = &diag.ev[diag.head];
	e->ns = ktime_get_boottime_ns();
	vsnprintf(e->text, sizeof(e->text), fmt, args);
	if (error) {
		strscpy(diag.last_error, e->text, sizeof(diag.last_error));
		diag.last_error_ns = e->ns;
	}
	diag.head = (diag.head + 1) % DIAG_EVENTS;
	if (diag.count < DIAG_EVENTS)
		diag.count++;
	spin_unlock_irqrestore(&diag.lock, flags);
}

void lisbon_diag_event(const char *fmt, ...)
{
	va_list args;

	va_start(args, fmt);
	diag_put(fmt, args, false);
	va_end(args);
}

void lisbon_diag_set_error(const char *fmt, ...)
{
	va_list args;

	va_start(args, fmt);
	diag_put(fmt, args, true);
	va_end(args);
}

void lisbon_diag_count_ccif_irq(u32 rchnum)
{
	atomic_inc(&diag.ccif_irq);
	if (!rchnum)
		atomic_inc(&diag.ccif_empty);
	WRITE_ONCE(diag.last_rchnum, rchnum);
}

void lisbon_diag_count_rpc(u32 op)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&diag.lock, flags);
	for (i = 0; i < DIAG_RPC_OPS; i++) {
		if (diag.rpc_cnt[i] && diag.rpc_op[i] == op) {
			diag.rpc_cnt[i]++;
			goto out;
		}
		if (!diag.rpc_cnt[i]) {
			diag.rpc_op[i] = op;
			diag.rpc_cnt[i] = 1;
			goto out;
		}
	}
	diag.rpc_other++;
out:
	spin_unlock_irqrestore(&diag.lock, flags);
}

/* stage 0: start command, 1: HS1 received, 2: HS2/READY */
void lisbon_diag_hs(int stage)
{
	if (stage < 0 || stage > 2)
		return;
	if (stage == 0) {
		diag.hs_ns[1] = 0;
		diag.hs_ns[2] = 0;
		lisbon_diag_pkt_reset();
		lisbon_ccif_rings_snapshot_clear();
	}
	diag.hs_ns[stage] = ktime_get_boottime_ns();
	lisbon_diag_event("handshake stage %d (%s)", stage,
		stage == 0 ? "start" : stage == 1 ? "HS1 received" :
		"HS2 received, READY");
}

static const char *md_state_name(int s)
{
	switch (s) {
	case INVALID: return "INVALID";
	case GATED: return "GATED";
	case BOOT_WAITING_FOR_HS1: return "BOOT_WAITING_FOR_HS1";
	case BOOT_WAITING_FOR_HS2: return "BOOT_WAITING_FOR_HS2";
	case READY: return "READY";
	case EXCEPTION: return "EXCEPTION";
	case RESET: return "RESET";
	case WAITING_TO_STOP: return "WAITING_TO_STOP";
	default: return "?";
	}
}

static u32 rd(struct regmap *map, u32 reg)
{
	u32 val = 0xdeadbeef;

	if (map)
		regmap_read(map, reg, &val);
	return val;
}

static void show_ms(struct seq_file *m, const char *name, int stage)
{
	if (!diag.hs_ns[stage] || !diag.hs_ns[0])
		seq_printf(m, "  %-4s -\n", name);
	else
		seq_printf(m, "  %-4s +%llu ms after start\n", name,
			   (diag.hs_ns[stage] - diag.hs_ns[0]) / NSEC_PER_MSEC);
}

static void pmic_md_vosel(u32 *rg, u32 *da, u32 *sram);

static int status_show(struct seq_file *m, void *v)
{
	struct ccci_modem *md = ccci_md_get_modem_by_id(MD_SYS1);
	char *buf;
	int i, st;

	seq_puts(m, "lisbon-modem (eccci, MT6785)\n");
	seq_printf(m, "probe: %s\n", lp.dev ? "ok" : "not probed");

	buf = kzalloc(1024, GFP_KERNEL);
	if (buf) {
		get_lk_load_md_info(buf, 1024);
		seq_printf(m, "lk handover:\n%s", buf);
		kfree(buf);
	}
	seq_printf(m, "modem enabled (lk tags): %u, md type from lk: %d\n",
		   get_modem_is_enabled(MD_SYS1), get_md_img_type(MD_SYS1));

	st = ccci_fsm_get_md_state(MD_SYS1);
	seq_printf(m, "fsm md_state: %d %s\n", st, md_state_name(st));
	seq_puts(m, "handshake:\n");
	show_ms(m, "HS1", 1);
	show_ms(m, "HS2", 2);

	seq_printf(m, "md1 mtcmos: %s, last sequence error %d\n",
		   lisbon_md_powered() ? "on" : "off", lp.mtcmos_err);
	seq_printf(m, "  PWR_STATUS 0x%08x 2ND 0x%08x MD1_PWR_CON 0x%08x EXT_BUCK_ISO 0x%08x\n",
		   rd(lp.scpsys, SPM_PWR_STATUS), rd(lp.scpsys, SPM_PWR_STATUS_2ND),
		   rd(lp.scpsys, SPM_MD1_PWR_CON), rd(lp.scpsys, SPM_MD_EXT_BUCK_ISO_CON));
	seq_printf(m, "  INFRA MD_SRCCLKENA 0x%08x PROTECTEN_STA1 0x%08x PROTECTEN_STA1_1 0x%08x\n",
		   rd(lp.infracfg, 0xf0c), rd(lp.infracfg, INFRA_TOPAXI_PROTECTEN_STA1),
		   rd(lp.infracfg, INFRA_TOPAXI_PROTECTEN_STA1_1));
	seq_printf(m, "  PMIC DCXO_CW12 0x%04x RTC_SPAR0 0x%04x (32k-less flag %d)\n",
		   rd(lp.pwrap, MT6359_DCXO_CW12), rd(lp.pwrap, MT6359_RTC_SPAR0),
		   crystal_exist_status());
	if (lp.brom_read)
		seq_printf(m, "  BROM pass flags %x %x %x %x\n", lp.brom[0],
			   lp.brom[1], lp.brom[2], lp.brom[3]);
	if (lp.boot_stat_read)
		seq_printf(m, "  last md_boot_stats 0x%08x 0x%08x\n",
			   lp.boot_stat[0], lp.boot_stat[1]);

	seq_puts(m, "supplies (mV, so that the identifier mask leaves them readable):\n");
	if (lp.vmodem) {
		int v = regulator_get_voltage(lp.vmodem);
		u32 rg, da, sram;

		seq_printf(m, "  vmodem %d.%03d mV enabled %d (lk value %d.%03d mV)\n",
			   v / 1000, abs(v % 1000),
			   regulator_is_enabled(lp.vmodem), lp.vmodem_uv / 1000,
			   abs(lp.vmodem_uv % 1000));
		pmic_md_vosel(&rg, &da, &sram);
		seq_printf(m, "  selectors: VMODEM RG 0x%02x DA 0x%02x, VSRAM_MD 0x%02x\n",
			   rg, da, sram);
	}
	if (lp.vsram_md) {
		int v = regulator_get_voltage(lp.vsram_md);

		seq_printf(m, "  vsram_md %d.%03d mV enabled %d\n", v / 1000,
			   abs(v % 1000), regulator_is_enabled(lp.vsram_md));
	}
	seq_puts(m, "clocks (enable count by this driver):\n");
	for (i = 0; i < LISBON_CLK_NUM; i++)
		seq_printf(m, "  %-9s %s %d\n", lisbon_clk_names[i],
			   lp.clks[i] ? "ok" : "missing", lp.clk_on[i]);

	if (lp.dpmaif) {
		seq_printf(m, "dpmaif: irq %d, gate %d, INFRA DPMAIF_CTRL 0x%08x\n",
			   lp.dp.irq, lp.dpmaif_clk_on, rd(lp.infracfg, 0xc00));
		lisbon_dpmaif_show(m);
	} else {
		seq_puts(m, "dpmaif: off (no DT resources or dpmaif=0)\n");
	}
	seq_printf(m, "ccif: irq %d, empty irq %d, last RCHNUM 0x%08x\n",
		   atomic_read(&diag.ccif_irq), atomic_read(&diag.ccif_empty),
		   READ_ONCE(diag.last_rchnum));
	if (devapc_check_flag == 1 && lp.ap_ccif && lp.md_ccif) {
		seq_puts(m, "  sram AP view +0x100:");
		for (i = 0; i < 18; i++)
			seq_printf(m, " %08x", readl(lp.ap_ccif + 0x100 + 4 * i));
		/* MD view of CCIF0 only while MD1 is powered */
		if (lisbon_md_powered()) {
			seq_puts(m, "\n  sram MD view +0x100:");
			for (i = 0; i < 18; i++)
				seq_printf(m, " %08x",
					   readl(lp.md_ccif + 0x100 + 4 * i));
		}
		seq_puts(m, "\n  tail AP view:");
		for (i = 125; i < 128; i++)
			seq_printf(m, " %08x", readl(lp.ap_ccif + 0x100 + 4 * i));
		seq_puts(m, "\n");
	} else {
		seq_puts(m, "  sram: CCIF clocks off, not read\n");
	}

	seq_puts(m, "rpc requests (op: count):");
	for (i = 0; i < DIAG_RPC_OPS && diag.rpc_cnt[i]; i++)
		seq_printf(m, " 0x%x:%u", diag.rpc_op[i], diag.rpc_cnt[i]);
	seq_printf(m, " other:%u\n", diag.rpc_other);

	seq_printf(m, "md_attr_node: %s, gpio usage: %s, sim1 eint: %s\n",
		   lisbon_md_attr_node() ? "found" : "missing",
		   lisbon_md_gpio_usage_node() ? "found" : "missing",
		   lisbon_md_eint_node("MD1_SIM1_HOT_PLUG_EINT") ? "found" : "missing");
	if (diag.last_error_ns)
		seq_printf(m, "last error [%llu.%03llu]: %s\n",
			   diag.last_error_ns / NSEC_PER_SEC,
			   (diag.last_error_ns % NSEC_PER_SEC) / NSEC_PER_MSEC,
			   diag.last_error);
	else
		seq_puts(m, "last error: none\n");
	seq_printf(m, "md_tail_both %d, md pointer %s\n", lisbon_md_tail_both,
		   md ? "set" : "NULL");
	lisbon_wwan_show(m);
	lisbon_tty_show(m);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(status);

static int events_show(struct seq_file *m, void *v)
{
	unsigned int i, idx, n;
	unsigned long flags;
	struct lisbon_diag_ev *copy;

	copy = kcalloc(DIAG_EVENTS, sizeof(*copy), GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	spin_lock_irqsave(&diag.lock, flags);
	n = diag.count;
	idx = (diag.head + DIAG_EVENTS - n) % DIAG_EVENTS;
	for (i = 0; i < n; i++)
		copy[i] = diag.ev[(idx + i) % DIAG_EVENTS];
	spin_unlock_irqrestore(&diag.lock, flags);
	for (i = 0; i < n; i++)
		seq_printf(m, "[%5llu.%03llu] %s\n", copy[i].ns / NSEC_PER_SEC,
			   (copy[i].ns % NSEC_PER_SEC) / NSEC_PER_MSEC,
			   copy[i].text);
	kfree(copy);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(events);

int lisbon_diag_init(void)
{
	diag.dir = debugfs_create_dir("lisbon-modem", NULL);
	debugfs_create_file("status", 0444, diag.dir, NULL, &status_fops);
	debugfs_create_file("events", 0444, diag.dir, NULL, &events_fops);
	lisbon_trace_init(diag.dir);
	lisbon_swtp_debugfs(diag.dir);
	return 0;
}

/* ------------------------------------------------------------------------ */
/* resources                                                                */
/* ------------------------------------------------------------------------ */

struct device *lisbon_plat_dev(void)
{
	return lp.dev;
}

void __iomem *lisbon_plat_ap_ccif(void)
{
	return lp.ap_ccif;
}

void __iomem *lisbon_plat_md_ccif(void)
{
	return lp.md_ccif;
}

void __iomem *lisbon_plat_md_ccif4(void)
{
	return lp.md_ccif4;
}

static struct regmap *pwrap_regmap(struct device_node *np)
{
	struct device_node *wrap = of_parse_phandle(np, "mediatek,pwrap", 0);
	struct platform_device *pdev;
	struct regmap *map;

	if (!wrap)
		return ERR_PTR(-ENODEV);
	pdev = of_find_device_by_node(wrap);
	of_node_put(wrap);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	map = dev_get_regmap(&pdev->dev, NULL);
	put_device(&pdev->dev);
	return map ? map : ERR_PTR(-EPROBE_DEFER);
}

/*
 * DPMAIF register windows as in the vendor node "mediatek,dpmaif"
 * (mt6785.dts): AO_UL, AO_DL, PD_UL, PD_DL, PD_MISC, PD_MD_MISC, SRAM. The
 * vendor maps 0x1000 from each start, which overlaps; the lisbon node gives
 * each window only the size the register map uses (dpmaif_reg.h).
 */
static const char * const lisbon_dpmaif_reg_names[] = {
	"dpmaif-ao-ul", "dpmaif-ao-dl", "dpmaif-pd-ul", "dpmaif-pd-dl",
	"dpmaif-pd-misc", "dpmaif-pd-md-misc", "dpmaif-sram",
};

static int lisbon_plat_probe_dpmaif(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem **base[] = {
		&lp.dp.ao_ul, &lp.dp.ao_dl, &lp.dp.pd_ul, &lp.dp.pd_dl,
		&lp.dp.pd_misc, &lp.dp.pd_md_misc, &lp.dp.sram,
	};
	int i;

	if (!dpmaif) {
		dev_info(dev, "DPMAIF off (module parameter dpmaif=0)\n");
		return 0;
	}
	if (!platform_get_resource_byname(pdev, IORESOURCE_MEM,
					  lisbon_dpmaif_reg_names[0])) {
		dev_info(dev, "no DPMAIF in the DT, control path only\n");
		return 0;
	}

	BUILD_BUG_ON(ARRAY_SIZE(base) != ARRAY_SIZE(lisbon_dpmaif_reg_names));
	for (i = 0; i < ARRAY_SIZE(base); i++) {
		*base[i] = devm_platform_ioremap_resource_byname(pdev,
						lisbon_dpmaif_reg_names[i]);
		if (IS_ERR(*base[i]))
			return dev_err_probe(dev, PTR_ERR(*base[i]), "%s\n",
					     lisbon_dpmaif_reg_names[i]);
	}
	lp.dp.irq = platform_get_irq_byname(pdev, "dpmaif");
	if (lp.dp.irq < 0)
		return dev_err_probe(dev, lp.dp.irq, "dpmaif interrupt\n");
	lp.dpmaif_clk = devm_clk_get(dev, "dpmaif");
	if (IS_ERR(lp.dpmaif_clk))
		return dev_err_probe(dev, PTR_ERR(lp.dpmaif_clk),
				     "dpmaif clock\n");
	lp.dpmaif_ao_rst = devm_reset_control_get_exclusive(dev, "dpmaif-ao");
	if (IS_ERR(lp.dpmaif_ao_rst))
		return dev_err_probe(dev, PTR_ERR(lp.dpmaif_ao_rst),
				     "dpmaif-ao reset\n");
	lp.dpmaif_pd_rst = devm_reset_control_get_exclusive(dev, "dpmaif-pd");
	if (IS_ERR(lp.dpmaif_pd_rst))
		return dev_err_probe(dev, PTR_ERR(lp.dpmaif_pd_rst),
				     "dpmaif-pd reset\n");
	lp.dpmaif = true;
	dev_info(dev, "DPMAIF data path, irq %d\n", lp.dp.irq);
	return 0;
}

bool lisbon_dpmaif_present(void)
{
	return lp.dpmaif;
}

int lisbon_dpmaif_res(struct lisbon_dpmaif_res *res)
{
	if (!lp.dpmaif)
		return -ENODEV;
	*res = lp.dp;
	return 0;
}

/* DPMAIF interrupt, 0 without the data path */
int lisbon_dpmaif_irq(void)
{
	return lp.dpmaif && lp.dp.irq > 0 ? lp.dp.irq : 0;
}

/* vendor clk_table index 1 "infra-dpmaif-clk" (ccci_set_clk_by_id) */
int lisbon_dpmaif_clk(bool on)
{
	int ret = 0;

	if (!lp.dpmaif)
		return -ENODEV;
	if (on) {
		ret = clk_prepare_enable(lp.dpmaif_clk);
		if (!ret)
			lp.dpmaif_clk_on++;
	} else if (lp.dpmaif_clk_on > 0) {
		clk_disable_unprepare(lp.dpmaif_clk);
		lp.dpmaif_clk_on--;
	}
	return ret;
}

/*
 * eccci/hif/ccci_hif_dpmaif.c dpmaif_hw_reset() (MT6785 branch): bus
 * protection on, AO domain reset (INFRA_RST2 0x140/0x144 bit 6), PD domain
 * reset (INFRA_RST3 0x150/0x154 bit 2), bus protection off. The vendor
 * polls the ready bit 1000 x 1 us and goes on after a timeout.
 */
void lisbon_dpmaif_hw_reset(void)
{
	u32 sta = 0;
	int ret;

	if (!lp.dpmaif)
		return;
	regmap_write(lp.infracfg, INFRA_TOPAXI_PROTECTEN_1_SET,
		     DPMAIF_SLEEP_PROTECT_CTRL);
	ret = regmap_read_poll_timeout(lp.infracfg,
				       INFRA_TOPAXI_PROTECTEN_STA1_1, sta,
				       sta & DPMAIF_SLEEP_PROTECT_CTRL, 1, 1000);
	if (ret)
		lisbon_diag_event("dpmaif reset: bus protect no ack (0x%x)", sta);

	reset_control_assert(lp.dpmaif_ao_rst);
	reset_control_deassert(lp.dpmaif_ao_rst);
	reset_control_assert(lp.dpmaif_pd_rst);
	reset_control_deassert(lp.dpmaif_pd_rst);

	regmap_write(lp.infracfg, INFRA_TOPAXI_PROTECTEN_1_CLR,
		     DPMAIF_SLEEP_PROTECT_CTRL);
}

/* a failed probe frees the devm resources: forget them for debugfs/status */
static void lisbon_plat_release(void *data)
{
	memset(&lp, 0, sizeof(lp));
}

int lisbon_plat_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	int i, ret;

	if (lp.dev)
		return 0;
	ret = devm_add_action(dev, lisbon_plat_release, NULL);
	if (ret)
		return ret;

	lp.ap_ccif = devm_platform_ioremap_resource_byname(pdev, "ap-ccif");
	if (IS_ERR(lp.ap_ccif))
		return dev_err_probe(dev, PTR_ERR(lp.ap_ccif), "ap-ccif\n");
	lp.md_ccif = devm_platform_ioremap_resource_byname(pdev, "md-ccif");
	if (IS_ERR(lp.md_ccif))
		return dev_err_probe(dev, PTR_ERR(lp.md_ccif), "md-ccif\n");
	lp.md_ccif4 = devm_platform_ioremap_resource_byname(pdev, "md-ccif4");
	if (IS_ERR(lp.md_ccif4))
		return dev_err_probe(dev, PTR_ERR(lp.md_ccif4), "md-ccif4\n");
	lp.sec_ao = devm_platform_ioremap_resource_byname(pdev, "sec-ao");
	if (IS_ERR(lp.sec_ao))
		return dev_err_probe(dev, PTR_ERR(lp.sec_ao), "sec-ao\n");
	lp.md_boot = devm_platform_ioremap_resource_byname(pdev, "md-boot");
	if (IS_ERR(lp.md_boot))
		return dev_err_probe(dev, PTR_ERR(lp.md_boot), "md-boot\n");

	for (i = 0; i < LISBON_CLK_NUM; i++) {
		lp.clks[i] = devm_clk_get(dev, lisbon_clk_names[i]);
		if (IS_ERR(lp.clks[i]))
			return dev_err_probe(dev, PTR_ERR(lp.clks[i]),
					     "clock %s\n", lisbon_clk_names[i]);
	}

	lp.infracfg = syscon_regmap_lookup_by_phandle(np, "mediatek,infracfg");
	if (IS_ERR(lp.infracfg))
		return dev_err_probe(dev, PTR_ERR(lp.infracfg), "infracfg\n");
	lp.infracfg_nao = syscon_regmap_lookup_by_phandle(np,
							  "mediatek,infracfg-nao");
	if (IS_ERR(lp.infracfg_nao))
		return dev_err_probe(dev, PTR_ERR(lp.infracfg_nao),
				     "infracfg-nao\n");
	lp.scpsys = syscon_regmap_lookup_by_phandle(np, "mediatek,scpsys");
	if (IS_ERR(lp.scpsys))
		return dev_err_probe(dev, PTR_ERR(lp.scpsys), "scpsys\n");
	lp.pwrap = pwrap_regmap(np);
	if (IS_ERR(lp.pwrap))
		return dev_err_probe(dev, PTR_ERR(lp.pwrap), "pwrap regmap\n");
	/*
	 * crystal_exist_status() is called from ccci_md_prepare_runtime_data()
	 * under the FSM event spinlock; a pwrap read sleeps. The flag is set by
	 * the bootloader and does not change, so read it here once.
	 */
	{
		u32 val = 0;

		if (!regmap_read(lp.pwrap, MT6359_RTC_SPAR0, &val))
			lp.xtal_32k_less = val & RTC_SPAR0_32K_LESS;
	}

	lp.ccif0_rst = devm_reset_control_get_exclusive(dev, "ccif0");
	if (IS_ERR(lp.ccif0_rst))
		return dev_err_probe(dev, PTR_ERR(lp.ccif0_rst), "ccif0 reset\n");

	ret = lisbon_plat_probe_dpmaif(pdev);
	if (ret)
		return ret;

	lp.vmodem = devm_regulator_get(dev, "vmodem");
	if (IS_ERR(lp.vmodem))
		return dev_err_probe(dev, PTR_ERR(lp.vmodem), "vmodem\n");
	lp.vsram_md = devm_regulator_get(dev, "vsram-md");
	if (IS_ERR(lp.vsram_md))
		return dev_err_probe(dev, PTR_ERR(lp.vsram_md), "vsram-md\n");

	/*
	 * vendor pmic/mt6359/v1/pmic.c record_md_vosel(): the VMODEM setting
	 * lk left is recorded once and restored at every MD power on.
	 */
	lp.vmodem_uv = regulator_get_voltage(lp.vmodem);
	ret = regulator_get_voltage(lp.vsram_md);
	dev_info(dev, "vmodem %d uV (en %d), vsram_md %d uV (en %d), md1 %s\n",
		 lp.vmodem_uv, regulator_is_enabled(lp.vmodem), ret,
		 regulator_is_enabled(lp.vsram_md),
		 lisbon_md_powered() ? "on" : "off");
	lisbon_diag_event("probe: vmodem %d uV, vsram_md %d uV, md1 %s, PWR_CON 0x%x",
		lp.vmodem_uv, ret, lisbon_md_powered() ? "on" : "off",
		rd(lp.scpsys, SPM_MD1_PWR_CON));

	lp.dev = dev;
	return 0;
}

bool lisbon_clk_present(enum lisbon_md_clk idx)
{
	return idx < LISBON_CLK_NUM && lp.clks[idx];
}

int lisbon_clk_enable(enum lisbon_md_clk idx)
{
	int ret;

	if (!lisbon_clk_present(idx))
		return -ENODEV;
	ret = clk_prepare_enable(lp.clks[idx]);
	if (!ret)
		lp.clk_on[idx]++;
	return ret;
}

void lisbon_clk_disable(enum lisbon_md_clk idx)
{
	if (!lisbon_clk_present(idx) || lp.clk_on[idx] <= 0)
		return;
	clk_disable_unprepare(lp.clks[idx]);
	lp.clk_on[idx]--;
}

u32 lisbon_infra_read(u32 offset)
{
	return rd(lp.infracfg, offset);
}

void lisbon_infra_write(u32 offset, u32 val)
{
	if (lp.infracfg)
		regmap_write(lp.infracfg, offset, val);
}

void lisbon_infra_update(u32 offset, u32 mask, u32 val)
{
	if (lp.infracfg)
		regmap_update_bits(lp.infracfg, offset, mask, val);
}

/* eccci/mt6785/ccci_platform.c: set and clear INFRA_RST3 bit 8 */
int lisbon_ccif0_reset(void)
{
	if (!lp.ccif0_rst)
		return -ENODEV;
	return reset_control_reset(lp.ccif0_rst);
}

/* ------------------------------------------------------------------------ */
/* MD1 MTCMOS: clk-mt6785-pg.c spm_mtcmos_ctrl_md1()                       */
/* ------------------------------------------------------------------------ */

bool lisbon_md_powered(void)
{
	u32 sta = 0;

	if (!lp.scpsys || regmap_read(lp.scpsys, SPM_PWR_STATUS, &sta))
		return false;
	return sta & MD1_PWR_STA_MASK;
}

static int prot_set_wait(u32 set_reg, u32 sta_reg, u32 mask, const char *step)
{
	u32 sta;
	int ret;

	regmap_write(lp.infracfg, set_reg, mask);
	ret = regmap_read_poll_timeout(lp.infracfg, sta_reg, sta,
				       (sta & mask) == mask, POLL_US,
				       POLL_TIMEOUT_US);
	if (ret)
		lisbon_diag_set_error("md1 off: bus protect %s no ack (sta 0x%x)",
				      step, sta);
	return ret;
}

int lisbon_md_mtcmos_off(void)
{
	u32 sta;
	int ret;

	if (!lp.scpsys || !lp.infracfg)
		return -ENODEV;
	if (!lisbon_md_powered()) {
		lisbon_diag_event("md1 off: already off, PWR_CON 0x%x",
				  rd(lp.scpsys, SPM_MD1_PWR_CON));
		return 0;
	}
	/* Set bus protect - step1 : 0, step2 : 0, step2 : 1 */
	ret = prot_set_wait(INFRA_TOPAXI_PROTECTEN_SET,
			    INFRA_TOPAXI_PROTECTEN_STA1,
			    MD1_PROT_STEP1_0_MASK, "step1_0");
	if (!ret)
		ret = prot_set_wait(INFRA_TOPAXI_PROTECTEN_SET,
				    INFRA_TOPAXI_PROTECTEN_STA1,
				    MD1_PROT_STEP2_0_MASK, "step2_0");
	if (!ret)
		ret = prot_set_wait(INFRA_TOPAXI_PROTECTEN_1_SET,
				    INFRA_TOPAXI_PROTECTEN_STA1_1,
				    MD1_PROT_STEP2_1_MASK, "step2_1");
	if (ret)
		goto out;
	/* Set PWR_ON = 0, wait until MD1_PWR_STA_MASK = 0 */
	regmap_clear_bits(lp.scpsys, SPM_MD1_PWR_CON, PWR_ON);
	ret = regmap_read_poll_timeout(lp.scpsys, SPM_PWR_STATUS, sta,
				       !(sta & MD1_PWR_STA_MASK), POLL_US,
				       POLL_TIMEOUT_US);
	if (ret) {
		lisbon_diag_set_error("md1 off: PWR_STATUS still on (0x%x)", sta);
		goto out;
	}
	/* MD_EXT_BUCK_ISO_CON[0]=1, [1]=1, then PWR_RST_B = 0 */
	regmap_set_bits(lp.scpsys, SPM_MD_EXT_BUCK_ISO_CON, BIT(0));
	regmap_set_bits(lp.scpsys, SPM_MD_EXT_BUCK_ISO_CON, BIT(1));
	regmap_clear_bits(lp.scpsys, SPM_MD1_PWR_CON, PWR_RST_B);
out:
	lp.mtcmos_err = ret;
	lisbon_diag_event("md1 off: %d, PWR_CON 0x%x PWR_STATUS 0x%x ISO 0x%x",
			  ret, rd(lp.scpsys, SPM_MD1_PWR_CON),
			  rd(lp.scpsys, SPM_PWR_STATUS),
			  rd(lp.scpsys, SPM_MD_EXT_BUCK_ISO_CON));
	return ret;
}

int lisbon_md_mtcmos_on(void)
{
	u32 sta;
	int ret;

	if (!lp.scpsys || !lp.infracfg)
		return -ENODEV;
	/* MD_EXT_BUCK_ISO_CON[0]=0, [1]=0 */
	regmap_clear_bits(lp.scpsys, SPM_MD_EXT_BUCK_ISO_CON, BIT(0));
	regmap_clear_bits(lp.scpsys, SPM_MD_EXT_BUCK_ISO_CON, BIT(1));
	/* Set PWR_RST_B = 1, PWR_ON = 1, wait until MD1_PWR_STA_MASK = 1 */
	regmap_set_bits(lp.scpsys, SPM_MD1_PWR_CON, PWR_RST_B);
	regmap_set_bits(lp.scpsys, SPM_MD1_PWR_CON, PWR_ON);
	ret = regmap_read_poll_timeout(lp.scpsys, SPM_PWR_STATUS, sta,
				       (sta & MD1_PWR_STA_MASK) == MD1_PWR_STA_MASK,
				       POLL_US, POLL_TIMEOUT_US);
	if (ret)
		lisbon_diag_set_error("md1 on: no PWR_STATUS ack (0x%x)", sta);
	/*
	 * Release bus protect - step2 : 0, step2 : 1, step1 : 0. The vendor
	 * does not poll the status here (IGNORE_MTCMOS_CHECK block empty).
	 * On a missing power ack the protection stays set: no bus access to
	 * an unpowered MD.
	 */
	if (!ret) {
		regmap_write(lp.infracfg, INFRA_TOPAXI_PROTECTEN_CLR,
			     MD1_PROT_STEP2_0_MASK);
		regmap_write(lp.infracfg, INFRA_TOPAXI_PROTECTEN_1_CLR,
			     MD1_PROT_STEP2_1_MASK);
		regmap_write(lp.infracfg, INFRA_TOPAXI_PROTECTEN_CLR,
			     MD1_PROT_STEP1_0_MASK);
	}
	lp.mtcmos_err = ret;
	lisbon_diag_event("md1 on: %d, PWR_CON 0x%x PWR_STATUS 0x%x ISO 0x%x",
			  ret, rd(lp.scpsys, SPM_MD1_PWR_CON),
			  rd(lp.scpsys, SPM_PWR_STATUS),
			  rd(lp.scpsys, SPM_MD_EXT_BUCK_ISO_CON));
	return ret;
}

/* ------------------------------------------------------------------------ */
/* PMIC                                                                     */
/* ------------------------------------------------------------------------ */

/*
 * pmic/mt6359/v1/pmic.c vmd1_pmic_setting_on(): VMODEM back to the value
 * recorded at boot (lk), VSRAM_MD = 0x4F (993750 uV). The vendor writes the
 * VOSEL registers; here the regulator framework does it within the DT
 * constraints. The supplies are also enabled once (a no-op when lk left
 * them on, which keeps them away from regulator_late_cleanup) and are never
 * switched off by this driver; the vendor does not switch them either
 * (vmd1_pmic_setting_off() is empty).
 */
/* raw selectors (mainline mt6359/registers.h): VMODEM RG (set) and DA (actual), VSRAM_MD RG */
static void pmic_md_vosel(u32 *rg, u32 *da, u32 *sram)
{
	*rg = rd(lp.pwrap, MT6359_RG_BUCK_VMODEM_VOSEL_ADDR) & MT6359_RG_BUCK_VMODEM_VOSEL_MASK;
	*da = rd(lp.pwrap, MT6359_DA_VMODEM_VOSEL_ADDR) & MT6359_DA_VMODEM_VOSEL_MASK;
	*sram = rd(lp.pwrap, MT6359_RG_LDO_VSRAM_MD_VOSEL_ADDR) & MT6359_RG_LDO_VSRAM_MD_VOSEL_MASK;
}

/*
 * pmic/mt6359/v1/pmic.c vmd1_pmic_setting_on(): writes the VMODEM selector recorded at boot
 * (lk value) and VSRAM_MD 0x4F at every MD power on, whatever the MD left there. Through the
 * regulator API a repeated regulator_set_voltage() with the same range is a no-op, so the
 * hardware is checked and regulator_sync_voltage() rewrites it when it differs.
 */
int lisbon_pmic_md_setting_on(void)
{
	int ret = 0, cur;
	u32 rg, da, sram;

	if (!lp.vmodem || !lp.vsram_md)
		return -ENODEV;
	if (!lp.supplies_enabled) {
		ret = regulator_enable(lp.vmodem);
		if (!ret) {
			ret = regulator_enable(lp.vsram_md);
			if (ret)
				regulator_disable(lp.vmodem);
		}
		if (ret) {
			lisbon_diag_set_error("md supplies: enable failed %d", ret);
			return ret;
		}
		lp.supplies_enabled = true;
	}
	pmic_md_vosel(&rg, &da, &sram);
	lisbon_diag_event("pmic md before: VMODEM RG 0x%02x DA 0x%02x VSRAM_MD 0x%02x", rg, da, sram);
	cur = regulator_get_voltage(lp.vmodem);
	if (lp.vmodem_uv > 0 && cur != lp.vmodem_uv) {
		ret = regulator_set_voltage(lp.vmodem, lp.vmodem_uv,
					    lp.vmodem_uv);
		if (!ret && regulator_get_voltage(lp.vmodem) != lp.vmodem_uv)
			ret = regulator_sync_voltage(lp.vmodem);
	}
	cur = regulator_get_voltage(lp.vsram_md);
	if (!ret && cur != VSRAM_MD_UV) {
		ret = regulator_set_voltage(lp.vsram_md, VSRAM_MD_UV,
					    VSRAM_MD_UV);
		if (!ret && regulator_get_voltage(lp.vsram_md) != VSRAM_MD_UV)
			ret = regulator_sync_voltage(lp.vsram_md);
	}
	pmic_md_vosel(&rg, &da, &sram);
	cur = regulator_get_voltage(lp.vmodem);
	lisbon_diag_event("pmic md on: vmodem %d.%03d mV (lk %d.%03d) vsram_md %d.%03d mV, RG 0x%02x DA 0x%02x VSRAM 0x%02x (%d)",
			  cur / 1000, abs(cur % 1000), lp.vmodem_uv / 1000, abs(lp.vmodem_uv % 1000),
			  regulator_get_voltage(lp.vsram_md) / 1000,
			  abs(regulator_get_voltage(lp.vsram_md) % 1000), rg, da, sram, ret);
	if (ret)
		lisbon_diag_set_error("md supplies: set voltage failed %d", ret);
	return ret;
}

/*
 * clkbuf_v1/mtk_clkbuf_ctl.c clk_buf_set_by_flightmode() ->
 * clkbuf_v1/mt6785 clk_buf_ctrl_bblpm_hw(): XO_BB_LPM_EN_SEL in DCXO_CW12,
 * 1 in flight mode (MD off), 0 otherwise.
 */
void lisbon_clkbuf_set_flightmode(bool flightmode_on)
{
	if (!lp.pwrap)
		return;
	regmap_update_bits(lp.pwrap, MT6359_DCXO_CW12, XO_BB_LPM_EN_SEL,
			   flightmode_on ? XO_BB_LPM_EN_SEL : 0);
	lisbon_diag_event("clkbuf flightmode %d: DCXO_CW12 0x%x", flightmode_on,
			  rd(lp.pwrap, MT6359_DCXO_CW12));
}

/* mfd/mt6358-misc.c crystal_exist_status(): RTC spare RTC_32K_LESS */
bool crystal_exist_status(void)
{
	/* atomic context (FSM event lock): value cached at probe */
	return lp.xtal_32k_less;
}

/* ------------------------------------------------------------------------ */
/* boot helpers                                                             */
/* ------------------------------------------------------------------------ */

/* eccci/mt6785/md_sys1_platform.c md_start_platform(): security_ao 0x824.. */
int lisbon_brom_flags(u32 flags[4])
{
	int i;

	if (!lp.sec_ao)
		return -ENODEV;
	for (i = 0; i < 4; i++)
		flags[i] = readl(lp.sec_ao + 4 * i);
	memcpy(lp.brom, flags, sizeof(lp.brom));
	lp.brom_read = true;
	return 0;
}

/*
 * md_cd_get_md_bootup_status(): select 0/1, two dummy reads, value. Only
 * while MD1 is powered (the MD1_CFG window belongs to the MD domain).
 */
int lisbon_md_boot_status(u32 *stat0, u32 *stat1)
{
	struct regmap *map = lp.infracfg_nao;
	u32 dummy;

	if (!map || !lisbon_md_powered())
		return -ENODEV;
	regmap_write(map, MD1_BOOT_STATS_SELECT, 0);
	regmap_read(map, MD1_CFG_BOOT_STATS, &dummy);
	regmap_read(map, MD1_CFG_BOOT_STATS, &dummy);
	regmap_read(map, MD1_CFG_BOOT_STATS, stat0);
	regmap_write(map, MD1_BOOT_STATS_SELECT, 1);
	regmap_read(map, MD1_CFG_BOOT_STATS, &dummy);
	regmap_read(map, MD1_CFG_BOOT_STATS, &dummy);
	regmap_read(map, MD1_CFG_BOOT_STATS, stat1);
	lp.boot_stat[0] = *stat0;
	lp.boot_stat[1] = *stat1;
	lp.boot_stat_read = true;
	return 0;
}

/* md_cd_let_md_go(): MD_BOOT_VECTOR_EN (0x20000024) = 1 */
int lisbon_md_boot_slave_go(void)
{
	if (!lp.md_boot)
		return -ENODEV;
	if (!lisbon_md_powered()) {
		lisbon_diag_set_error("boot slave: MD1 not powered, not written");
		return -EIO;
	}
	writel(1, lp.md_boot);
	mb();
	lisbon_diag_event("MD boot slave = 0x%x", readl(lp.md_boot));
	return 0;
}

/*
 * base/power/spm/mt6785/mtk_spm_utils.c spm_is_md1_sleep():
 * !(PCM_REG13_DATA & R13_MD_SRCCLKENA_0), PCM_REG13_DATA = SPM + 0x110.
 * Read only; used in the flight-mode stop path of the vendor.
 */
bool spm_is_md1_sleep(void)
{
	return !(rd(lp.scpsys, 0x110) & BIT(2));
}

/* GIC pending state of an interrupt (vendor mt_irq_get_pending()) */
unsigned int mt_irq_get_pending(unsigned int irq)
{
	bool pending = false;

	if (irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &pending))
		return 0;
	return pending;
}

/* ------------------------------------------------------------------------ */
/* RPC data from the DT                                                     */
/* ------------------------------------------------------------------------ */

/*
 * The dtbo overlay (applied by lk at every boot) fills the nodes
 * gpio_usage_mapping and md1_sim1_hot_plug_eint. In the lisbon DT these
 * labels point into /lk-dtbo-sink (lisbon-common.dtsi), so the overlay
 * values end up there. The vendor lookups are tried first.
 */
struct device_node *lisbon_md_gpio_usage_node(void)
{
	static struct device_node *np;

	if (!np)
		np = of_find_compatible_node(NULL, NULL,
					     "mediatek,gpio_usage_mapping");
	if (!np)
		np = of_find_node_by_path("/lk-dtbo-sink/gpio-usage-mapping");
	return np;
}

struct device_node *lisbon_md_eint_node(const char *name)
{
	char path[64] = "/lk-dtbo-sink/";
	struct device_node *np;
	size_t i, n = strlen(path);

	np = of_find_node_by_name(NULL, name);
	if (np)
		return np;
	for (i = 0; name[i] && n < sizeof(path) - 1; i++, n++)
		path[n] = name[i] == '_' ? '-' : tolower(name[i]);
	path[n] = '\0';
	np = of_find_node_by_path(path);
	/* an empty sink node means lk applied nothing for this SIM */
	if (np && !of_find_property(np, "interrupts", NULL)) {
		of_node_put(np);
		return NULL;
	}
	return np;
}

struct device_node *lisbon_md_attr_node(void)
{
	struct device_node *np;

	np = of_find_compatible_node(NULL, NULL, "mediatek,md_attr_node");
	if (!np)
		np = of_find_node_by_name(NULL, "md_attr_node");
	return np;
}

int lisbon_md_gpio_value(unsigned int pin)
{
	struct device_node *pio;
	struct gpio_device *gdev;
	struct gpio_desc *desc;
	int val = -ENODEV;

	pio = of_find_compatible_node(NULL, NULL, "mediatek,mt6785-pinctrl");
	if (!pio)
		return val;
	gdev = gpio_device_find_by_fwnode(of_fwnode_handle(pio));
	of_node_put(pio);
	if (!gdev)
		return val;
	desc = gpio_device_get_desc(gdev, pin);
	if (!IS_ERR(desc))
		val = gpiod_get_raw_value_cansleep(desc);
	gpio_device_put(gdev);
	return val;
}

/* ------------------------------------------------------------------------ */
/* AUXADC: vendor eccci/ccci_auxadc.c reads io-channel "md-channel" once    */
/* ------------------------------------------------------------------------ */

int ccci_get_adc_info_dev(struct device *dev, int *num, int *val);

int lisbon_md_adc_probe(void)
{
	int num = 0, val = 0, ret = -ENODEV;

	if (lp.dev && of_property_present(lp.dev->of_node, "io-channels"))
		ret = ccci_get_adc_info_dev(lp.dev, &num, &val);
	if (adc_channel >= 0)
		num = adc_channel;
	if (adc_value >= 0)
		val = adc_value;
	lisbon_diag_event("md adc: channel %d value %d (iio %d, override %d/%d)",
			  num, val, ret, adc_channel, adc_value);
	ccci_set_adc_info(num, val);
	return ret;
}
