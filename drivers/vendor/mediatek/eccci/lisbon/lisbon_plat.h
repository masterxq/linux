/* SPDX-License-Identifier: GPL-2.0 */
/*
 * lisbon (Motorola Moto G60s, MT6785): platform layer of the ECCCI port.
 *
 * Replaces the mt-plat services of the 4.14 vendor kernel (pmic_api, clkbuf,
 * spm, clk-mt6785-pg, of_iomap of fixed nodes) with Linux 7.1 resources taken
 * from the modem DT node (mediatek,mt6785-ccci): CCF gates, regulators, the
 * infracfg/scpsys syscons, the PMIC wrapper regmap and a reset line.
 * All register values and sequences are taken from the vendor tree, the
 * source is named at each function in lisbon_plat.c.
 */
#ifndef __LISBON_PLAT_H__
#define __LISBON_PLAT_H__

#include <linux/types.h>

struct platform_device;
struct device_node;

/*
 * Clocks switched with the MD power: the CCIF gates in the order of the vendor
 * clk_table (md_sys1_platform.c), then the AES engine gate.
 */
enum lisbon_md_clk {
	LISBON_CLK_CCIF_AP,
	LISBON_CLK_CCIF_MD,
	LISBON_CLK_CCIF1_AP,
	LISBON_CLK_CCIF1_MD,
	LISBON_CLK_CCIF2_AP,
	LISBON_CLK_CCIF2_MD,
	LISBON_CLK_CCIF4_MD,
	LISBON_CLK_AES,
	LISBON_CLK_NUM
};

int lisbon_plat_probe(struct platform_device *pdev);
struct device *lisbon_plat_dev(void);
void lisbon_ccmni_note_pdn(int net_if);
/* report a system wake-up by the data path on a network interface */
void lisbon_ccmni_report_wakeup(void);

/* register windows of the modem node (reg-names) */
void __iomem *lisbon_plat_ap_ccif(void);
void __iomem *lisbon_plat_md_ccif(void);
void __iomem *lisbon_plat_md_ccif4(void);

/* CCIF gates (vendor ccci_set_clk_cg), returns the number enabled */
int lisbon_clk_enable(enum lisbon_md_clk idx);
void lisbon_clk_disable(enum lisbon_md_clk idx);
bool lisbon_clk_present(enum lisbon_md_clk idx);

struct seq_file;

/* DPMAIF (data path): register windows, interrupt, gate, resets */
struct lisbon_dpmaif_res {
	void __iomem *ao_ul;
	void __iomem *ao_dl;
	void __iomem *pd_ul;
	void __iomem *pd_dl;
	void __iomem *pd_misc;
	void __iomem *pd_md_misc;
	void __iomem *sram;
	int irq;
};

bool lisbon_dpmaif_present(void);
int lisbon_dpmaif_res(struct lisbon_dpmaif_res *res);
int lisbon_dpmaif_irq(void);
int lisbon_dpmaif_clk(bool on);
void lisbon_dpmaif_hw_reset(void);
/* ccci_hif_dpmaif.c: software state of the queues (debugfs status) */
void lisbon_dpmaif_show(struct seq_file *m);

/* INFRA_AO (infracfg syscon) */
u32 lisbon_infra_read(u32 offset);
void lisbon_infra_write(u32 offset, u32 val);
void lisbon_infra_update(u32 offset, u32 mask, u32 val);
int lisbon_ccif0_reset(void);

/* MD1 MTCMOS (vendor clk-mt6785-pg.c spm_mtcmos_ctrl_md1) */
bool lisbon_md_powered(void);
int lisbon_md_mtcmos_on(void);
int lisbon_md_mtcmos_off(void);

/* PMIC: VMODEM/VSRAM_MD (vendor vmd1_pmic_setting_on), DCXO BBLPM select */
int lisbon_pmic_md_setting_on(void);
void lisbon_clkbuf_set_flightmode(bool flightmode_on);
bool crystal_exist_status(void);

/* BROM pass flags in security_ao (vendor md_start_platform) */
int lisbon_brom_flags(u32 flags[4]);

/* MD boot status (MD1_CFG, vendor md_cd_get_md_bootup_status) */
int lisbon_md_boot_status(u32 *stat0, u32 *stat1);

/* MD side boot slave enable (vendor md_cd_let_md_go) */
int lisbon_md_boot_slave_go(void);

/* RPC helpers: DT data that lk applies to the nodes at runtime */
struct device_node *lisbon_md_gpio_usage_node(void);
struct device_node *lisbon_md_eint_node(const char *name);
struct device_node *lisbon_md_attr_node(void);
int lisbon_md_gpio_value(unsigned int pin);

/* AUXADC value the modem asks for over RPC (vendor ccci_auxadc.c) */
int lisbon_md_adc_probe(void);
void ccci_set_adc_info(int num, int val);

/* diagnostics (lisbon_diag in lisbon_plat.c, debugfs lisbon-modem/) */
void lisbon_diag_event(const char *fmt, ...) __printf(1, 2);
void lisbon_diag_set_error(const char *fmt, ...) __printf(1, 2);
void lisbon_diag_count_ccif_irq(u32 rchnum);
void lisbon_diag_count_rpc(u32 op);
void lisbon_diag_hs(int stage);
int lisbon_diag_init(void);

/* lisbon_trace.c: packet trace, queues, runtime features, smem table */
#define LISBON_DIAG_QUEUES	17	/* 16 CCIF queues + "other" */
struct seq_file;
struct dentry;
void lisbon_diag_pkt(int tx, int qno, const void *hdr, int len, int ret);
void lisbon_diag_pkt_reset(void);
void lisbon_diag_feature_query(int id, const void *md_fs, const void *ap_fs);
void lisbon_diag_feature_answer(const void *rt_feature, const void *data);
void lisbon_trace_init(struct dentry *dir);
/* lisbon_swtp.c: SWTP state for the modem (debugfs swtp) */
void lisbon_swtp_debugfs(struct dentry *dir);
/* lisbon_wwan.c: AT channel as WWAN port while the modem is READY */
struct port_t;
struct sk_buff;
bool lisbon_wwan_recv(struct port_t *port, struct sk_buff *skb);
void lisbon_wwan_md_state(unsigned int state);
void lisbon_wwan_init(void);
void lisbon_wwan_show(struct seq_file *m);
/* lisbon_tty.c: AT channel as tty /dev/ttyCCCI0 (for n_gsm) */
bool lisbon_tty_recv(struct port_t *port, struct sk_buff *skb);
void lisbon_tty_md_state(unsigned int state);
void lisbon_tty_init(void);
void lisbon_tty_show(struct seq_file *m);
/* ccci_hif_ccif.c: ring control words, 0 = at HS2 timeout, 1 = before EE ring */
void lisbon_ccif_rings_snapshot(int which);
void lisbon_ccif_rings_snapshot_clear(void);
void lisbon_ccif_rings_show(struct seq_file *m);

/* module parameters shared with the vendor code */
extern int lisbon_md_tail_both;

#endif /* __LISBON_PLAT_H__ */
