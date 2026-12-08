/* SPDX-License-Identifier: GPL-2.0-only */
/* gen4m <-> CONNAC1 consys driver glue (os/linux/hif/axi/connac1.c) */
#ifndef _CONNAC1_GLUE_H
#define _CONNAC1_GLUE_H

#include <linux/types.h>

struct platform_device;
struct dev_pm_ops;
struct HW_MAC_RX_DESC;

/*
 * gl_init.c: WLAN on/off paths honour g_fgWlanOnOffHoldRtnlLock (the caller holds RTNL) like
 * with CFG_TESTMODE_FWDL_SUPPORT; connac1.c sets it while it switches from runtime PM.
 */
#define CONNAC1_ONOFF_HOLD_RTNL 1
extern u_int8_t g_fgWlanOnOffHoldRtnlLock;
/* runtime PM of the WLAN platform device: power follows the interfaces */
extern const struct dev_pm_ops connac1_pm_ops;
/* true from the noirq suspend to the early resume phase of the WLAN device */
bool connac1_glue_sleeping(void);
/* gl_kal.c: deregister the uevent misc device at module exit */
void kalWlanUeventExit(void);

int connac1_glue_probe(struct platform_device *pdev);
void connac1_glue_start(struct platform_device *pdev);
void connac1_glue_remove(struct platform_device *pdev);
/* gl_init.c: NVRAM from request_firmware() instead of /dev/wmtWifi "WR-BUF:NVRAM" */
int wlanNvramSetFromKernel(const uint8_t *buf, uint16_t length);
extern char *gprifnamenvram;

/* connac1_diag.c: lisbon bring-up diagnostics (debugfs, module parameters there) */
void connac1_diag_probe(struct platform_device *pdev);
void connac1_diag_remove(void);
void connac1_diag_wifi_on_start(void);
void connac1_diag_reg(char op, u32 cr, u32 bus, u32 val, void *caller);
void connac1_diag_snapshot(void __iomem *csr, const char *why, bool wfdma);
void connac1_diag_init_cmd(void __iomem *csr, u8 cid, u8 seq, const void *buf, u32 len);
void connac1_diag_init_evt(void __iomem *csr, const void *buf, u32 len, u8 eid, u8 seq,
			   u8 want_eid, u8 want_seq, int status);
void connac1_diag_irq(void);
void connac1_diag_pool(phys_addr_t pa, u64 size, u32 used, u32 msdu_ok, u32 msdu_want);
void connac1_diag_set_glue(void *glue);
bool connac1_diag_power_save(u8 bss, bool requested);
struct dentry *connac1_diag_dir(void);
void *connac1_diag_get_glue(void);
void connac1_diag_ps_state(int *req, int *set, u32 *calls);
void connac1_diag_net_init(struct dentry *dir);
void connac1_diag_rx_filter(struct HW_MAC_RX_DESC *rxd, bool sanity_drop);
void connac1_diag_wake_reason(u8 reason);
void connac1_diag_pfcr(bool restored, bool ok, u32 value);

/* connac1.c: module parameters and helpers used inside gen4m */
extern bool connac1_csum_offload;
bool connac1_glue_get_mac(u8 *mac, const u8 *nvram_mac);
void connac1_glue_mutex_lock(void);
void connac1_glue_mutex_unlock(void);

#endif
