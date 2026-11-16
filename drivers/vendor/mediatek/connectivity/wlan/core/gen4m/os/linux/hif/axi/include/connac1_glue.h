/* SPDX-License-Identifier: GPL-2.0-only */
/* gen4m <-> CONNAC1 consys driver glue (os/linux/hif/axi/connac1.c) */
#ifndef _CONNAC1_GLUE_H
#define _CONNAC1_GLUE_H

#include <linux/types.h>

struct platform_device;

int connac1_glue_probe(struct platform_device *pdev);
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

#endif
