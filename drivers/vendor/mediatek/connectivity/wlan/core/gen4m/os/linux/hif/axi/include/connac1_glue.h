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

#endif
