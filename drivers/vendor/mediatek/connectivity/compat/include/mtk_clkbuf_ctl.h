/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal declarations for building gen4m without the vendor platform
 * drivers. Names and signatures follow the kernel-mtk 4.14 headers
 * (GPL-2.0, MediaTek); constant values are placeholders.
 */
#ifndef FB_MTK_CLKBUF_CTL_H
#define FB_MTK_CLKBUF_CTL_H
#include <linux/types.h>
enum clk_buf_id { CLK_BUF_BB_MD = 0, CLK_BUF_CONN, CLK_BUF_NFC, CLK_BUF_RF, CLK_BUF_UFS };
/* The 6.6 adapter (MTK_kernel_device_modules) has no mt6785 mapping; mapping as in 4.14 */
#ifndef KERNEL_clk_buf_ctrl
#define KERNEL_clk_buf_ctrl connectivity_export_clk_buf_ctrl
#endif
void connectivity_export_clk_buf_ctrl(enum clk_buf_id id, bool onoff);
#endif
