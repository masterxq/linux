/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal declarations for building gen4m without the vendor platform
 * drivers. Names and signatures follow the kernel-mtk 4.14 headers
 * (GPL-2.0, MediaTek); constant values are placeholders.
 */
#ifndef FB_MTK_DISP_NOTIFY_H
#define FB_MTK_DISP_NOTIFY_H
struct notifier_block;
#define MTK_DISP_EARLY_EVENT_BLANK	0x00
#define MTK_DISP_EVENT_BLANK		0x01
#define MTK_DISP_BLANK_UNBLANK		0x00
#define MTK_DISP_BLANK_POWERDOWN	0x01
int mtk_disp_notifier_register(const char *source, struct notifier_block *nb);
int mtk_disp_notifier_unregister(struct notifier_block *nb);
#endif
