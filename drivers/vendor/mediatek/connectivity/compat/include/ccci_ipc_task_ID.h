/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal declarations for building gen4m without the vendor platform
 * drivers. Names and signatures follow the kernel-mtk 4.14 headers
 * (GPL-2.0, MediaTek); constant values are placeholders.
 */
#ifndef FB_CCCI_IPC_TASK_ID_H
#define FB_CCCI_IPC_TASK_ID_H
#define AP_MOD_WMT		0x100
#define MD_MOD_EL1		0x200
#define MD_MOD_GMMGR		0x201
#define IPC_L4C_MSG_ID_BEGIN	0x80000000
#define IPC_L4C_MSG_ID_RANGE	0x100
#define IPC_EL1_MSG_ID_BEGIN	(IPC_L4C_MSG_ID_BEGIN + IPC_L4C_MSG_ID_RANGE)
#define IPC_EL1_MSG_ID_RANGE	0x20
#endif
