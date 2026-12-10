/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal declarations for building gen4m without the vendor platform
 * drivers. Names and signatures follow the kernel-mtk 4.14 headers
 * (GPL-2.0, MediaTek); constant values are placeholders.
 */
#ifndef FB_MTK_CCCI_COMMON_H
#define FB_MTK_CCCI_COMMON_H
#include <linux/types.h>
enum { MD_SYS1 = 0, MD_SYS2, MD_SYS3 };
enum SMEM_USER_ID { SMEM_USER_RAW_MD_CONSYS = 30 };
phys_addr_t get_smem_phy_start_addr(int md_id, enum SMEM_USER_ID user_id, int *size_o);
#endif
