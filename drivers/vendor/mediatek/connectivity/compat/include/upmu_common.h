/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal declarations for building gen4m without the vendor platform
 * drivers. Names and signatures follow the kernel-mtk 4.14 headers
 * (GPL-2.0, MediaTek); constant values are placeholders.
 */
#ifndef FB_UPMU_COMMON_H
#define FB_UPMU_COMMON_H
/* Register field names for KERNEL_pmic_set_register_value(); values are placeholders */
enum PMU_FLAGS_LIST {
	PMIC_RG_LDO_VCN13_LP = 0x7000, PMIC_RG_LDO_VCN18_LP, PMIC_RG_LDO_VCN33_1_LP, PMIC_RG_LDO_VCN33_2_LP,
};
#endif
