/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal declarations for building gen4m without the vendor platform
 * drivers. Names and signatures follow the kernel-mtk 4.14 headers
 * (GPL-2.0, MediaTek); constant values are placeholders.
 */
#ifndef FB_MTK_PMIC_API_BUCK_H
#define FB_MTK_PMIC_API_BUCK_H
enum BUCK_LDO_EN_USER { SRCLKEN0, SRCLKEN1, SRCLKEN2, SRCLKEN3, SW, SPM = SW };
#define HW_OFF		0
#define HW_LP		1
#define HW_ON		0
#define SW_OFF		0
#define SW_ON		1
#define SW_LP		3
/* wie 4.14-Adapter (CONFIG_MTK_PMIC_CHIP_MT6359); im 6.6-Adapter fehlen diese Exporte */
#define KERNEL_pmic_ldo_vcn13_lp	connectivity_export_pmic_ldo_vcn13_lp
#define KERNEL_pmic_ldo_vcn18_lp	connectivity_export_pmic_ldo_vcn18_lp
#define KERNEL_pmic_ldo_vcn33_1_lp	connectivity_export_pmic_ldo_vcn33_1_lp
#define KERNEL_pmic_ldo_vcn33_2_lp	connectivity_export_pmic_ldo_vcn33_2_lp
int connectivity_export_pmic_ldo_vcn13_lp(int user, int op_mode, unsigned char op_en, unsigned char op_cfg);
int connectivity_export_pmic_ldo_vcn18_lp(int user, int op_mode, unsigned char op_en, unsigned char op_cfg);
int connectivity_export_pmic_ldo_vcn33_1_lp(int user, int op_mode, unsigned char op_en, unsigned char op_cfg);
int connectivity_export_pmic_ldo_vcn33_2_lp(int user, int op_mode, unsigned char op_en, unsigned char op_cfg);
#endif
