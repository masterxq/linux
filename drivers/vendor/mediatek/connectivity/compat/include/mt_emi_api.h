/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal declarations for building gen4m without the vendor platform
 * drivers. Names and signatures follow the kernel-mtk 4.14 headers
 * (GPL-2.0, MediaTek); constant values are placeholders.
 */
#ifndef FB_MT_EMI_API_H
#define FB_MT_EMI_API_H
#define EMI_MPU_DGROUP_NUM 2
#define NO_PROTECTION	0
#define SEC_RW		1
#define FORBIDDEN	6
#define LOCK		1
#define UNLOCK		0
struct emi_region_info_t {
	unsigned long long start;
	unsigned long long end;
	unsigned int region;
	unsigned int apc[EMI_MPU_DGROUP_NUM];
};
/* Domain bit packing omitted */
#define SET_ACCESS_PERMISSION(apc_ary, lock, ...) \
	do { (apc_ary)[0] = (lock); (apc_ary)[1] = 0; } while (0)
int emi_mpu_set_protection(struct emi_region_info_t *region_info);
#endif
