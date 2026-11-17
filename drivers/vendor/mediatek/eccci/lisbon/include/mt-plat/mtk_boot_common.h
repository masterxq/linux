/* SPDX-License-Identifier: GPL-2.0 */
/* lisbon: boot modes of the vendor header; Linux on lisbon always runs NORMAL_BOOT */
#ifndef __LISBON_MTK_BOOT_COMMON_H__
#define __LISBON_MTK_BOOT_COMMON_H__

enum boot_mode_t {
	NORMAL_BOOT = 0,
	META_BOOT = 1,
	RECOVERY_BOOT = 2,
	SW_REBOOT = 3,
	FACTORY_BOOT = 4,
	ADVMETA_BOOT = 5,
	ATE_FACTORY_BOOT = 6,
	ALARM_BOOT = 7,
	KERNEL_POWER_OFF_CHARGING_BOOT = 8,
	LOW_POWER_OFF_CHARGING_BOOT = 9,
	DONGLE_BOOT = 10,
	UNKNOWN_BOOT
};

static inline enum boot_mode_t get_boot_mode(void)
{
	return NORMAL_BOOT;
}

static inline bool is_meta_mode(void)
{
	return false;
}

static inline bool is_advanced_meta_mode(void)
{
	return false;
}

#endif
