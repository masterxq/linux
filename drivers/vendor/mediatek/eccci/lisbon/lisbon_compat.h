/* SPDX-License-Identifier: GPL-2.0 */
/*
 * lisbon: compatibility glue for building the 4.14 vendor ECCCI tree on
 * Linux 7.1 (force-included into every object of the module, see Kbuild).
 */
#ifndef __LISBON_COMPAT_H__
#define __LISBON_COMPAT_H__

/* vendor platform selection (was CONFIG_MTK_PLATFORM in the vendor .config) */
#define CONFIG_MTK_PLATFORM "mt6785"
#define CONFIG_MTK_ECCCI_DRIVER 1
/* the SoC AUXADC path of the vendor tree (ccci_auxadc.c, IIO consumer) */
#define CONFIG_MEDIATEK_MT6577_AUXADC 1


#include <linux/types.h>
#include <linux/io.h>
#include <linux/rtc.h>
#include <linux/sched/clock.h>
#include <linux/time32.h>
#include <linux/timekeeping.h>
#include <linux/timer.h>
#include <linux/pm_wakeup.h>

/* removed APIs: same semantics, new names */
#define ioremap_nocache(addr, size)	ioremap(addr, size)
#define del_timer(t)			timer_delete(t)
#define del_timer_sync(t)		timer_delete_sync(t)

/*
 * struct timeval is gone from the kernel. The vendor code puts it into records
 * that user space reads (md status broadcast), so keep the 4.14 arm64 layout:
 * two longs, as in __kernel_old_timeval.
 */
#define timeval		__kernel_old_timeval
#define compat_timeval	old_timeval32

static inline void lisbon_do_gettimeofday(struct __kernel_old_timeval *tv)
{
	struct timespec64 ts;

	ktime_get_real_ts64(&ts);
	tv->tv_sec = ts.tv_sec;
	tv->tv_usec = ts.tv_nsec / NSEC_PER_USEC;
}
#define do_gettimeofday(tv)	lisbon_do_gettimeofday(tv)

static inline void lisbon_rtc_time_to_tm(unsigned long time, struct rtc_time *tm)
{
	rtc_time64_to_tm(time, tm);
}
#define rtc_time_to_tm(t, tm)	lisbon_rtc_time_to_tm(t, tm)


#include <linux/ctype.h>
#include "lisbon_plat.h"

#include <mach/mtk_pbm.h>
/* base/power/mdpm_v1 (no-op on MT6785), lisbon/ccci_stubs.c */
void init_md_section_level(enum pbm_kicker kicker);

/* eccci/ccci_auxadc.c (lisbon variant) */
void ccci_set_adc_info(int num, int val);

#endif /* __LISBON_COMPAT_H__ */
