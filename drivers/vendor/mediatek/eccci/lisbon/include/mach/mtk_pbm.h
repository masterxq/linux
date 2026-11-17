/* SPDX-License-Identifier: GPL-2.0 */
/* lisbon: power budget manager kickers (no PBM in Linux 7.1, weak no-op in the platform code) */
#ifndef __LISBON_MTK_PBM_H__
#define __LISBON_MTK_PBM_H__
#include <linux/types.h>

enum pbm_kicker {
	KR_DLPT,
	KR_MD1,
	KR_MD3,
	KR_CPU,
	KR_GPU,
	KR_FLASH
};

#endif
