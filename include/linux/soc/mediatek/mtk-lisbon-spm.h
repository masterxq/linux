/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MTK_LISBON_SPM_H
#define __SOC_MEDIATEK_MTK_LISBON_SPM_H

#include <linux/types.h>

#if IS_ENABLED(CONFIG_MTK_LISBON_SPM)
bool mtk_lisbon_spm_start(void);
#else
static inline bool mtk_lisbon_spm_start(void)
{
	return false;
}
#endif

#endif
