/* SPDX-License-Identifier: GPL-2.0
 *
 * Copyright (c) 2021 MediaTek Inc.
 * Copyright (c) 2024 Collabora Ltd.
 *                    AngeloGioacchino Del Regno <angelogioacchino.delregno@collabora.com>
 */

#ifndef __MEDIATEK_DVFSRC_H
#define __MEDIATEK_DVFSRC_H

#include <linux/types.h>

struct device;
struct regulator;

/**
 * struct mtk_dvfsrc_vcore - Vcore vote of a block
 * @reg: the DVFSRC Vcore regulator, NULL without one
 * @uv: the voted Vcore, 0 without a vote
 */
struct mtk_dvfsrc_vcore {
	struct regulator *reg;
	int uv;
};

enum mtk_dvfsrc_cmd {
	MTK_DVFSRC_CMD_BW,
	MTK_DVFSRC_CMD_HRT_BW,
	MTK_DVFSRC_CMD_PEAK_BW,
	MTK_DVFSRC_CMD_OPP,
	MTK_DVFSRC_CMD_VCORE_LEVEL,
	MTK_DVFSRC_CMD_VSCP_LEVEL,
	MTK_DVFSRC_CMD_MAX,
};

#if IS_ENABLED(CONFIG_MTK_DVFSRC)

int mtk_dvfsrc_send_request(const struct device *dev, u32 cmd, u64 data);
int mtk_dvfsrc_query_info(const struct device *dev, u32 cmd, int *data);
int devm_mtk_dvfsrc_vcore_init(struct device *dev, struct mtk_dvfsrc_vcore *vcore);
void mtk_dvfsrc_vcore_vote(struct device *dev, struct mtk_dvfsrc_vcore *vcore,
			   unsigned long rate);

#else

static inline int mtk_dvfsrc_send_request(const struct device *dev, u32 cmd, u64 data)
{ return -ENODEV; }

static inline int mtk_dvfsrc_query_info(const struct device *dev, u32 cmd, int *data)
{ return -ENODEV; }

static inline int devm_mtk_dvfsrc_vcore_init(struct device *dev,
					     struct mtk_dvfsrc_vcore *vcore)
{ vcore->reg = NULL; vcore->uv = 0; return 0; }

static inline void mtk_dvfsrc_vcore_vote(struct device *dev, struct mtk_dvfsrc_vcore *vcore,
					 unsigned long rate)
{ }

#endif /* CONFIG_MTK_DVFSRC */

#endif
