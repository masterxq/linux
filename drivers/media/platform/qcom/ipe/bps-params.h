/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm Titan 170 BPS - register programs of the image processing blocks */

#ifndef __QCOM_BPS_PARAMS_H__
#define __QCOM_BPS_PARAMS_H__

#include <linux/media/qcom/bps170-config.h>

#include "bps-packet.h"
#include "bps-params-vfe.h"

#define BPS_NUM_BLOCKS		(BPS170_PARAMS_NOISE_REDUCTION + 1)

/* Last parameters of all blocks */
struct bps_params {
	/* Blocks that are switched on, one bit for each type */
	unsigned long enabled;
	struct vfe170_params_linearization linearization;
	struct bps170_params_defect_pixels defect_pixels;
	struct vfe170_params_channel_gain channel_gain;
	struct bps170_params_green_imbalance green_imbalance;
	struct bps170_params_bayer_noise_reduction bayer_noise_reduction;
	struct vfe170_params_black_level black_level;
	struct vfe170_params_lens_shading lens_shading;
	struct bps170_params_white_balance white_balance;
	struct vfe170_params_color_correction color_correction;
	struct vfe170_params_tone_mapping tone_mapping;
	struct vfe170_params_gamma gamma;
	struct vfe170_params_color_conversion color_conversion;
	struct bps170_params_noise_reduction noise_reduction;
	/* Memory to calculate the tables in, the largest ones are for the lens */
	u32 scratch[BPS_LENS_SHADING_WORDS * 2];
};

size_t bps_params_block_size(unsigned int type);
int bps_params_check(unsigned int type, const void *block);
void bps_params_store(struct bps_params *params, unsigned int type,
		      const void *block);
int bps_params_apply(struct bps_params *params, struct bps_packet *p, u32 packet,
		     const struct bps_fw_config_io *io);

#endif
