/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm Titan 170 IPE - register programs of the image processing blocks */

#ifndef __QCOM_IPE_PARAMS_H__
#define __QCOM_IPE_PARAMS_H__

#include <linux/bits.h>
#include <linux/media/qcom/ipe170-config.h>

#include "ipe-fw.h"

struct ipe_packet;

#define IPE_NUM_BLOCKS		(IPE170_PARAMS_SEQUENCE + 1)

/* Last parameters of all blocks */
struct ipe_params {
	/* Blocks that are switched on, one bit for each type */
	unsigned long enabled;
	struct ipe170_params_noise_reduction noise_reduction[IPE_NUM_STAGES];
	struct ipe170_params_chromatic_aberration chromatic_aberration;
	struct ipe170_params_yuv_to_rgb yuv_to_rgb;
	struct ipe170_params_local_tone_mapping local_tone_mapping;
	struct ipe170_params_color_correction color_correction;
	struct ipe170_params_gamma gamma;
	struct ipe170_params_color_table color_table;
	struct ipe170_params_rgb_to_yuv rgb_to_yuv;
	struct ipe170_params_sharpening sharpening;
	struct ipe170_params_temporal_filter temporal_filter[IPE_NUM_STAGES];
	struct ipe170_params_motion motion;
	struct ipe170_params_sequence sequence;
};

/* What the blocks have to know about a frame */
struct ipe_params_frame {
	/* Number that is different for each frame */
	u32 request;
	/* The images of the frame before are valid */
	bool reference;
	/* The frame is added to the ones before instead of the other way around */
	bool blend;
};

size_t ipe_params_block_size(unsigned int type);
int ipe_params_check(unsigned int type, const void *block);
void ipe_params_store(struct ipe_params *params, unsigned int type,
		      const void *block);
void ipe_params_new_frame(struct ipe_params *params);
unsigned int ipe_params_temporal_stages(const struct ipe_params *params,
					unsigned int num_images);
void ipe_params_apply(const struct ipe_params *params, struct ipe_packet *p,
		      u32 packet, const struct ipe_fw_config_io *io,
		      const struct ipe_params_frame *frame);

#endif
