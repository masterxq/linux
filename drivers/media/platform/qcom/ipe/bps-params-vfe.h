/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qualcomm Titan 170 BPS - blocks that the VFE has as well
 */
#ifndef __BPS_PARAMS_VFE_H__
#define __BPS_PARAMS_VFE_H__

#include <linux/media/qcom/bps170-config.h>
#include <linux/types.h>

#include "bps-fw.h"

/* First register of each block and its number of registers */
#define BPS_LINEARIZATION		0x1868
#define BPS_LINEARIZATION_REGS		16
#define BPS_DEMUX			0x1a90
#define BPS_DEMUX_REGS			7
#define BPS_LENS_SHADING		0x2668
#define BPS_LENS_SHADING_REGS		7
#define BPS_WHITE_BALANCE		0x2868
#define BPS_WHITE_BALANCE_REGS		4
#define BPS_DEMOSAIC			0x2878
#define BPS_DEMOSAIC_REGS		2
#define BPS_COLOR_CORRECTION		0x2e68
#define BPS_COLOR_CORRECTION_REGS	9
#define BPS_COLOR_CONVERSION		0x3468
#define BPS_COLOR_CONVERSION_REGS	12

/* DMI port, table and number of 32 bit words */
#define BPS_LINEARIZATION_DMI		0x1808
#define BPS_LINEARIZATION_LUT		1
#define BPS_LINEARIZATION_WORDS		(VFE170_LIN_SEGMENTS * VFE170_NUM_CH)
#define BPS_LENS_SHADING_DMI		0x2608
#define BPS_LENS_SHADING_LUT_GR_R	1
#define BPS_LENS_SHADING_LUT_GB_B	2
#define BPS_LENS_SHADING_WORDS		(VFE170_LSC_ROWS * VFE170_LSC_COLUMNS)
#define BPS_TONE_MAPPING_DMI		0x3008
#define BPS_TONE_MAPPING_LUT		1
#define BPS_TONE_MAPPING_WORDS		(VFE170_TONE_SEGMENTS * 2)
#define BPS_GAMMA_DMI			0x3208
/* In the order G, B, R */
#define BPS_GAMMA_LUT(n)		(1 + (n))
#define BPS_GAMMA_WORDS			(VFE170_GAMMA_POINTS - 1)

/**
 * struct bps_lens_shading_setup - Lens shading correction for the firmware
 *
 * The firmware calculates the start of each stripe from this. The order of the
 * members is the one it expects, behind the enable flag.
 *
 * @num_subblocks: Division of the cells as a power of two
 * @subgrid_width: Width of a part of a cell minus one
 * @mesh_grid_bwidth: Width of a cell minus one
 * @start_block_index: Cell of the first pixel
 * @start_subgrid_index: Part of the cell of the first pixel
 * @top_left_coordinate: Position of the first pixel in the part
 * @num_horizontal_mesh_gains: Last column of the cells
 * @init_block_y: Cell of the first line
 * @init_subblock_y: Part of the cell of the first line
 * @init_pixel_y: Position of the first line in the part
 */
struct bps_lens_shading_setup {
	u32 num_subblocks;
	u32 subgrid_width;
	u32 mesh_grid_bwidth;
	u32 start_block_index;
	u32 start_subgrid_index;
	u32 top_left_coordinate;
	u32 num_horizontal_mesh_gains;
	u32 init_block_y;
	u32 init_subblock_y;
	u32 init_pixel_y;
};

/**
 * struct bps_demosaic_setup - Demosaic for the firmware, behind the enable flag
 */
struct bps_demosaic_setup {
	u32 cosited_rgb_en;
	u32 dir_g_interp_dis;
	u32 dir_rb_interp_dis;
	u32 dyn_g_clamp_en;
	u32 dyn_rb_clamp_en;
};

void bps_linearization(const struct vfe170_params_linearization *cfg,
		       u32 *regs, u32 *lut);
void bps_channel_gain(const struct vfe170_params_channel_gain *cfg,
		      enum bps_bayer_order order, u32 *regs);
bool bps_lens_shading(const struct vfe170_params_lens_shading *cfg,
		      u32 width, u32 height, u32 *regs, u32 *lut_gr_r,
		      u32 *lut_gb_b, struct bps_lens_shading_setup *setup);
void bps_white_balance(const struct bps170_params_white_balance *cfg, u32 *regs);
void bps_demosaic(u32 *regs, struct bps_demosaic_setup *setup);
void bps_color_correction(const struct vfe170_params_color_correction *cfg,
			  u32 *regs);
void bps_tone_mapping(const struct vfe170_params_tone_mapping *cfg, u32 *lut);
void bps_gamma(const struct vfe170_params_gamma *cfg, u32 *lut[3]);
void bps_color_conversion(const struct vfe170_params_color_conversion *cfg,
			  u32 *regs);

#endif
