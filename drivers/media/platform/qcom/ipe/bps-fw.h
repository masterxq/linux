/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qualcomm Titan 170 BPS - memory layout of the frame packets
 *
 * The Bayer Processing Segment is controlled by the same camera processor (ICP)
 * as the IPE. See ipe-fw.h for the parts that both have in common.
 */

#ifndef __QCOM_BPS_FW_H__
#define __QCOM_BPS_FW_H__

#include "ipe-fw.h"

enum bps_image {
	BPS_IN,
	BPS_OUT_FULL,
	BPS_OUT_DS4,
	BPS_OUT_DS16,
	BPS_OUT_DS64,
	BPS_OUT_GRID_STATS,
	BPS_OUT_HIST_STATS,
	BPS_OUT_REG1,
	BPS_OUT_REG2,
	BPS_NUM_IMAGES
};

/* Formats of the input, the others are in enum ipe_format */
enum bps_format {
	BPS_FMT_BAYER_10P = 2,
};

enum bps_bayer_order {
	BPS_BAYER_RGGB,
	BPS_BAYER_GRBG,
	BPS_BAYER_BGGR,
	BPS_BAYER_GBRG,
};

/* -----------------------------------------------------------------------------
 * CONFIG_IO
 */

struct bps_fw_config_io {
	struct ipe_fw_image images[BPS_NUM_IMAGES];
	__le32 secure;
};
static_assert(sizeof(struct bps_fw_config_io) == 760);

/* -----------------------------------------------------------------------------
 * FRAME_PROCESS
 */

struct bps_fw_frame {
	struct ipe_fw_buffer buffers[BPS_NUM_IMAGES];
	__le32 num_cores;
	__le32 target_time_ns;
	__le32 ubwc_stats;
	__le32 ubwc_stats_size;
	/* The firmware writes its register programs here */
	__le32 programs;
	__le32 programs_size;
	__le32 settings;
	__le32 stripes;
	__le32 list;
	__le32 request;
};
static_assert(sizeof(struct bps_fw_frame) == 184);

/* Types of the programs that load tables, IPE_PROG_REGISTERS has the rest */
enum bps_program_type {
	BPS_PROG_PEDESTAL,
	BPS_PROG_LINEARIZATION,
	BPS_PROG_DEFECT_PIXELS,
	BPS_PROG_GREEN_IMBALANCE,
	BPS_PROG_BAYER_FILTER,
	BPS_PROG_LENS_SHADING,
	BPS_PROG_TONE_MAPPING,
	BPS_PROG_GAMMA,
	BPS_PROG_NOISE_REDUCTION,
	BPS_NUM_PROGS
};

/* -----------------------------------------------------------------------------
 * Settings, one copy per frame
 */

struct bps_fw_defects {
	__le32 enable;
	__le32 phase_pixels;
	__le32 correct;
	__le32 keep_hot;
	__le32 keep_cold;
	__le32 cross_channel;
	__le32 along_edge;
	__le32 bayer_order;
	__le32 phase_hdr;
	__le32 hdr_first;
	__le32 channel_balance;
	__le32 phase_x;
	__le32 phase_table_x;
	__le32 phase_y;
	__le32 phase_table_y;
	__le32 phase_x_end;
	__le32 phase_y_end;
};
static_assert(sizeof(struct bps_fw_defects) == 68);

struct bps_fw_green {
	__le32 enable;
	__le32 noise;
	__le32 imbalance;
};

struct bps_fw_bayer_filter {
	__le32 enable;
	__le32 filter;
	__le32 activity;
	__le32 dark_smooth;
	__le32 dark_desaturate;
	__le32 directional;
	__le32 min_max;
	__le32 cross_plane;
	__le32 black_level;
	__le32 match_level_rb;
	__le32 match_level_g;
	__le32 match_pattern_rb;
};
static_assert(sizeof(struct bps_fw_bayer_filter) == 48);

struct bps_fw_shading {
	__le32 enable;
	__le32 num_subgrids;
	__le32 subgrid_width;
	__le32 grid_width;
	__le32 first_cell;
	__le32 first_subgrid;
	__le32 top_left;
	__le32 num_columns;
	__le32 first_cell_y;
	__le32 first_subgrid_y;
	__le32 first_y;
};
static_assert(sizeof(struct bps_fw_shading) == 44);

struct bps_fw_demosaic {
	__le32 enable;
	__le32 cosited;
	__le32 no_direction_g;
	__le32 no_direction_rb;
	__le32 clamp_g;
	__le32 clamp_rb;
};

struct bps_fw_noise {
	__le32 enable;
	__le32 blend_snr;
	__le32 blend_cnr;
	__le32 blend;
	__le32 lpf3;
	__le32 fnr;
	__le32 face_snr;
	__le32 snr;
	__le32 cnr;
	__le32 rnr;
	__le32 lnr;
	__le32 skin_strength;
};
static_assert(sizeof(struct bps_fw_noise) == 48);

struct bps_fw_ds4 {
	__le32 coeff7;
	__le32 coeff16;
	__le32 coeff25;
};

struct bps_fw_round_clamp {
	struct ipe_fw_clamp clamp;
	struct ipe_fw_rounding rounding;
};
static_assert(sizeof(struct bps_fw_round_clamp) == 24);

struct bps_fw_settings {
	__le32 pedestal[11];
	__le32 linearization;
	struct bps_fw_defects defects;
	__le32 hdr[11];
	struct bps_fw_green green;
	struct bps_fw_bayer_filter bayer_filter;
	struct bps_fw_shading shading;
	struct bps_fw_demosaic demosaic;
	__le32 grid_stats[24];
	__le32 hist_stats[8];
	__le32 color_correction;
	__le32 tone_mapping;
	__le32 gamma;
	__le32 color_conversion;
	struct ipe_fw_scaler_rounding chroma_subsample;
	struct bps_fw_noise noise;
	struct ipe_fw_scaler_rounding registration[2];
	struct bps_fw_ds4 ds4[3];
	/* Full size, the three reductions, two images for the registration */
	struct bps_fw_round_clamp round_clamp[6];
};
static_assert(sizeof(struct bps_fw_settings) == 684);
static_assert(offsetof(struct bps_fw_settings, green) == 0xa0);
static_assert(offsetof(struct bps_fw_settings, demosaic) == 0x108);
static_assert(offsetof(struct bps_fw_settings, noise) == 0x1b8);
static_assert(offsetof(struct bps_fw_settings, round_clamp) == 0x21c);

/* -----------------------------------------------------------------------------
 * Stripes
 *
 * The line buffers hold 448 pixels. There are two passes: the first one writes
 * the full image and DS4, the second one reduces DS4 to DS16 and DS64.
 */

enum bps_crop {
	BPS_CROP_RGB_L,
	BPS_CROP_RGB_C,
	BPS_CROP_PRE_FULL_L,
	BPS_CROP_PRE_FULL_C,
	BPS_CROP_PRE_REDUCED_L,
	BPS_CROP_PRE_REDUCED_C,
	BPS_CROP_PRE_REG_L,
	BPS_CROP_PRE_REG_C,
	BPS_CROP_FULL_L,
	BPS_CROP_FULL_C,
	BPS_CROP_REDUCED_L,
	BPS_CROP_REDUCED_C,
	BPS_CROP_REG_L,
	BPS_CROP_REG_C,
	BPS_CROP_SHADING,
	BPS_NUM_CROPS
};

/* Values of one direction */
struct bps_fw_1d {
	struct ipe_fw_range crop[BPS_NUM_CROPS];
	/* Registration, luma and chroma, and the chroma of the full image */
	struct ipe_fw_scaler scaler[3];
};
static_assert(sizeof(struct bps_fw_1d) == 132);

enum bps_client {
	BPS_CLIENT_FETCH,
	BPS_CLIENT_REDUCED,
	BPS_CLIENT_FULL,
	BPS_CLIENT_GRID_STATS,
	BPS_CLIENT_HIST_STATS,
	BPS_CLIENT_REG,
	BPS_NUM_CLIENTS
};

struct bps_fw_radius {
	__le16 x;
	__le16 y;
	__le32 square;
	__le16 shift;
	__le16 scale;
};

struct bps_fw_stripe {
	struct ipe_fw_range range[BPS_NUM_CLIENTS];
	u8 left_edge;
	u8 right_edge;
	u8 pad0[2];
	struct bps_fw_1d h;
	u8 crop_enable[BPS_NUM_CROPS];
	u8 pad1;
	__le16 pedestal[6];
	struct {
		__le16 cell_l;
		__le16 subgrid_l;
		__le16 offset_l;
		__le16 cell_r;
		__le16 subgrid_r;
		__le16 offset_r;
	} shading;
	struct bps_fw_radius green;
	struct bps_fw_radius bayer_filter;
	struct {
		__le32 x;
		__le32 table_x;
		__le32 x_end;
		__le32 hdr_first;
	} phase;
	__le32 grid_stats[11];
	struct bps_fw_radius noise;
	__le16 face_x;
	__le16 face_y;
	__le16 hdr_first;
	__le16 pad2;
	__le32 hist_stats[4];
	__le32 grid_stats_write[6];
	__le32 qos_pixels;
};
static_assert(sizeof(struct bps_fw_stripe) == 348);
static_assert(offsetof(struct bps_fw_stripe, green) == 0xc8);
static_assert(offsetof(struct bps_fw_stripe, noise) == 0x11c);

struct bps_fw_pass {
	struct ipe_fw_range lines[BPS_NUM_CLIENTS];
	struct bps_fw_1d v;
	__le32 grid_stats_write[4];
	__le16 num_stripes;
	__le16 pad;
	/* Offset from the start of this pass */
	__le32 stripes;
};
static_assert(sizeof(struct bps_fw_pass) == 180);

#define BPS_NUM_PASSES	2

struct bps_fw_stripes {
	__le16 num_stripes;
	__le16 max_stripes;
	__le32 num_passes;
	struct bps_fw_pass passes[BPS_NUM_PASSES];
	__le32 pixels;
	u8 recalculate;
	u8 pad[3];
	struct bps_fw_stripe stripes[];
};
static_assert(sizeof(struct bps_fw_stripes) == 376);

#endif
