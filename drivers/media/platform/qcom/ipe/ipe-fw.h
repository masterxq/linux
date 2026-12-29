/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qualcomm Titan 170 IPE - memory layout of the frame packets
 *
 * The camera processor (ICP) reads these structures. All members are little
 * endian. Coordinates count pixels of the plane they belong to and ranges
 * include their last pixel.
 */

#ifndef __QCOM_IPE_FW_H__
#define __QCOM_IPE_FW_H__

#include <linux/build_bug.h>
#include <linux/types.h>

/* Stages of the image pyramid, each one four times smaller than the last */
enum ipe_stage {
	IPE_STAGE_FULL,
	IPE_STAGE_DS4,
	IPE_STAGE_DS16,
	IPE_STAGE_DS64,
	IPE_NUM_STAGES
};

enum ipe_image {
	IPE_IN_FULL,
	IPE_IN_DS4,
	IPE_IN_DS16,
	IPE_IN_DS64,
	IPE_IN_REF_FULL,
	IPE_IN_REF_DS4,
	IPE_IN_REF_DS16,
	IPE_IN_REF_DS64,
	IPE_OUT_DISPLAY,
	IPE_OUT_VIDEO,
	IPE_OUT_REF_FULL,
	IPE_OUT_REF_DS4,
	IPE_OUT_REF_DS16,
	IPE_OUT_REF_DS64,
	IPE_NUM_IMAGES
};

enum ipe_format {
	IPE_FMT_NONE = 0,
	IPE_FMT_PDI10 = 9,
	IPE_FMT_PD10 = 10,
	IPE_FMT_INDICATIONS = 12,
	IPE_FMT_REFINEMENT = 13,
	IPE_FMT_UBWC_TP10 = 14,
	IPE_FMT_UBWC_NV12 = 15,
	IPE_FMT_UBWC_NV12_4R = 16,
	IPE_FMT_UBWC_P010 = 17,
	IPE_FMT_TP10 = 18,
	IPE_FMT_P010 = 19,
	IPE_FMT_NV12 = 20,
	/* Unpacked pixels between the blocks, only used by the stripe layout */
	IPE_FMT_INTERNAL = 30,
};

/* -----------------------------------------------------------------------------
 * CONFIG_IO
 */

struct ipe_fw_layout {
	__le32 stride;
	__le32 lines;
};

struct ipe_fw_image {
	__le32 format;
	__le32 width;
	__le32 height;
	__le32 bayer_order;
	__le32 msb_aligned;
	__le32 yuv422_order;
	__le32 byte_swap;
	__le32 ubwc_version;
	__le32 ubwc_lossy;
	__le32 ubwc_limit;
	__le32 ubwc_threshold[2];
	__le32 alpha;
	struct ipe_fw_layout plane[2];
	struct ipe_fw_layout meta[2];
};

struct ipe_fw_config_io {
	struct ipe_fw_image images[IPE_NUM_IMAGES];
	__le32 margin_width;
	__le32 margin_height;
	__le32 secure;
	/* Largest enlargement by the image warping, Q16 */
	__le32 max_upscale;
	__le32 max_batch;
};
static_assert(sizeof(struct ipe_fw_config_io) == 1196);

/* -----------------------------------------------------------------------------
 * FRAME_PROCESS
 */

struct ipe_fw_buffer {
	__le32 plane[2];
	__le32 meta[2];
};

struct ipe_fw_frame_set {
	struct ipe_fw_buffer buffers[IPE_NUM_IMAGES];
	/* Offsets of the program lists of the two image warping units */
	__le32 warp[2];
};

#define IPE_FW_MAX_BATCH	16

struct ipe_fw_frame {
	__le32 stripes;
	__le32 settings;
	/* Images passed between the stages */
	__le32 scratch;
	__le32 scratch_size;
	__le32 ubwc_stats;
	__le32 ubwc_stats_size;
	/* The firmware writes its register programs here */
	__le32 programs;
	__le32 programs_size;
	__le32 num_cores;
	__le32 target_time_ns;
	/* All offsets of program lists count from here */
	__le32 list_base;
	__le32 list_pre_ltm;
	__le32 list_post_ltm;
	__le32 list_anr[IPE_NUM_STAGES];
	__le32 list_tf[IPE_NUM_STAGES];
	__le32 request;
	__le32 num_frame_sets;
	struct ipe_fw_frame_set sets[IPE_FW_MAX_BATCH];
};
static_assert(sizeof(struct ipe_fw_frame) == 3804);

enum ipe_program_type {
	IPE_PROG_WARP1 = 9,
	IPE_PROG_WARP2 = 10,
	IPE_PROG_LTM = 11,
	IPE_PROG_GAMMA = 12,
	IPE_PROG_LUT2D = 13,
	IPE_PROG_ASF = 14,
	IPE_PROG_GRAIN = 15,
	IPE_PROG_ANR = 18,
	IPE_PROG_TF = 19,
	IPE_PROG_REGISTERS = 20,
	IPE_PROG_SKIP = 255,
};

struct ipe_fw_program {
	__le32 addr;
	/* Size in bytes minus one */
#define IPE_FW_PROGRAM_LEN(bytes)	(((bytes) - 1) << 12)
	__le32 len;
	__le32 type;
	__le32 id;
	__le32 single_register;
	__le32 internal;
};

struct ipe_fw_program_list {
	__le32 allocator;
	__le32 num;
	struct ipe_fw_program programs[];
};

/* -----------------------------------------------------------------------------
 * Settings, one copy per frame
 *
 * They tell the firmware what the register programs contain: which blocks are
 * enabled and the values that depend on the position of a stripe.
 */

struct ipe_fw_window {
	__le32 full_width;
	__le32 full_height;
	__le32 left;
	__le32 top;
	__le32 width;
	__le32 height;
};

#define IPE_WARP_TAPS	3
#define IPE_WARP_PHASES	16
#define IPE_WARP_TAP_MASK	GENMASK(13, 0)

struct ipe_fw_warp {
	struct ipe_fw_window zoom;
	struct ipe_fw_window ife_zoom;
	__le32 bilinear;
	__le32 invalid_interpolate;
	__le32 invalid_y;
	__le32 invalid_cb;
	__le32 invalid_cr;
	__le32 output_8bit;
	/* Weights of the interpolation, Q12, by distance in 1/32 pixel */
	__le16 taps[IPE_WARP_TAPS][IPE_WARP_PHASES];
	__le32 shift_x;
	__le32 shift_y;
	__le32 grid_enable;
	__le32 perspective_enable;
	__le32 perspective_m;
	__le32 perspective_n;
};
static_assert(sizeof(struct ipe_fw_warp) == 192);

struct ipe_fw_anr {
	__le32 enable;
	__le32 bypass_luma;
	__le32 bypass_chroma;
	__le32 bypass_filter2;
	__le32 bypass_cylpf;
	__le32 lnr_x_start;
	__le32 lnr_x_inc;
	__le32 lnr_y_start;
	__le32 lnr_y_ext_start;
	__le32 lnr_y_inc;
	__le32 lnr_y_ext_inc;
	__le32 lnr_radius_range;
	__le32 lnr_radial_shape;
	__le32 dither_seed;
};
static_assert(sizeof(struct ipe_fw_anr) == 56);

#define IPE_TF_CURVE	9

struct ipe_fw_tf {
	__le32 enable;
	__le32 invalid_ref;
	__le32 disable_ind_out;
	__le32 disable_ind_use;
	__le32 disable_luma_ghost;
	__le32 disable_chroma_ghost;
	__le32 smear;
	__le32 anr_decision_y;
	__le32 anr_decision_c;
	__le32 lnr_enable;
	__le32 noise_by_luma;
	__le32 noise_by_chroma;
	__le32 pad_reflect;
	__le32 sad_y_mode;
	__le32 sad_c_5x3;
	__le32 lnr_shift_y;
	__le32 lnr_shift_c;
	__le32 is_dci;
	__le32 ind_dominate;
	__le32 fs_rank_filter;
	__le32 fs_lpf;
	__le32 oof_ind_from;
	__le32 same_blend;
	__le32 fs_free_shift_y;
	__le32 fs_free_shift_c;
	__le32 oof_confidence;
	__le32 blend_mode;
	__le32 ind_decrease_enable;
	__le32 ind_decrease;
	__le32 invert_weights;
	__le32 dither_y;
	__le32 dither_cb;
	__le32 dither_cr;
	__le32 anr_as_input;
	__le32 input_as_ref;
	__le32 erode;
	__le32 dilate;
	__le32 seed;
	__le32 lnr_start_h;
	__le32 lnr_start_v;
	__le32 lnr_scale_h;
	__le32 lnr_scale_v;
	__le32 confidence_enable;
	__le32 confidence;
	__le32 a1_y[IPE_TF_CURVE];
	__le32 a1_c[IPE_TF_CURVE];
	__le32 a4_y[IPE_TF_CURVE];
	__le32 a4_c[IPE_TF_CURVE];
	__le32 a2_min_y;
	__le32 a2_min_c;
	__le32 a2_max_y;
	__le32 a2_max_c;
	__le32 a2_slope_y;
	__le32 a2_slope_c;
};
static_assert(sizeof(struct ipe_fw_tf) == 344);

struct ipe_fw_rounding {
	__le32 luma;
	__le32 chroma;
};

struct ipe_fw_ds4 {
	__le32 coeff7;
	__le32 coeff16;
	__le32 coeff25;
	struct ipe_fw_rounding rounding;
};

struct ipe_fw_ltm {
	__le32 enable;
	__le32 inverse_gamma_enable;
	__le32 la_enable;
	__le32 mask_enable;
	__le32 dc_bin_init;
	__le32 rgb2y[4];
	__le32 lce_threshold;
	__le32 y_ratio_max;
	__le32 mask_coeff[6];
	__le32 mask_shift;
	__le32 mask_scale;
	__le32 ds_termination_h;
	__le32 ds_termination_v;
	__le32 collect;
	__le32 apply;
};
static_assert(sizeof(struct ipe_fw_ltm) == 92);

struct ipe_fw_asf {
	__le32 enable;
	__le32 special_effect;
	__le32 special_effect_abs;
	__le32 layer1;
	__le32 layer2;
	__le32 contrast;
	__le32 chroma_gradient;
	__le32 edge_align;
	__le32 skin;
	__le32 radial;
	__le32 neg_abs_y1;
	__le32 sp;
	__le32 face_offset_v;
};
static_assert(sizeof(struct ipe_fw_asf) == 52);

struct ipe_fw_grain {
	__le32 enable;
	__le32 dither_y;
	__le32 dither_c;
	__le32 strength;
	__le32 seed;
	__le32 multiplier;
	__le32 skip_ahead;
};

struct ipe_fw_scaler_rounding {
	__le32 h;
	__le32 v;
};

struct ipe_fw_clamp {
	__le32 luma_min;
	__le32 luma_max;
	__le32 chroma_min;
	__le32 chroma_max;
};

struct ipe_fw_refinement {
	__le32 enable;
	__le32 threshold;
	__le32 dead_zone;
	__le32 x;
	__le32 num_x;
	__le32 size_x;
	__le32 y;
	__le32 num_y;
	__le32 size_y;
};

struct ipe_fw_settings {
	struct ipe_fw_warp warp[2];
	struct ipe_fw_anr anr[IPE_NUM_STAGES];
	struct ipe_fw_tf tf[IPE_NUM_STAGES];
	struct ipe_fw_rounding tf_rounding;
	struct ipe_fw_ds4 ds4[3];
	__le32 cac_enable;
	__le32 cac_second;
	__le32 cac_noise;
	__le32 chroma_cosited;
	__le32 chroma_even;
	__le32 color_conversion;
	struct ipe_fw_ltm ltm;
	__le32 color_correction;
	__le32 gamma;
	__le32 lut2d;
	__le32 chroma_enhancement;
	__le32 chroma_suppression;
	__le32 skin_enhancement;
	struct ipe_fw_asf asf;
	/* Settings of two generations of enlargers, not used here */
	__le32 upscaler[24];
	__le16 upscaler_lite[10];
	struct ipe_fw_grain grain;
	struct ipe_fw_scaler_rounding video_scaler;
	struct ipe_fw_scaler_rounding display_scaler;
	struct ipe_fw_rounding video_rounding;
	struct ipe_fw_rounding display_rounding;
	struct ipe_fw_clamp video_clamp;
	struct ipe_fw_clamp display_clamp;
	struct ipe_fw_refinement refinement[3];
	/* The unit that moves the blocks of a stage: 0 for the input image, 1 for
	 * the reference
	 */
	__le32 refined_warp;
};
static_assert(sizeof(struct ipe_fw_settings) == 2564);
static_assert(offsetof(struct ipe_fw_settings, ltm) == 0x81c);
static_assert(offsetof(struct ipe_fw_settings, asf) == 0x890);
static_assert(offsetof(struct ipe_fw_settings, video_clamp) == 0x974);

/* -----------------------------------------------------------------------------
 * Stripes
 *
 * The line buffers of a core hold 336 pixels. Wider images are processed in
 * vertical stripes from right to left. The values of the vertical direction
 * are the same for all stripes of a pass.
 */

struct ipe_fw_range {
	__le16 first;
	__le16 last;
};

struct ipe_fw_scaler {
	__le32 phase_init;
	__le32 phase_step;
	__le16 enable;
	__le16 input;
	__le16 output;
	__le16 pixel_offset;
	__le16 interp_reso;
	__le16 rounding_v;
	__le16 rounding_h;
	__le16 pad;
};

struct ipe_fw_anr_1d {
	__le16 cnr_offset;
	struct ipe_fw_range pdi_in;
	struct ipe_fw_range pdi_out;
	__le16 lnr_start;
	__le32 cylpf_lg_start;
};

enum ipe_crop {
	IPE_CROP_REF_L,
	IPE_CROP_REF_C,
	IPE_CROP_PRE_DS4_L,
	IPE_CROP_PRE_DS4_C,
	IPE_CROP_DS4_L,
	IPE_CROP_DS4_C,
	IPE_CROP_CHROMA_UP_L,
	IPE_CROP_CHROMA_UP_C,
	/* Behind here a crop needs both directions to be enabled */
	IPE_CROP_PRE_VIDEO_L,
	IPE_CROP_PRE_VIDEO_C,
	IPE_CROP_PRE_DISPLAY_L,
	IPE_CROP_PRE_DISPLAY_C,
	IPE_CROP_VIDEO_L,
	IPE_CROP_VIDEO_C,
	IPE_CROP_DISPLAY_L,
	IPE_CROP_DISPLAY_C,
	IPE_CROP_UPSCALER,
	IPE_NUM_CROPS
};

/* Values of one direction */
struct ipe_fw_1d {
	struct {
		__le16 input;
		__le16 output;
		__le16 preload;
		__le16 pad;
		__le32 phase_init;
		__le32 phase_step;
	} upscaler;
	struct {
		__le16 enable;
		__le16 output;
		__le16 index_offset;
		__le16 rounding;
		__le32 phase;
	} chroma_up;
	struct {
		__le16 enable;
		__le16 ds_enable;
		__le16 ds_l_in;
		__le16 ds_l_out;
		__le16 ds_skip;
		__le16 ds_start;
		__le32 ds_phase_init;
		__le32 ds_phase_step;
		__le16 ds_q2;
		__le16 ds_input;
		__le16 first_cell;
		__le16 first_offset;
		__le16 clear;
		__le16 conv_first_cell;
		__le16 conv_last_cell;
		__le16 x_start;
		__le16 x_end;
		__le16 pad;
	} ltm_collect;
	struct {
		__le16 cell_size;
		__le16 inv_cell_size;
		__le16 first_cell;
		__le16 first_offset;
		__le16 first_weight;
		__le16 pad;
	} ltm_apply;
	struct ipe_fw_anr_1d anr;
	struct {
		struct ipe_fw_range input;
		struct ipe_fw_range ref;
		struct ipe_fw_range indications;
	} tf;
	/* Video and display, luma and chroma each */
	struct ipe_fw_scaler scaler[2][2];
	struct ipe_fw_range crop[IPE_NUM_CROPS];
};
static_assert(sizeof(struct ipe_fw_1d) == 272);

/* Pixel or line ranges of the memory clients */
enum ipe_client {
	IPE_CLIENT_FETCH,
	IPE_CLIENT_REF,
	IPE_CLIENT_PDI_IN,
	IPE_CLIENT_TFI_IN,
	IPE_CLIENT_DISPLAY,
	IPE_CLIENT_VIDEO,
	IPE_CLIENT_DS4,
	IPE_CLIENT_REF_OUT,
	IPE_CLIENT_TFI_OUT,
	IPE_CLIENT_PDI_OUT,
	IPE_NUM_CLIENTS
};

struct ipe_fw_stripe {
	struct ipe_fw_range range[IPE_NUM_CLIENTS];
	/* First and last stripe of the image, and of the refinement data */
	u8 left_edge;
	u8 right_edge;
	u8 tfi_left_edge;
	u8 tfi_right_edge;
	struct ipe_fw_1d h;
	struct ipe_fw_anr_1d anr_x;
	struct ipe_fw_anr_1d anr_y;
	__le32 anr_dither_seed;
	__le32 dcus_dither_seed;
	__le32 anr_lg_y_ext_start;
	__le16 pdi_pack_phase;
	struct ipe_fw_range pdi_pack;
	__le16 pad0;
	__le32 pdi_fetch;
	__le32 tfi_fetch;
	__le32 use_indications;
	__le16 tr_enable;
	__le16 tr_first;
	__le16 tr_num;
	__le16 tr_block;
	__le32 tf_seed;
	__le32 tf_lnr_h;
	__le32 tf_lnr_v;
	__le32 tf_input_crop;
	__le32 tf_ref_crop;
	__le32 tf_indications_crop;
	__le32 erode_crop_left;
	__le32 erode_crop_right;
	__le16 ind_up_left;
	__le16 ind_up_right;
	__le16 ind_up_top;
	__le16 ind_up_bottom;
	__le32 ind_up_crop_left;
	__le32 ind_up_crop_right;
	struct ipe_fw_range erode_v;
	struct ipe_fw_range dilate_v;
	__le32 tf_ref_in_roi;
	__le32 grain_seed;
	__le16 asf_offset_h;
	__le16 asf_offset_v;
	__le16 asf_radius_shift;
	__le16 asf_radius_scale;
	__le32 asf_radius_init;
	__le16 asf_center_h;
	__le16 asf_center_v;
	__le32 qos_pixels;
	__le32 ltm_collect_shift;
	__le16 tf_window_start;
	u8 crop_enable[IPE_NUM_CROPS];
	u8 pad1;
};
static_assert(sizeof(struct ipe_fw_stripe) == 496);
static_assert(offsetof(struct ipe_fw_stripe, tfi_fetch) == 0x174);
static_assert(offsetof(struct ipe_fw_stripe, asf_offset_h) == 0x1c4);

struct ipe_fw_pass {
	struct ipe_fw_1d v;
	struct {
		__le16 x;
		__le16 y;
		__le16 width;
		__le16 height;
		__le16 enable;
	} zoom[3];
	struct ipe_fw_range lines[IPE_NUM_CLIENTS];
	__le16 ltm_collect;
	__le16 ltm_apply;
	__le16 tf_window_start;
	u8 upscaler_enable;
	u8 pad[3];
	/* Offsets from the start of this pass */
	__le32 formats;
	__le16 num_stripes;
	__le16 pad1;
	__le32 stripes;
};
static_assert(sizeof(struct ipe_fw_pass) == 364);

#define IPE_FW_NUM_FORMATS	7

struct ipe_fw_stripes {
	u8 recalculate;
	u8 pad0;
	__le16 formats[IPE_FW_NUM_FORMATS];
	__le16 num_stripes;
	__le16 max_stripes;
	__le32 num_passes;
	struct ipe_fw_pass passes[IPE_NUM_STAGES];
	__le32 pixels;
	/* Values that the ICP does not need for the features used here */
	u8 pad1[376];
	/*
	 * Blocks of the reduced stages whose motion the temporal filter measures.
	 * The firmware sets up the warp unit of the larger stages with them. The
	 * filter waits forever if nothing takes its results.
	 */
	u8 refinement_enable;
	struct ipe_fw_refinement refinement[IPE_NUM_STAGES];
	u8 pad2[71];
	struct ipe_fw_stripe stripes[];
} __packed __aligned(4);
static_assert(offsetof(struct ipe_fw_stripes, refinement_enable) == 0x744);
static_assert(sizeof(struct ipe_fw_stripes) == 0x81c);

#endif
