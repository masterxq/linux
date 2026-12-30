/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Qualcomm Titan 170 IPE - parameters of the image processing engine
 *
 * The IPE processes YCbCr images from memory to memory in this order: noise
 * reduction, chromatic aberration, conversion to RGB, local tone mapping,
 * colour correction, gamma, 2D colour table, conversion to YCbCr, sharpening,
 * scaler. Without parameters it only scales.
 *
 * The noise reduction works on several sizes of the image: the full one, and with
 * V4L2_PIX_FMT_QCOM_P010_DS as the input the ones with a quarter and with a
 * sixteenth of its width and height, called DS4 and DS16.
 * V4L2_PIX_FMT_QCOM_P010_DS64 adds one more, DS64. A smaller stage hands its
 * result to the next larger one.
 *
 * The temporal filter blends each stage with the result of the frame before. The
 * driver keeps these results. The first frame, and one that follows another size
 * or an error, starts without them.
 *
 * The device that blends several exposures into one image uses the same filter.
 * It keeps the result for the next exposure and only writes the last one. Only
 * the noise reduction, the temporal filter, the motion and the position in the
 * sequence have an effect there.
 *
 * Colours are listed as R, G, B, and values as Y, Cb, Cr.
 */

#ifndef _UAPI_IPE170_CONFIG_H_
#define _UAPI_IPE170_CONFIG_H_

#include <linux/types.h>
#include <linux/media/v4l2-isp.h>

/**
 * enum ipe170_params_block_type - Types of the parameter blocks
 *
 * @IPE170_PARAMS_NOISE_REDUCTION: struct ipe170_params_noise_reduction, stage
 *	of the full size
 * @IPE170_PARAMS_NOISE_REDUCTION_DS4: the same, stage DS4
 * @IPE170_PARAMS_NOISE_REDUCTION_DS16: the same, stage DS16
 * @IPE170_PARAMS_NOISE_REDUCTION_DS64: the same, stage DS64
 * @IPE170_PARAMS_CHROMATIC_ABERRATION: struct ipe170_params_chromatic_aberration
 * @IPE170_PARAMS_YUV_TO_RGB: struct ipe170_params_yuv_to_rgb
 * @IPE170_PARAMS_LOCAL_TONE_MAPPING: struct ipe170_params_local_tone_mapping
 * @IPE170_PARAMS_COLOR_CORRECTION: struct ipe170_params_color_correction
 * @IPE170_PARAMS_GAMMA: struct ipe170_params_gamma
 * @IPE170_PARAMS_COLOR_TABLE: struct ipe170_params_color_table
 * @IPE170_PARAMS_RGB_TO_YUV: struct ipe170_params_rgb_to_yuv
 * @IPE170_PARAMS_SHARPENING: struct ipe170_params_sharpening
 * @IPE170_PARAMS_TEMPORAL_FILTER: struct ipe170_params_temporal_filter, stage of
 *	the full size
 * @IPE170_PARAMS_TEMPORAL_FILTER_DS4: the same, stage DS4
 * @IPE170_PARAMS_TEMPORAL_FILTER_DS16: the same, stage DS16
 * @IPE170_PARAMS_TEMPORAL_FILTER_DS64: the same, stage DS64
 * @IPE170_PARAMS_MOTION: struct ipe170_params_motion
 * @IPE170_PARAMS_SEQUENCE: struct ipe170_params_sequence, only for the device
 *	that blends several exposures, which needs it for each of them
 *
 * A block stays in effect until another one of its type is queued. A block
 * with the V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag is switched off again. The
 * motion and the position in a sequence only apply to the frame that they are
 * queued for.
 *
 * The local tone mapping, the colour correction, the gamma and the colour table
 * need both conversions, otherwise they stay off. The local tone mapping needs
 * the noise reduction of the stage it collects its averages in: DS16
 * from 3840x2160 on, else DS4.
 *
 * The temporal filter works only if it is on in all stages of the noise
 * reduction. If the input has reduced images and the filter is on in the full
 * size alone, it does not use the frame before: it blends the image before and
 * behind the noise reduction, as it does in the first frame. This is for still
 * images.
 */
enum ipe170_params_block_type {
	IPE170_PARAMS_NOISE_REDUCTION,
	IPE170_PARAMS_NOISE_REDUCTION_DS4,
	IPE170_PARAMS_NOISE_REDUCTION_DS16,
	IPE170_PARAMS_NOISE_REDUCTION_DS64,
	IPE170_PARAMS_CHROMATIC_ABERRATION,
	IPE170_PARAMS_YUV_TO_RGB,
	IPE170_PARAMS_LOCAL_TONE_MAPPING,
	IPE170_PARAMS_COLOR_CORRECTION,
	IPE170_PARAMS_GAMMA,
	IPE170_PARAMS_COLOR_TABLE,
	IPE170_PARAMS_RGB_TO_YUV,
	IPE170_PARAMS_SHARPENING,
	IPE170_PARAMS_TEMPORAL_FILTER,
	IPE170_PARAMS_TEMPORAL_FILTER_DS4,
	IPE170_PARAMS_TEMPORAL_FILTER_DS16,
	IPE170_PARAMS_TEMPORAL_FILTER_DS64,
	IPE170_PARAMS_MOTION,
	IPE170_PARAMS_SEQUENCE,
};

/* -----------------------------------------------------------------------------
 * Noise reduction
 */

#define IPE170_NR_LEVELS	17
#define IPE170_NR_RADIAL_FINE	33
#define IPE170_NR_SEGMENTS	8
#define IPE170_NR_TAPS		11
#define IPE170_NR_SCALES	9

/*
 * The names tell what the values are used for in the calculation of the
 * filters. How the hardware combines them is not documented.
 */

/**
 * struct ipe170_nr_curve - Threshold by the level of a pixel
 *
 * @value: Threshold at 17 equidistant levels
 * @slope: Change of the threshold in eight ranges, signed. 11 bit for 10 bit
 *	thresholds and 9 bit for 8 bit thresholds
 * @limit: Limits of the threshold
 */
struct ipe170_nr_curve {
	__u16 value[IPE170_NR_LEVELS];
	__s16 slope[IPE170_NR_SEGMENTS];
	__u16 limit[2];
};

/**
 * struct ipe170_nr_kernel - Symmetric low pass filter
 *
 * The weights are powers of two, only the one of the centre has got a rest.
 *
 * @centre: Exponent of the weight of the centre minus 2, 2 bit
 * @tap: Exponents of the other weights, 2 bit
 * @rest: Rest of the weight of the centre, 4 bit
 */
struct ipe170_nr_kernel {
	__u8 centre;
	__u8 tap[IPE170_NR_TAPS];
	__u8 rest;
};

/**
 * struct ipe170_nr_scale - Scale and offset of a threshold
 *
 * @scale: Factor, unsigned Q4, 6 bit
 * @offset: Offset, signed, 9 or 11 bit
 */
struct ipe170_nr_scale {
	__u16 scale;
	__s16 offset;
};

/**
 * enum ipe170_nr_flags - Switches of a stage
 *
 * The switches for the next smaller stage are ignored if there is none.
 *
 * @IPE170_NR_LUMA: Filter luma
 * @IPE170_NR_CHROMA: Filter chroma
 * @IPE170_NR_RADIAL: Raise the thresholds with the distance from the centre
 * @IPE170_NR_LUMA_REFERENCE: Compare luma with the next smaller stage
 * @IPE170_NR_CHROMA_REFERENCE: Compare chroma with the next smaller stage
 * @IPE170_NR_GREY: Treat pixels without colour separately
 * @IPE170_NR_GREY_BY_LUMA: Greyness depends on luma
 * @IPE170_NR_GREY_BY_CHROMA: Greyness depends on chroma
 * @IPE170_NR_GREY_LUMA: Change the luma filter for grey pixels
 * @IPE170_NR_GREY_CHROMA: Change the chroma filter for grey pixels
 * @IPE170_NR_FILTER2: Second chroma filter
 * @IPE170_NR_FILTER2_GREY: It depends on the greyness
 * @IPE170_NR_FILTER2_REFERENCE: It uses the next smaller stage
 * @IPE170_NR_FILTER2_EDGE: It uses the thresholds in "edge"
 * @IPE170_NR_BLEND_LUMA: Blend luma with the next smaller stage
 * @IPE170_NR_BLEND_CHROMA: Blend chroma with the next smaller stage
 * @IPE170_NR_BLEND_GREY: Weights of the chroma for pixels without colour
 * @IPE170_NR_BLEND_LUMA_SAME: The weights of luma do not depend on the filter
 * @IPE170_NR_BLEND_DETAIL_SAME: The same for the second set of weights
 * @IPE170_NR_BLEND_CHROMA_SAME: The same for chroma
 * @IPE170_NR_NO_BLEND_CURVE: Do not limit the weights of luma
 * @IPE170_NR_INDICATIONS_LUMA: Filter the indications of luma
 * @IPE170_NR_INDICATIONS_CHROMA: Filter the indications of chroma
 * @IPE170_NR_CHROMA_LOWPASS: Low pass for chroma behind the other filters
 * @IPE170_NR_LUMA_LOWPASS: The same for luma
 */
enum ipe170_nr_flags {
	IPE170_NR_LUMA			= 1 << 0,
	IPE170_NR_CHROMA		= 1 << 1,
	IPE170_NR_RADIAL		= 1 << 2,
	IPE170_NR_LUMA_REFERENCE	= 1 << 3,
	IPE170_NR_CHROMA_REFERENCE	= 1 << 4,
	IPE170_NR_GREY			= 1 << 5,
	IPE170_NR_GREY_BY_LUMA		= 1 << 6,
	IPE170_NR_GREY_BY_CHROMA	= 1 << 7,
	IPE170_NR_GREY_LUMA		= 1 << 8,
	IPE170_NR_GREY_CHROMA		= 1 << 9,
	IPE170_NR_FILTER2		= 1 << 10,
	IPE170_NR_FILTER2_GREY		= 1 << 11,
	IPE170_NR_FILTER2_REFERENCE	= 1 << 12,
	IPE170_NR_FILTER2_EDGE		= 1 << 13,
	IPE170_NR_BLEND_LUMA		= 1 << 14,
	IPE170_NR_BLEND_CHROMA		= 1 << 15,
	IPE170_NR_BLEND_GREY		= 1 << 16,
	IPE170_NR_BLEND_LUMA_SAME	= 1 << 17,
	IPE170_NR_BLEND_DETAIL_SAME	= 1 << 18,
	IPE170_NR_BLEND_CHROMA_SAME	= 1 << 19,
	IPE170_NR_NO_BLEND_CURVE	= 1 << 20,
	IPE170_NR_INDICATIONS_LUMA	= 1 << 21,
	IPE170_NR_INDICATIONS_CHROMA	= 1 << 22,
	IPE170_NR_CHROMA_LOWPASS	= 1 << 23,
	IPE170_NR_LUMA_LOWPASS		= 1 << 24,
};

/**
 * struct ipe170_nr_radial - Squared distance from the centre of the image
 *
 * The hardware adds up the distance from pixel to pixel in both directions,
 * squares and adds them, and takes the result as the input of the tables.
 *
 * @x_start: Start at the left edge, signed, 24 bit
 * @y_start: Start at the top edge, signed, 24 bit
 * @x_step: Step of a pixel, signed, 17 bit
 * @y_step: Step of a line, signed, 17 bit
 * @range: Number of bits to drop, 0 to 7
 * @luma: Factors of the luma thresholds for the first and the other filters
 *	by the distance, unsigned Q7, 11 bit
 * @chroma: Factors of the chroma thresholds, as for luma
 */
struct ipe170_nr_radial {
	__s32 x_start;
	__s32 y_start;
	__s32 x_step;
	__s32 y_step;
	__u32 range;
	__u16 luma[2][IPE170_NR_LEVELS];
	__u16 chroma[2][IPE170_NR_LEVELS];
};

/**
 * struct ipe170_nr_grey - Treatment of pixels without colour
 *
 * @chroma_slope: Slope of the greyness by the chroma, 12 bit
 * @chroma_offset: Offset of the greyness by the chroma, signed, 12 bit
 * @luma_slope: Slope of the greyness by the luma, signed, 13 bit
 * @luma_offset: Offset of the greyness by the luma, signed, 11 bit
 * @factor: Weights of the greyness, 8, 8, 8 and 10 bit
 * @threshold: Factors of the three chroma thresholds, 10, 8 and 8 bit
 * @luma_mode: Way to change the luma thresholds, 2 bit
 * @luma_factor: Factors of the luma thresholds, 6 and 7 bit
 */
struct ipe170_nr_grey {
	__u16 chroma_slope;
	__s16 chroma_offset;
	__s16 luma_slope;
	__s16 luma_offset;
	__u16 factor[4];
	__u16 threshold[3];
	__u8 luma_mode;
	__u8 luma_factor[2];
	__u8 reserved[3];
};

/**
 * struct ipe170_nr_filter2 - Second chroma filter
 *
 * @mode: 3 bit
 * @shift: 2 bit
 * @threshold: 4, 4, 5 and 6 bit
 * @edge_mode: 2 bit
 * @edge: 4 and 5 bit
 * @edge2_mode: 2 bit
 * @edge2: 3, 3, 4, 5, 5 and 5 bit
 */
struct ipe170_nr_filter2 {
	__u8 mode;
	__u8 shift;
	__u8 threshold[4];
	__u8 edge_mode;
	__u8 edge[2];
	__u8 edge2_mode;
	__u8 edge2[6];
};

/**
 * struct ipe170_nr_blend - Blending with the next smaller stage
 *
 * The rows belong to rising differences between the stages.
 *
 * @luma: Weights of luma, unsigned Q7, 8 bit
 * @detail: Weights of luma behind the second kernel, unsigned Q7, 8 bit
 * @chroma: Weights of chroma, unsigned Q7, 8 bit
 */
struct ipe170_nr_blend {
	__u8 luma[5][4];
	__u8 detail[5][4];
	__u8 chroma[6][2];
};

/**
 * struct ipe170_nr_indications - Filter of the indications
 *
 * The indications tell the next larger stage how much a pixel was filtered.
 *
 * @luma_size: Size of the luma filter, 1 and 1 bit
 * @luma_mode: 3 bit
 * @luma_shift: 3 bit
 * @luma: Thresholds of luma, 3, 4 and 5 bit
 * @luma2: Second set of thresholds of luma, 3, 4 and 5 bit
 * @chroma_size: Size of the chroma filter, 1 bit
 * @chroma_mode: 3 bit
 * @chroma_shift: 3 bit
 * @chroma: Thresholds of chroma, 3 and 4 bit
 */
struct ipe170_nr_indications {
	__u8 luma_size[2];
	__u8 luma_mode;
	__u8 luma_shift;
	__u8 luma[3];
	__u8 luma2[3];
	__u8 chroma_size;
	__u8 chroma_mode;
	__u8 chroma_shift;
	__u8 chroma[2];
	__u8 reserved;
};

/**
 * struct ipe170_nr_lowpass - Low pass for luma behind the other filters
 *
 * The first part is a filter with a fixed set of kernels, the second one limits
 * its result at four levels of the indications.
 *
 * @kernel: Kernel of the first part, 5 switches it off, 3 bit
 * @strength: 2 and 3 bit
 * @shift: 3 bit
 * @range: Precision of the weights, 2 bit
 * @threshold: 3 bit
 * @level: Levels, 3 bit
 * @weight: Weights at these levels, 5 bit
 * @weight2: The same for the upper three levels, 5 bit
 * @rest: 5 bit
 * @share: 5 bit
 */
struct ipe170_nr_lowpass {
	__u8 kernel;
	__u8 strength[2];
	__u8 shift[2];
	__u8 range;
	__u8 threshold;
	__u8 level[4];
	__u8 weight[4];
	__u8 weight2[3];
	__u8 rest[4];
	__u8 share[2];
	__u8 reserved[8];
};

/**
 * struct ipe170_params_noise_reduction - One stage of the noise reduction
 *
 * @header: Block header, type IPE170_PARAMS_NOISE_REDUCTION or the same with
 *	_DS4, _DS16 or _DS64
 * @flags: Combination of enum ipe170_nr_flags
 * @radial: Strength by the distance from the centre
 * @luma: Thresholds of the luma filter for luma, Cb and Cr by luma. The first
 *	curve has got 10 bit, the others 8 bit
 * @chroma: Thresholds of the chroma filter, as for luma
 * @luma_scale: Changes of the luma thresholds
 * @chroma_scale: Changes of the chroma thresholds
 * @luma_shape: Pixels that are compared for each direction, 24 bit
 * @chroma_shape: The same for the chroma filter, 16 bit
 * @luma_reference: Limits of the difference between the stages for luma, 6 bit
 * @chroma_reference: The same for chroma, 6 bit
 * @luma_gain: Strength of the luma filter, 7 bit
 * @chroma_gain: Strength of the chroma filter, 7 bit
 * @luma_size: Size of both kernels for luma, 3 bit
 * @luma_shift: Rounding of both kernels, 2 bit
 * @chroma_size: Size of the kernel for chroma, 2 bit
 * @chroma_level: Levels for the chroma filter, 8 bit
 * @chroma_slope: Slopes for the chroma filter, 12 bit
 * @kernel: Kernels of the luma filter
 * @grey: Treatment of pixels without colour
 * @filter2: Second chroma filter
 * @blend: Blending with the next smaller stage
 * @indications: Filter of the indications, not for the full size
 * @lowpass_threshold: Limit of the low pass for chroma, 3 bit
 * @lowpass_weight: Weight of the low pass for chroma, 5 bit
 * @luma_lowpass: Low pass for luma
 */
struct ipe170_params_noise_reduction {
	struct v4l2_isp_block_header header;
	__u32 flags;
	struct ipe170_nr_radial radial;
	struct ipe170_nr_curve luma[3];
	struct ipe170_nr_curve chroma[3];
	struct ipe170_nr_scale luma_scale[IPE170_NR_SCALES];
	struct ipe170_nr_scale chroma_scale[IPE170_NR_SCALES];
	__u32 luma_shape[2];
	__u32 chroma_shape[2];
	__u8 luma_reference[2][5];
	__u8 chroma_reference[3][4];
	__u8 luma_gain;
	__u8 chroma_gain;
	__u8 luma_size[2];
	__u8 luma_shift[2];
	__u8 chroma_size;
	__u8 chroma_level[2];
	__u8 reserved[3];
	__u16 chroma_slope[2];
	struct ipe170_nr_kernel kernel[2];
	struct ipe170_nr_grey grey;
	struct ipe170_nr_filter2 filter2;
	struct ipe170_nr_blend blend;
	struct ipe170_nr_indications indications;
	__u8 lowpass_threshold;
	__u8 lowpass_weight;
	__u8 reserved1[2];
	struct ipe170_nr_lowpass luma_lowpass;
} __attribute__((aligned(8)));

/* -----------------------------------------------------------------------------
 * Colours
 */

/**
 * struct ipe170_params_chromatic_aberration - Remove coloured edges
 *
 * @header: Block header, type IPE170_PARAMS_CHROMATIC_ABERRATION
 * @luma: Lowest contrast of an edge in luma, 6 bit
 * @chroma: Lowest step of the chroma at an edge, 10 bit
 * @flatness: Largest activity beside of an edge, 10 bit
 * @saturation: Level that counts as overexposed, 9 bit
 * @second: Look for thin edges as well
 */
struct ipe170_params_chromatic_aberration {
	struct v4l2_isp_block_header header;
	__u16 luma;
	__u16 chroma;
	__u16 flatness;
	__u16 saturation;
	__u16 second;
	__u16 reserved[3];
} __attribute__((aligned(8)));

/**
 * struct ipe170_params_yuv_to_rgb - Conversion from YCbCr to RGB
 *
 * @header: Block header, type IPE170_PARAMS_YUV_TO_RGB
 * @coeff: Matrix with the columns Y, Cb, Cr and the rows as in the hardware,
 *	G, B, R, signed Q10, 13 bit
 * @input_offset: Offset that is subtracted from Y, Cb, Cr, signed, 11 bit
 * @output_offset: Offset that is added to the result, signed, 11 bit
 * @min: Lower limit of the result, 10 bit
 * @max: Upper limit of the result, 10 bit
 */
struct ipe170_params_yuv_to_rgb {
	struct v4l2_isp_block_header header;
	__s16 coeff[3][3];
	__s16 input_offset[3];
	__s16 output_offset[3];
	__u16 min[3];
	__u16 max[3];
	__u16 reserved[3];
} __attribute__((aligned(8)));

/**
 * struct ipe170_params_color_correction - Colour correction matrix
 *
 * @header: Block header, type IPE170_PARAMS_COLOR_CORRECTION
 * @coeff: Matrix with the columns and rows R, G, B, signed, 12 bit
 * @offset: Offset of R, G, B, signed, 11 bit
 * @shift: Number of fractional bits of the matrix minus 7, 0 to 3
 */
struct ipe170_params_color_correction {
	struct v4l2_isp_block_header header;
	__s16 coeff[3][3];
	__s16 offset[3];
	__u16 shift;
	__u16 reserved[3];
} __attribute__((aligned(8)));

#define IPE170_GAMMA_POINTS	257

/**
 * struct ipe170_params_gamma - Tone curve
 *
 * @header: Block header, type IPE170_PARAMS_GAMMA
 * @lut: Output of R, G, B at equidistant inputs, 10 bit. The last point is the
 *	end of the last segment, up to 1024
 */
struct ipe170_params_gamma {
	struct v4l2_isp_block_header header;
	__u16 lut[3][IPE170_GAMMA_POINTS];
	__u16 reserved;
} __attribute__((aligned(8)));

#define IPE170_TABLE_HUES	25
#define IPE170_TABLE_SATURATIONS 16

/**
 * struct ipe170_params_color_table - Changes by hue and saturation
 *
 * @header: Block header, type IPE170_PARAMS_COLOR_TABLE
 * @hue_knee: Hues of the columns, rising, 14 bit
 * @saturation_knee: Saturations of the rows, rising, 12 bit
 * @hue_inverse: 1 / (distance of two hues), 14 bit
 * @saturation_inverse: 1 / (distance of two saturations), 11 bit
 * @hue: Change of the hue, signed, 10 bit
 * @saturation: Change of the saturation, signed, 10 bit
 * @hue_shift: Number of bits to shift the change of the hue, 0 to 5
 * @saturation_shift: The same for the saturation, 0 to 3
 * @ramp: Levels where the effect starts, is complete, starts to end and has
 *	ended, 11 bit
 * @ramp_inverse: 1 / (length of a ramp), 11 bit
 * @boundary: Rest of the effect outside of the ramps, 5 bit
 * @coeff: Weights for the calculation of the luma, 8 bit
 */
struct ipe170_params_color_table {
	struct v4l2_isp_block_header header;
	__u16 hue_knee[IPE170_TABLE_HUES];
	__u16 saturation_knee[IPE170_TABLE_SATURATIONS];
	__u16 hue_inverse[IPE170_TABLE_HUES - 1];
	__u16 saturation_inverse[IPE170_TABLE_SATURATIONS - 1];
	__s16 hue[IPE170_TABLE_HUES][IPE170_TABLE_SATURATIONS];
	__s16 saturation[IPE170_TABLE_HUES][IPE170_TABLE_SATURATIONS];
	__u16 hue_shift;
	__u16 saturation_shift;
	__u16 ramp[4];
	__u16 ramp_inverse[2];
	__u16 boundary;
	__u16 coeff[2];
	__u16 reserved;
} __attribute__((aligned(8)));

/**
 * struct ipe170_params_rgb_to_yuv - Conversion from RGB to YCbCr
 *
 * The chroma can depend on its sign: the first value applies to positive
 * results and the second one to negative ones.
 *
 * @header: Block header, type IPE170_PARAMS_RGB_TO_YUV
 * @luma: Weights of R, G, B, signed Q8, 12 bit
 * @luma_offset: Offset of luma, signed, 11 bit
 * @chroma: Values of the hardware for the chroma, signed Q8, 12 bit
 * @chroma_offset: Offset of Cb and Cr, signed, 11 bit
 */
struct ipe170_params_rgb_to_yuv {
	struct v4l2_isp_block_header header;
	__s16 luma[3];
	__s16 luma_offset;
	__s16 chroma[8];
	__s16 chroma_offset[2];
	__u16 reserved[2];
} __attribute__((aligned(8)));

/* -----------------------------------------------------------------------------
 * Local tone mapping
 */

#define IPE170_LTM_POINTS	65
#define IPE170_LTM_SCALE_POINTS	17
#define IPE170_LTM_MASK_COEFFS	6
#define IPE170_LTM_WEIGHTS	12

/**
 * struct ipe170_params_local_tone_mapping - Local tone mapping
 *
 * The hardware takes the average of 12x9 parts of the image in the small stage.
 * From these it gets a gain for each pixel of the full stage. The brightness of
 * a pixel, l, comes from @luma. The brightness around it, a, is the average of
 * the 3x3 parts of the image next to it, weighted by @weight. The result is,
 * with values of 12 bit::
 *
 *	l + contrast(average(a)) / 1024 * average_scale(l)
 *	  + contrast_scale(l) / 1024 * clamp(l - average(a), threshold)
 *
 * @header: Block header, type IPE170_PARAMS_LOCAL_TONE_MAPPING
 * @luma: Weights of R, G, B, 6 bit, and of their maximum, 7 bit
 * @mask_enable: Smooth the averages with a filter
 * @mask: Exponents of the weights of this filter, 3 bit for the first three
 *	and 2 bit for the others. 0 leaves the pixel out, the first one can't
 *	be 0
 * @local_contrast: Use the curves for the local contrast
 * @contrast_threshold: Threshold of the local contrast, 10 bit
 * @max_ratio: Largest gain, 10 bit
 * @weight: Weights of the parts of the image, 8 bit, in groups of four: the parts
 *	at the sides, at the corners, in the centre and at the sides. The groups
 *	apply to differences from l of 0, 512, 1024, 1536, 2048 and 2560
 * @level: Input level at equidistant inputs, 12 bit
 * @contrast: Gain by the brightness around the pixel, signed, 12 bit
 * @contrast_scale: Scales of the local contrast for positive and negative
 *	differences, signed, 12 bit
 * @average: Curve of the averages, 12 bit
 * @average_scale: Size of this gain by the brightness of the pixel, 12 bit
 * @inverse_gamma: Curve that takes back the gamma of the image, 14 bit
 */
struct ipe170_params_local_tone_mapping {
	struct v4l2_isp_block_header header;
	__u16 luma[4];
	__u16 mask_enable;
	__u16 mask[IPE170_LTM_MASK_COEFFS];
	__u16 local_contrast;
	__u16 contrast_threshold;
	__u16 max_ratio;
	__u8 weight[IPE170_LTM_WEIGHTS][2];
	__u16 level[IPE170_LTM_POINTS];
	__s16 contrast[IPE170_LTM_POINTS];
	__s16 contrast_scale[2][IPE170_LTM_SCALE_POINTS];
	__u16 average[IPE170_LTM_POINTS];
	__u16 average_scale[IPE170_LTM_POINTS];
	__u16 inverse_gamma[IPE170_LTM_POINTS];
	__u16 reserved[3];
} __attribute__((aligned(8)));

/* -----------------------------------------------------------------------------
 * Sharpening
 */

#define IPE170_SHARP_LUT	256
#define IPE170_SHARP_SKIN	17
#define IPE170_SHARP_RADII	3

/**
 * enum ipe170_sharp_flags - Parts of the sharpening
 *
 * @IPE170_SHARP_LAYER1: Fine structures
 * @IPE170_SHARP_LAYER2: Coarse structures
 * @IPE170_SHARP_CONTRAST: Local contrast
 * @IPE170_SHARP_CHROMA: Less gain at coloured edges
 * @IPE170_SHARP_ALIGN: Follow the direction of edges
 * @IPE170_SHARP_SKIN_TONES: Less gain for the tones of skin
 * @IPE170_SHARP_RADIAL: Gain by the distance from the centre
 */
enum ipe170_sharp_flags {
	IPE170_SHARP_LAYER1		= 1 << 0,
	IPE170_SHARP_LAYER2		= 1 << 1,
	IPE170_SHARP_CONTRAST		= 1 << 2,
	IPE170_SHARP_CHROMA		= 1 << 3,
	IPE170_SHARP_ALIGN		= 1 << 4,
	IPE170_SHARP_SKIN_TONES		= 1 << 5,
	IPE170_SHARP_RADIAL		= 1 << 6,
};

/**
 * struct ipe170_sharp_layer - Sharpening of one size of structures
 *
 * The filters are symmetric, only one part of the coefficients is listed. The
 * tables have got the activity or the luma as input.
 *
 * @clamp_max: Upper limit of the detail, signed, 9 bit
 * @clamp_min: Lower limit of the detail, signed, 9 bit
 * @clamp_scale: Reduction of the limits, 8 bit
 * @clamp_shift: The same by the activity, unsigned Q6, 8 bit
 * @median: Use a median filter in front
 * @threshold: Smallest detail by the luma
 * @weight: Weight of the detail by the luma
 * @activity: Correction of the activity by the luma
 * @gain_positive: Gain of bright details by the activity, unsigned Q5
 * @gain_negative: Gain of dark details by the activity, unsigned Q5
 * @gain_weight: Factor of the gain by the luma
 */
struct ipe170_sharp_layer {
	__s16 clamp_max;
	__s16 clamp_min;
	__u8 clamp_scale;
	__u8 clamp_shift;
	__u8 median;
	__u8 reserved;
	__u8 threshold[IPE170_SHARP_LUT];
	__u8 weight[IPE170_SHARP_LUT];
	__u8 activity[IPE170_SHARP_LUT];
	__u8 gain_positive[IPE170_SHARP_LUT];
	__u8 gain_negative[IPE170_SHARP_LUT];
	__u8 gain_weight[IPE170_SHARP_LUT];
};

/**
 * struct ipe170_sharp_radial - Piecewise linear function of the radius
 *
 * @base: Value at the start of each segment, unsigned Q8, 11 bit
 * @slope: Slope of each segment, signed, 12 bit
 * @shift: Number of bits to shift the product with the slope, 5 bit
 */
struct ipe170_sharp_radial {
	__u16 base[IPE170_SHARP_RADII];
	__s16 slope[IPE170_SHARP_RADII];
	__u8 shift[IPE170_SHARP_RADII];
	__u8 reserved;
};

/**
 * struct ipe170_sharp_skin - Range of the tones of skin
 *
 * @hue_min: Lowest hue, unsigned Q8, 10 bit
 * @hue_max: Highest hue, unsigned Q8, 8 bit
 * @luma_min: Lowest luma, 8 bit
 * @luma_max: Highest luma, 8 bit
 * @saturation_min: Lowest saturation at the lowest luma, 8 bit
 * @saturation_max: Highest saturation at the lowest luma, 8 bit
 * @saturation_min_slope: Change of the lowest saturation by the luma, 8 bit
 * @saturation_max_slope: Change of the highest saturation by the luma, 8 bit
 * @boundary: Distance of the transition, 1 to 15
 * @transition: Slope of the transition, 8 bit
 * @transition_neutral: The same towards grey, 8 bit
 */
struct ipe170_sharp_skin {
	__u16 hue_min;
	__u8 hue_max;
	__u8 luma_min;
	__u8 luma_max;
	__u8 saturation_min;
	__u8 saturation_max;
	__u8 saturation_min_slope;
	__u8 saturation_max_slope;
	__u8 boundary;
	__u8 transition;
	__u8 transition_neutral;
};

/**
 * struct ipe170_params_sharpening - Sharpening
 *
 * @header: Block header, type IPE170_PARAMS_SHARPENING
 * @flags: Combination of enum ipe170_sharp_flags
 * @radius: Squared distances from the centre where the segments of the radial
 *	functions start, 12 bit
 * @radius_shift: Number of bits to drop from the squared distance, 5 bit
 * @radius_weight: Correction of the pixel shape, unsigned Q6, 7 bit
 * @high_pass1: High pass of the first layer, signed: eight values with 10 bit,
 *	one with 11 and one with 12 bit
 * @low_pass1: Low pass of the first layer, as for the high pass
 * @activity1: Band pass for the activity of the first layer, signed: four
 *	values with 8 bit, one with 9 and one with 10 bit
 * @high_pass2: High pass of the second layer, as for the band pass
 * @low_pass2: Low pass of the second layer, as for the band pass
 * @activity2: Band pass for the activity of the second layer, as for the first
 * @layer: Tables and limits of both layers
 * @normalization: Strength of the correction of the activity, unsigned Q4,
 *	5 bit
 * @total_max: Upper limit of the sum of both layers, 8 bit
 * @total_scale: Factor of the sum, unsigned Q5, 8 bit
 * @contrast_positive: Local contrast of bright structures
 * @contrast_negative: Local contrast of dark structures
 * @chroma_positive: Gain of bright details by the chroma gradient
 * @chroma_negative: Gain of dark details by the chroma gradient
 * @smooth_threshold: Smallest strength of an edge for its alignment, 13 bit
 * @smooth_shift: 0 to 8
 * @corner_threshold: Largest strength of a corner, unsigned Q10, 16 bit
 * @smooth_strength: Strength of the alignment, unsigned Q10, 10 bit
 * @radial_gain: Gain by the radius
 * @radial_activity: Correction of the activity by the radius
 * @skin: Range of the tones of skin
 * @skin_gain: Gain by the similarity with skin
 * @skin_activity: Correction of the activity by the similarity with skin
 * @median_blend: Weights of the median, unsigned Q4, 4 bit
 */
struct ipe170_params_sharpening {
	struct v4l2_isp_block_header header;
	__u32 flags;
	__u16 radius[IPE170_SHARP_RADII];
	__u8 radius_shift;
	__u8 radius_weight;
	__s16 high_pass1[10];
	__s16 low_pass1[10];
	__s16 activity1[6];
	__s16 high_pass2[6];
	__s16 low_pass2[6];
	__s16 activity2[6];
	struct ipe170_sharp_layer layer[2];
	__u8 normalization;
	__u8 total_max;
	__u8 total_scale;
	__u8 smooth_shift;
	__u8 contrast_positive[IPE170_SHARP_LUT];
	__u8 contrast_negative[IPE170_SHARP_LUT];
	__u8 chroma_positive[IPE170_SHARP_LUT];
	__u8 chroma_negative[IPE170_SHARP_LUT];
	__u16 smooth_threshold;
	__u16 corner_threshold;
	__u16 smooth_strength;
	struct ipe170_sharp_radial radial_gain;
	struct ipe170_sharp_radial radial_activity;
	struct ipe170_sharp_skin skin;
	__u8 skin_gain[IPE170_SHARP_SKIN];
	__u8 skin_activity[IPE170_SHARP_SKIN];
	__u8 median_blend[2];
	__u8 reserved[2];
} __attribute__((aligned(8)));

/* -----------------------------------------------------------------------------
 * Temporal filter
 */

#define IPE170_TF_LEVELS	17
#define IPE170_TF_SEGMENTS	8
#define IPE170_TF_POINTS	9
#define IPE170_TF_RADII		16

/**
 * enum ipe170_tf_flags - Switches of a stage
 *
 * @IPE170_TF_INDICATIONS: Use the motion that the next smaller stage has found.
 *	Ignored in the smallest stage
 * @IPE170_TF_INDICATIONS_FIRST: They take precedence over the own result
 * @IPE170_TF_GHOST_LUMA: Look for motion in luma
 * @IPE170_TF_GHOST_CHROMA: Look for motion in chroma
 * @IPE170_TF_SMEAR: Look for low contrast that moves
 * @IPE170_TF_DECIDE_LUMA: Compare luma behind the noise reduction
 * @IPE170_TF_DECIDE_CHROMA: Compare chroma behind the noise reduction
 * @IPE170_TF_RADIAL: Raise the thresholds with the distance from the centre
 * @IPE170_TF_NOISE_BY_LUMA: The expected noise depends on luma
 * @IPE170_TF_NOISE_BY_CHROMA: The expected noise depends on chroma
 * @IPE170_TF_REFLECT: Mirror the image at its edges
 * @IPE170_TF_COMPARE_CHROMA: Compare more pixels of chroma
 * @IPE170_TF_RANK: Rank filter for the similarity
 * @IPE170_TF_LOWPASS: Low pass for the similarity
 * @IPE170_TF_EDGE: Treat edges separately
 * @IPE170_TF_INVERT: Exchange the weights of both images
 * @IPE170_TF_DITHER_LUMA: Dither luma
 * @IPE170_TF_DITHER_CB: Dither Cb
 * @IPE170_TF_DITHER_CR: Dither Cr
 * @IPE170_TF_INPUT_REDUCED: Blend the image behind the noise reduction
 * @IPE170_TF_NO_REFERENCE: Blend the image before and behind the noise
 *	reduction instead of the one of the frame before
 * @IPE170_TF_SAME_WEIGHTS: Only use the first set of weights
 * @IPE170_TF_COPY: Don't filter, only keep the image for the next frame. All
 *	other values are ignored
 */
enum ipe170_tf_flags {
	IPE170_TF_INDICATIONS		= 1 << 0,
	IPE170_TF_INDICATIONS_FIRST	= 1 << 1,
	IPE170_TF_GHOST_LUMA		= 1 << 2,
	IPE170_TF_GHOST_CHROMA		= 1 << 3,
	IPE170_TF_SMEAR			= 1 << 4,
	IPE170_TF_DECIDE_LUMA		= 1 << 5,
	IPE170_TF_DECIDE_CHROMA		= 1 << 6,
	IPE170_TF_RADIAL		= 1 << 7,
	IPE170_TF_NOISE_BY_LUMA		= 1 << 8,
	IPE170_TF_NOISE_BY_CHROMA	= 1 << 9,
	IPE170_TF_REFLECT		= 1 << 10,
	IPE170_TF_COMPARE_CHROMA	= 1 << 11,
	IPE170_TF_RANK			= 1 << 12,
	IPE170_TF_LOWPASS		= 1 << 13,
	IPE170_TF_EDGE			= 1 << 14,
	IPE170_TF_INVERT		= 1 << 15,
	IPE170_TF_DITHER_LUMA		= 1 << 16,
	IPE170_TF_DITHER_CB		= 1 << 17,
	IPE170_TF_DITHER_CR		= 1 << 18,
	IPE170_TF_INPUT_REDUCED		= 1 << 19,
	IPE170_TF_NO_REFERENCE		= 1 << 20,
	IPE170_TF_SAME_WEIGHTS		= 1 << 21,
	IPE170_TF_COPY			= 1 << 22,
};

/**
 * enum ipe170_tf_mask - Filter for the indications
 *
 * @IPE170_TF_MASK_OFF: No filter
 * @IPE170_TF_MASK_SMALL: Small neighbourhood
 * @IPE170_TF_MASK_LARGE: Large neighbourhood
 */
enum ipe170_tf_mask {
	IPE170_TF_MASK_OFF,
	IPE170_TF_MASK_SMALL,
	IPE170_TF_MASK_LARGE,
};

/**
 * struct ipe170_tf_noise - Expected noise of luma, Cb and Cr by luma
 *
 * @value: Noise at 17 equidistant levels, 12 bit for luma and 10 bit for chroma
 * @slope: Change of the noise by the chroma in eight ranges, signed, 11 bit
 * @max: Upper limit, as for the values
 * @min: Lower limit, as for the values
 * @chroma: Limits of the chroma for the slopes, 9 bit
 */
struct ipe170_tf_noise {
	__u16 value[3][IPE170_TF_LEVELS];
	__s16 slope[3][IPE170_TF_SEGMENTS];
	__u16 max[3];
	__u16 min[3];
	__u16 chroma[3];
};

/**
 * struct ipe170_tf_similarity - Thresholds for the difference of two frames
 *
 * Pixels are similar below the lower threshold and differ above the upper one.
 * Each threshold is a multiple of the noise and an offset. The index is the
 * confidence of the indications, the last value belongs to pixels outside of
 * the reference.
 *
 * @low_offset: Offset of the lower threshold, 5 bit
 * @high_offset: Offset of the upper threshold, 6 bit
 * @low_scale: Factor of the lower threshold, 10 bit
 * @high_scale: Factor of the upper threshold, 11 bit
 * @shift: Number of bits the factors are shifted by, 2 bit
 */
struct ipe170_tf_similarity {
	__u8 low_offset[IPE170_TF_POINTS + 1];
	__u8 high_offset[IPE170_TF_POINTS + 1];
	__u16 low_scale[IPE170_TF_POINTS + 1];
	__u16 high_scale[IPE170_TF_POINTS + 1];
	__u8 shift;
	__u8 reserved[3];
};

/**
 * struct ipe170_tf_weights - Weights for blending, unsigned Q8
 *
 * @similarity: Weights of the frame before by the similarity
 * @similarity2: Second set of these weights
 * @reduced_min: Weight of the image behind the noise reduction, first limit
 * @reduced_max: Second limit of this weight
 * @reduced_slope: Slope of this weight between the limits
 * @constant: Constant weight
 */
struct ipe170_tf_weights {
	__u8 similarity[IPE170_TF_POINTS];
	__u8 similarity2[IPE170_TF_POINTS];
	__u8 reduced_min;
	__u8 reduced_max;
	__u8 reduced_slope;
	__u8 constant;
};

/**
 * struct ipe170_tf_radial - Factors by the squared distance from the centre
 *
 * @x_start: Start at the left edge, signed, 21 bit
 * @y_start: Start at the top edge, signed, 21 bit
 * @x_step: Step of a pixel, 16 bit
 * @y_step: Step of a line, 16 bit
 * @luma: Factors for luma, unsigned Q7
 * @chroma: Factors for chroma, unsigned Q7
 * @luma_shift: Number of bits the factors for luma are shifted by, 1 bit
 * @chroma_shift: The same for chroma, 1 bit
 */
struct ipe170_tf_radial {
	__s32 x_start;
	__s32 y_start;
	__u16 x_step;
	__u16 y_step;
	__u8 luma[IPE170_TF_RADII];
	__u8 chroma[IPE170_TF_RADII];
	__u8 luma_shift;
	__u8 chroma_shift;
	__u8 reserved[2];
};

/**
 * struct ipe170_tf_edge - Second pair of thresholds
 *
 * @low_scale: Factors of the lower threshold for luma and chroma, 5 bit
 * @high_scale: Factors of the upper threshold for luma and chroma, 6 bit
 * @low_offset: Offsets of the lower threshold for luma and chroma, 10 bit
 * @high_offset: Offsets of the upper threshold for luma and chroma, 12 bit
 */
struct ipe170_tf_edge {
	__u8 low_scale[2];
	__u8 high_scale[2];
	__u16 low_offset[2];
	__u16 high_offset[2];
};

/**
 * struct ipe170_tf_blocks - Check of whole blocks for motion
 *
 * The stage is divided into blocks. The driver changes their number if the
 * blocks would get too small or too large for the hardware, and switches the
 * check off if they can't be processed. Only for DS4 and DS16.
 *
 * @num_x: Number of blocks in a line, 1 to 10. 0 switches the check off
 * @num_y: Number of blocks in a column, 1 to 8
 * @threshold: Threshold, 6 bit
 * @dead_zone: Dead zone, 2 bit
 */
struct ipe170_tf_blocks {
	__u8 num_x;
	__u8 num_y;
	__u8 threshold;
	__u8 dead_zone;
};

/**
 * struct ipe170_params_temporal_filter - One stage of the temporal filter
 *
 * @header: Block header, type IPE170_PARAMS_TEMPORAL_FILTER or the same with
 *	_DS4, _DS16 or _DS64
 * @flags: Combination of enum ipe170_tf_flags
 * @radial: Thresholds by the distance from the centre
 * @noise: Expected noise
 * @luma: Thresholds for luma
 * @chroma: Thresholds for chroma
 * @edge: Thresholds for edges
 * @luma_weights: Weights for luma
 * @chroma_weights: Weights for chroma
 * @blocks: Check of whole blocks
 * @blend_mode: Way to combine the weights, 3 bit
 * @luma_compare: Pixels of luma that are compared, 2 bit
 * @confidence: Confidence of the pixels outside of the reference, 4 bit
 * @confidence_loss: Value the confidence of the indications is lowered by, 16
 *	keeps it, 5 bit
 * @erode: Erosion of the indications, enum ipe170_tf_mask
 * @dilate: Dilation of the indications, enum ipe170_tf_mask
 * @start_weight: Weight of the image behind the noise reduction in the first
 *	frame, as the share of the way from the first to the second limit in
 *	percent. Not used if only the filter of the full size is on
 */
struct ipe170_params_temporal_filter {
	struct v4l2_isp_block_header header;
	__u32 flags;
	struct ipe170_tf_radial radial;
	struct ipe170_tf_noise noise;
	struct ipe170_tf_similarity luma;
	struct ipe170_tf_similarity chroma;
	struct ipe170_tf_edge edge;
	struct ipe170_tf_weights luma_weights;
	struct ipe170_tf_weights chroma_weights;
	struct ipe170_tf_blocks blocks;
	__u8 blend_mode;
	__u8 luma_compare;
	__u8 confidence;
	__u8 confidence_loss;
	__u8 erode;
	__u8 dilate;
	__u8 start_weight;
	__u8 reserved;
} __attribute__((aligned(8)));

/* -----------------------------------------------------------------------------
 * Several frames
 */

/* The positions in struct ipe170_params_motion are parts of this size */
#define IPE170_MOTION_WIDTH		8192
#define IPE170_MOTION_HEIGHT		6144

#define IPE170_MOTION_COEFFS		8
#define IPE170_MOTION_CONFIDENCE	256

/**
 * struct ipe170_params_motion - Movement of the camera between two frames
 *
 * A matrix with the lines (m0 m1 m2), (m3 m4 m5) and (m6 m7 1) maps the position
 * (x, y, 1) of a pixel to (u, v, w), and (u / w, v / w) is where to find the same
 * object: in the frame before for the temporal filter, and in the frame that is
 * added when several exposures are blended. The positions count from the centre
 * of the image. The image has the width IPE170_MOTION_WIDTH and the height
 * IPE170_MOTION_HEIGHT, whatever its size in pixels is.
 *
 * Each element is mantissa * 2^(exponent - 15), so that 1 is 0x4000 * 2^(1 - 15).
 *
 * @header: Block header, type IPE170_PARAMS_MOTION
 * @mantissa: Mantissas of the elements
 * @exponent: Exponents of the elements, -32 to 31
 * @confidence: How far to trust the frame before, 0 to IPE170_MOTION_CONFIDENCE.
 *	With 0 the temporal filter does not use it
 */
struct ipe170_params_motion {
	struct v4l2_isp_block_header header;
	__s16 mantissa[IPE170_MOTION_COEFFS];
	__s8 exponent[IPE170_MOTION_COEFFS];
	__u16 confidence;
	__u16 reserved[3];
} __attribute__((aligned(8)));

/**
 * enum ipe170_sequence_position - Position of a frame in a sequence
 *
 * @IPE170_SEQUENCE_FIRST: Start a new sequence. What is left of the one before
 *	is dropped
 * @IPE170_SEQUENCE_MIDDLE: Blend the frame with the result of the ones before
 * @IPE170_SEQUENCE_LAST: The same, and write the result. Only this frame needs
 *	an output buffer
 */
enum ipe170_sequence_position {
	IPE170_SEQUENCE_FIRST,
	IPE170_SEQUENCE_MIDDLE,
	IPE170_SEQUENCE_LAST,
};

/**
 * struct ipe170_params_sequence - Sequence of frames that are blended into one
 *
 * @header: Block header, type IPE170_PARAMS_SEQUENCE
 * @position: Position of the frame, enum ipe170_sequence_position
 */
struct ipe170_params_sequence {
	struct v4l2_isp_block_header header;
	__u32 position;
	__u32 reserved;
} __attribute__((aligned(8)));

/* Size of a buffer with all blocks */
#define IPE170_PARAMS_MAX_SIZE						\
	(4 * sizeof(struct ipe170_params_noise_reduction) +		\
	 sizeof(struct ipe170_params_chromatic_aberration) +		\
	 sizeof(struct ipe170_params_yuv_to_rgb) +			\
	 sizeof(struct ipe170_params_local_tone_mapping) +		\
	 sizeof(struct ipe170_params_color_correction) +		\
	 sizeof(struct ipe170_params_gamma) +				\
	 sizeof(struct ipe170_params_color_table) +			\
	 sizeof(struct ipe170_params_rgb_to_yuv) +			\
	 sizeof(struct ipe170_params_sharpening) +			\
	 4 * sizeof(struct ipe170_params_temporal_filter) +		\
	 sizeof(struct ipe170_params_motion) +				\
	 sizeof(struct ipe170_params_sequence))

#endif /* _UAPI_IPE170_CONFIG_H_ */
