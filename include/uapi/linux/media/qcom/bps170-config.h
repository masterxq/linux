/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Qualcomm Titan 170 BPS - parameters of the Bayer processing segment
 *
 * The BPS turns Bayer images into YCbCr images from memory to memory in this
 * order: linearization, defective pixels, channel gains, green imbalance, noise
 * reduction, black level, lens shading, white balance, demosaic, colour
 * correction, tone mapping, gamma, colour conversion, noise reduction in YCbCr,
 * reduced images.
 *
 * Most of the blocks work like those of the VFE and share the structures with
 * them, see vfe170-config.h. Only the type in the header is another one.
 *
 * Bayer channels are listed as R, Gr, Gb, B and colours as R, G, B.
 */

#ifndef _UAPI_BPS170_CONFIG_H_
#define _UAPI_BPS170_CONFIG_H_

#include <linux/types.h>
#include <linux/media/v4l2-isp.h>
#include <linux/media/qcom/vfe170-config.h>

/**
 * enum bps170_params_block_type - Types of the parameter blocks
 *
 * @BPS170_PARAMS_LINEARIZATION: struct vfe170_params_linearization
 * @BPS170_PARAMS_DEFECT_PIXELS: struct bps170_params_defect_pixels
 * @BPS170_PARAMS_CHANNEL_GAIN: struct vfe170_params_channel_gain
 * @BPS170_PARAMS_GREEN_IMBALANCE: struct bps170_params_green_imbalance
 * @BPS170_PARAMS_BAYER_NOISE_REDUCTION: struct
 *	bps170_params_bayer_noise_reduction
 * @BPS170_PARAMS_BLACK_LEVEL: struct vfe170_params_black_level
 * @BPS170_PARAMS_LENS_SHADING: struct vfe170_params_lens_shading
 * @BPS170_PARAMS_WHITE_BALANCE: struct bps170_params_white_balance
 * @BPS170_PARAMS_COLOR_CORRECTION: struct vfe170_params_color_correction
 * @BPS170_PARAMS_TONE_MAPPING: struct vfe170_params_tone_mapping
 * @BPS170_PARAMS_GAMMA: struct vfe170_params_gamma
 * @BPS170_PARAMS_COLOR_CONVERSION: struct vfe170_params_color_conversion
 * @BPS170_PARAMS_NOISE_REDUCTION: struct bps170_params_noise_reduction
 *
 * A block stays in effect until another one of its type is queued. A block
 * with the V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag is switched off again. The
 * demosaic is always on.
 */
enum bps170_params_block_type {
	BPS170_PARAMS_LINEARIZATION,
	BPS170_PARAMS_DEFECT_PIXELS,
	BPS170_PARAMS_CHANNEL_GAIN,
	BPS170_PARAMS_GREEN_IMBALANCE,
	BPS170_PARAMS_BAYER_NOISE_REDUCTION,
	BPS170_PARAMS_BLACK_LEVEL,
	BPS170_PARAMS_LENS_SHADING,
	BPS170_PARAMS_WHITE_BALANCE,
	BPS170_PARAMS_COLOR_CORRECTION,
	BPS170_PARAMS_TONE_MAPPING,
	BPS170_PARAMS_GAMMA,
	BPS170_PARAMS_COLOR_CONVERSION,
	BPS170_PARAMS_NOISE_REDUCTION,
};

/**
 * enum bps170_defect_flags - Options of the defect pixel correction
 *
 * @BPS170_DEFECT_SINGLE: Correct single defective pixels
 * @BPS170_DEFECT_PHASE: Correct phase detection pixels
 * @BPS170_DEFECT_KEEP_HOT: Do not correct pixels that are too bright
 * @BPS170_DEFECT_KEEP_COLD: Do not correct pixels that are too dark
 * @BPS170_DEFECT_CROSS_CHANNEL: Use neighbours of the other colours as well
 * @BPS170_DEFECT_ALONG_EDGE: Correct along of edges
 */
enum bps170_defect_flags {
	BPS170_DEFECT_SINGLE		= 1 << 0,
	BPS170_DEFECT_PHASE		= 1 << 1,
	BPS170_DEFECT_KEEP_HOT		= 1 << 2,
	BPS170_DEFECT_KEEP_COLD		= 1 << 3,
	BPS170_DEFECT_CROSS_CHANNEL	= 1 << 4,
	BPS170_DEFECT_ALONG_EDGE	= 1 << 5,
};

/**
 * struct bps170_params_defect_pixels - Correction of defective pixels
 *
 * Replaces defective pixels, and the pixels a sensor uses for phase detection,
 * by a value estimated from their neighbours.
 *
 * @header: Block header, type BPS170_PARAMS_DEFECT_PIXELS
 * @ratio: Ratios of the white balance gains
 * @flags: Options, see enum bps170_defect_flags
 * @max_ratio: Keep a pixel up to this multiple of its brightest neighbour,
 *	unsigned Q6
 * @min_ratio: Keep a pixel down to this part of its darkest neighbour,
 *	unsigned Q6
 * @black_level: Black level at the input, 12 bit
 * @offset: Tolerances of the comparisons, 14 bit
 * @phase_offset: Tolerances for phase detection pixels, 14 bit
 * @threshold: Smallest correction to be done, 14 bit
 * @saturation: Level that counts as overexposed, 14 bit
 * @left: First column with phase detection pixels, 14 bit
 * @top: First line with phase detection pixels, 14 bit
 * @right: Last column with phase detection pixels, 14 bit
 * @bottom: Last line with phase detection pixels, 14 bit
 * @map: Positions of the phase detection pixels in a block of 64 x 64 pixels,
 *	as in struct vfe170_params_phase_pixels
 */
struct bps170_params_defect_pixels {
	struct v4l2_isp_block_header header;
	struct vfe170_color_ratio ratio;
	__u16 flags;
	__u8 max_ratio;
	__u8 min_ratio;
	__u16 black_level;
	__u16 offset[2];
	__u16 phase_offset[2];
	__u16 threshold;
	__u16 saturation;
	__u16 left;
	__u16 top;
	__u16 right;
	__u16 bottom;
	__u16 reserved[3];
	__u32 map[VFE170_PHASE_MAP_SIZE];
} __attribute__((aligned(8)));

#define BPS170_CURVE_POINTS	65
#define BPS170_RADIAL_SEGMENTS	6

/**
 * struct bps170_radial - Factor by the distance from the centre of the image
 *
 * A piecewise linear function of the squared distance, which the driver scales by
 * the size of the image. Segment n starts at radius[n] with value[n] and changes
 * by slope[n] / 2^shift[n].
 *
 * @radius: Start of the segments, 10 bit, rising
 * @value: Value at the start of each segment, 10 bit, unsigned Q8 for the green
 *	imbalance and unsigned Q9 for the noise reduction
 * @slope: Slope of each segment, signed, 11 bit
 * @shift: Number of fractional bits of the slope, 4 bit
 */
struct bps170_radial {
	__u16 radius[BPS170_RADIAL_SEGMENTS];
	__u16 value[BPS170_RADIAL_SEGMENTS];
	__s16 slope[BPS170_RADIAL_SEGMENTS];
	__u8 shift[BPS170_RADIAL_SEGMENTS];
	__u8 reserved[2];
};

/**
 * enum bps170_green_flags - Parts of the green imbalance correction
 *
 * @BPS170_GREEN_IMBALANCE: Align both greens
 * @BPS170_GREEN_NOISE: Reduce the noise of single pixels
 */
enum bps170_green_flags {
	BPS170_GREEN_IMBALANCE		= 1 << 0,
	BPS170_GREEN_NOISE		= 1 << 1,
};

/**
 * struct bps170_params_green_imbalance - Correction of the green imbalance
 *
 * @header: Block header, type BPS170_PARAMS_GREEN_IMBALANCE
 * @flags: Combination of enum bps170_green_flags
 * @curve: Noise expected at multiples of 1/64 of the full range, unsigned Q2,
 *	14 bit
 * @scale: Factor of the noise for the imbalance, unsigned Q6, 10 bit
 * @strength: Strength of the correction, unsigned Q8, up to 256
 * @max: Largest difference between the greens, 14 bit
 * @noise_scale: Factors of the noise of single pixels, unsigned Q6, 10 bit
 * @noise_strength: Strength of the noise reduction, unsigned Q8, up to 256
 * @radial: Factor of the noise by the distance from the centre
 */
struct bps170_params_green_imbalance {
	struct v4l2_isp_block_header header;
	__u16 flags;
	__u16 curve[BPS170_CURVE_POINTS];
	__u16 scale;
	__u16 strength;
	__u16 max;
	__u16 noise_scale[4];
	__u16 noise_strength;
	struct bps170_radial radial;
	__u16 reserved[4];
} __attribute__((aligned(8)));

/**
 * enum bps170_bayer_flags - Parts of the noise reduction in the Bayer image
 *
 * @BPS170_BAYER_ACTIVITY: Strength by the local activity
 * @BPS170_BAYER_DARK_SMOOTH: Smooth dark areas
 * @BPS170_BAYER_DARK_DESATURATE: Reduce the colour of dark areas
 * @BPS170_BAYER_DIRECTIONAL: Smooth along of edges
 * @BPS170_BAYER_MIN_MAX: Limit a pixel to the range of its neighbours
 * @BPS170_BAYER_CROSS_PLANE: Take the difference of the other colours into
 *	account
 */
enum bps170_bayer_flags {
	BPS170_BAYER_ACTIVITY		= 1 << 0,
	BPS170_BAYER_DARK_SMOOTH	= 1 << 1,
	BPS170_BAYER_DARK_DESATURATE	= 1 << 2,
	BPS170_BAYER_DIRECTIONAL	= 1 << 3,
	BPS170_BAYER_MIN_MAX		= 1 << 4,
	BPS170_BAYER_CROSS_PLANE	= 1 << 5,
};

#define BPS170_BAYER_SEGMENTS		4
#define BPS170_BAYER_ACTIVITY_POINTS	32
#define BPS170_BAYER_DARK_POINTS	42

/**
 * struct bps170_bayer_function - Values of a piecewise linear function
 *
 * @value: Value at the start of each segment, unsigned Q8, 12 bit for the
 *	softness and 9 bit for the part to keep
 * @slope: Slope of each segment, 12 bit for the softness, which can only rise,
 *	and signed with 10 bit for the part to keep
 * @shift: Number of fractional bits of the slope, 4 bit
 */
struct bps170_bayer_function {
	__u16 value[BPS170_BAYER_SEGMENTS];
	__s16 slope[BPS170_BAYER_SEGMENTS];
	__u8 shift[BPS170_BAYER_SEGMENTS];
};

/**
 * struct bps170_params_bayer_noise_reduction - Noise reduction in Bayer
 *
 * An edge preserving filter. It averages a pixel with the neighbours that differ
 * from it by less than the noise expected at its brightness.
 *
 * The names tell what the values are used for in the calculation of the filter.
 * How the hardware combines them is not documented.
 *
 * @header: Block header, type BPS170_PARAMS_BAYER_NOISE_REDUCTION
 * @flags: Combination of enum bps170_bayer_flags
 * @curve: Noise expected at multiples of 1/64 of the full range, unsigned Q2,
 *	up to 511, 512 for the last point
 * @softness: Factor of the noise for R, Gr, Gb, B, unsigned Q8, 12 bit
 * @offset: Offset of the noise for R, Gr, Gb, B, 7 bit
 * @preserve: Part of the noise to keep for R, Gr, Gb, B, unsigned Q8, 9 bit
 * @distance: Weight of the neighbours by their distance, in each row up to 4, 2,
 *	1, 4, 2, 1
 * @match: Number of neighbours that have to match for red and blue and for
 *	green, up to 4
 * @match_pattern: Neighbours that are compared for red and blue, up to 2
 * @min_max_shift: Tolerance of the upper and the lower limit as a power of two,
 *	4 bit
 * @min_max_offset: Tolerance of the limits, 12 bit
 * @min_max_black: Black level for the limits, 12 bit
 * @radius: Squared distances from the centre where the segments of the radial
 *	functions start, 12 bit. The corners are at 4095
 * @radial_softness: Factor of the softness by the distance
 * @radial_preserve: Factor of the part to keep by the distance
 * @level: Levels where the segments of both following functions start, 12 bit
 * @level_preserve: Factor of the part to keep by the level, for red and blue and
 *	for green
 * @activity: Levels of the activity, 13 bit
 * @activity_factor: Strength by the activity, 9 bit
 * @dark: Limits of the dark areas, 12, 8, 8 and 12 bit
 * @dark_factor: Strength by the distance in dark areas, 9 bit
 * @ratio: Ratios of the white balance gains G/R, R/G, G/B, B/G, R/B, B/R,
 *	unsigned Q8, 12 bit
 * @edge_shift: Scale of the edge detection as a power of two, 4 bit
 * @edge_count: Number of neighbours along an edge, up to 16
 * @edge_threshold: Factor of the noise for edges, unsigned Q6, 12 bit
 * @edge_preserve: Part of the noise to keep at edges, unsigned Q6, 7 bit
 * @edge_softness: Factor of the noise along of edges for R, Gr, Gb, B, unsigned
 *	Q8, 12 bit
 */
struct bps170_params_bayer_noise_reduction {
	struct v4l2_isp_block_header header;
	__u16 flags;
	__u16 curve[BPS170_CURVE_POINTS];
	__u16 softness[VFE170_NUM_CH];
	__u16 offset[VFE170_NUM_CH];
	__u16 preserve[VFE170_NUM_CH];
	__u8 distance[3][6];
	__u8 match[2];
	__u8 match_pattern;
	__u8 min_max_shift[2];
	__u8 reserved;
	__u16 min_max_offset;
	__u16 min_max_black;
	__u16 radius[BPS170_BAYER_SEGMENTS];
	struct bps170_bayer_function radial_softness;
	struct bps170_bayer_function radial_preserve;
	__u16 level[BPS170_BAYER_SEGMENTS];
	struct bps170_bayer_function level_preserve[2];
	__u16 activity[3];
	__u16 activity_factor[BPS170_BAYER_ACTIVITY_POINTS];
	__u16 dark[4];
	__u16 dark_factor[BPS170_BAYER_DARK_POINTS];
	__u16 ratio[6];
	__u8 edge_shift;
	__u8 edge_count;
	__u16 edge_threshold;
	__u16 edge_preserve;
	__u16 edge_softness[VFE170_NUM_CH];
	__u16 reserved2[2];
} __attribute__((aligned(8)));

/**
 * struct bps170_params_white_balance - White balance gains
 *
 * @header: Block header, type BPS170_PARAMS_WHITE_BALANCE
 * @gain: Gain for R, G, B, unsigned Q10, 15 bit
 * @reserved: Set to 0
 */
struct bps170_params_white_balance {
	struct v4l2_isp_block_header header;
	__u16 gain[3];
	__u16 reserved;
} __attribute__((aligned(8)));

/**
 * enum bps170_noise_flags - Parts of the noise reduction in YCbCr
 *
 * @BPS170_NOISE_LUMA: Filter luma
 * @BPS170_NOISE_RADIAL: Strength by the distance from the centre
 * @BPS170_NOISE_CHROMA: Filter chroma
 * @BPS170_NOISE_SKIN: Filter the tones of skin
 * @BPS170_NOISE_FINE: Filter fine noise
 * @BPS170_NOISE_LOWPASS: Low pass for chroma
 * @BPS170_NOISE_BLEND: Blend with the image in front of the filters
 * @BPS170_NOISE_BLEND_CHROMA: Weight of the blending by the chroma
 * @BPS170_NOISE_BLEND_SKIN: Weight of the blending by the similarity with skin
 */
enum bps170_noise_flags {
	BPS170_NOISE_LUMA		= 1 << 0,
	BPS170_NOISE_RADIAL		= 1 << 1,
	BPS170_NOISE_CHROMA		= 1 << 2,
	BPS170_NOISE_SKIN		= 1 << 3,
	BPS170_NOISE_FINE		= 1 << 4,
	BPS170_NOISE_LOWPASS		= 1 << 5,
	BPS170_NOISE_BLEND		= 1 << 6,
	BPS170_NOISE_BLEND_CHROMA	= 1 << 7,
	BPS170_NOISE_BLEND_SKIN		= 1 << 8,
};

/**
 * struct bps170_noise_skin - Range of the tones of skin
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
struct bps170_noise_skin {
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

#define BPS170_NOISE_LEVELS	33
#define BPS170_NOISE_POINTS	17
#define BPS170_NOISE_CHROMA_POINTS 25

/**
 * struct bps170_params_noise_reduction - Noise reduction in YCbCr
 *
 * The names tell what the values are used for in the calculation of the filters.
 * How the hardware combines them is not documented.
 *
 * @header: Block header, type BPS170_PARAMS_NOISE_REDUCTION
 * @flags: Combination of enum bps170_noise_flags
 * @radial: Strength by the distance from the centre
 * @luma: Gain of the luma filter at equidistant levels, 6 bit
 * @luma_shift: Scale of this gain as a power of two, 4 bit
 * @chroma: Gain of the chroma filter by Cb and Cr, 6 bit
 * @chroma_low: Lower limits of Cb and Cr for the chroma filter, signed, 8 bit
 * @chroma_gap: Sizes of the steps from there as powers of two, 4 bit
 * @chroma_gain: Gain outside of these limits, 6 bit
 * @chroma_scale: Scale of the chroma filter, 4 bit
 * @fine_threshold: Thresholds of the filter for fine noise, 6 bit
 * @fine_gain: Gains of this filter, 8 bit
 * @fine_level: Second gain of this filter, 6 bit
 * @fine_shift: Scale of this gain as a power of two, 4 bit
 * @blend: Weights of the blending at equidistant levels, 8 bit
 * @blend_shift: Scale of these weights as a power of two, 4 bit
 * @lowpass_threshold: Thresholds of the low pass, 8 bit
 * @lowpass_shift: Scale of the thresholds as a power of two, 4 bit
 * @lowpass: Weights of the low pass, 8 bit
 * @blend_chroma: Weights of the blending by the chroma, 5 bit
 * @blend_limit: Largest weight of the blending, 8 bit
 * @skin_strength: Strength of the filter for skin, 2 bit
 * @skin: Range of the tones of skin
 * @skin_gain: Gain by the similarity with skin, 5 bit
 */
struct bps170_params_noise_reduction {
	struct v4l2_isp_block_header header;
	__u32 flags;
	struct bps170_radial radial;
	__u8 luma[BPS170_NOISE_LEVELS];
	__u8 luma_shift;
	__u8 chroma[BPS170_NOISE_CHROMA_POINTS];
	__s8 chroma_low[2];
	__u8 chroma_gap[2];
	__u8 chroma_gain;
	__u8 chroma_scale;
	__u8 fine_threshold[BPS170_NOISE_POINTS];
	__u8 fine_gain[BPS170_NOISE_POINTS];
	__u8 fine_level[BPS170_NOISE_POINTS];
	__u8 fine_shift;
	__u8 blend[BPS170_NOISE_LEVELS];
	__u8 blend_shift;
	__u8 lowpass_threshold[2];
	__u8 lowpass_shift;
	__u8 lowpass[BPS170_NOISE_POINTS];
	__u8 blend_chroma[BPS170_NOISE_POINTS];
	__u8 blend_limit;
	__u8 skin_strength;
	struct bps170_noise_skin skin;
	__u8 skin_gain[BPS170_NOISE_POINTS];
	__u8 reserved[5];
} __attribute__((aligned(8)));

/* Size of a buffer with all blocks */
#define BPS170_PARAMS_MAX_SIZE						\
	(sizeof(struct vfe170_params_linearization) +			\
	 sizeof(struct bps170_params_defect_pixels) +			\
	 sizeof(struct vfe170_params_channel_gain) +			\
	 sizeof(struct bps170_params_green_imbalance) +			\
	 sizeof(struct bps170_params_bayer_noise_reduction) +		\
	 sizeof(struct vfe170_params_black_level) +			\
	 sizeof(struct vfe170_params_lens_shading) +			\
	 sizeof(struct bps170_params_white_balance) +			\
	 sizeof(struct vfe170_params_color_correction) +		\
	 sizeof(struct vfe170_params_tone_mapping) +			\
	 sizeof(struct vfe170_params_gamma) +				\
	 sizeof(struct vfe170_params_color_conversion) +		\
	 sizeof(struct bps170_params_noise_reduction))

#endif /* _UAPI_BPS170_CONFIG_H_ */
