/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Qualcomm Titan 170 VFE - ISP parameters and statistics
 *
 * The image processing pipeline of the PIX path works on 14 bit Bayer data in
 * this order: linearization, phase detection pixels, channel gains, defective
 * pixels, noise reduction, black level, lens shading, white balance, demosaic,
 * colour correction, tone mapping, gamma, colour conversion, scaler.
 *
 * The statistics are taken at these points:
 *
 * - exposure: behind the channel gains, so that the samples still contain the
 *   black level and the lens shading. With VFE170_GRID_FL_CORRECTED where the
 *   white balance statistics are taken.
 * - white balance and histogram: behind the lens shading correction, in front
 *   of the white balance gains
 * - shading, colour histogram and row sums: in front of the white balance
 *   gains. Whether that is behind the lens shading correction as well is not
 *   confirmed.
 * - focus: behind the noise reduction. Its settings have an influence on the
 *   sharpness and should not change while results are compared.
 *
 * Phase detection pixels that are not corrected add to the sums of their
 * channel.
 *
 * Bayer channels are always listed as R, Gr, Gb, B and colours as R, G, B.
 */

#ifndef _UAPI_VFE170_CONFIG_H_
#define _UAPI_VFE170_CONFIG_H_

#include <linux/types.h>
#include <linux/media/v4l2-isp.h>

/**
 * enum vfe170_channel - Order of the Bayer channels in all blocks
 *
 * @VFE170_CH_R: Red
 * @VFE170_CH_GR: Green in the lines with red
 * @VFE170_CH_GB: Green in the lines with blue
 * @VFE170_CH_B: Blue
 * @VFE170_NUM_CH: Number of channels
 */
enum vfe170_channel {
	VFE170_CH_R,
	VFE170_CH_GR,
	VFE170_CH_GB,
	VFE170_CH_B,
	VFE170_NUM_CH
};

/* -----------------------------------------------------------------------------
 * Parameters
 */

/**
 * enum vfe170_params_block_type - Types of the parameter blocks
 *
 * @VFE170_PARAMS_LINEARIZATION: struct vfe170_params_linearization
 * @VFE170_PARAMS_BLACK_LEVEL: struct vfe170_params_black_level
 * @VFE170_PARAMS_PHASE_PIXELS: struct vfe170_params_phase_pixels
 * @VFE170_PARAMS_CHANNEL_GAIN: struct vfe170_params_channel_gain
 * @VFE170_PARAMS_DEFECT_PIXELS: struct vfe170_params_defect_pixels
 * @VFE170_PARAMS_NOISE_REDUCTION: struct vfe170_params_noise_reduction
 * @VFE170_PARAMS_LENS_SHADING: struct vfe170_params_lens_shading
 * @VFE170_PARAMS_WHITE_BALANCE: struct vfe170_params_white_balance
 * @VFE170_PARAMS_COLOR_CORRECTION: struct vfe170_params_color_correction
 * @VFE170_PARAMS_GAMMA: struct vfe170_params_gamma
 * @VFE170_PARAMS_COLOR_CONVERSION: struct vfe170_params_color_conversion
 * @VFE170_PARAMS_AWB_STATS: struct vfe170_params_grid_stats, white balance
 * @VFE170_PARAMS_AE_STATS: struct vfe170_params_grid_stats, exposure
 * @VFE170_PARAMS_HIST_STATS: struct vfe170_params_hist_stats
 * @VFE170_PARAMS_FOCUS_STATS: struct vfe170_params_focus_stats
 * @VFE170_PARAMS_TONE_MAPPING: struct vfe170_params_tone_mapping
 * @VFE170_PARAMS_SHADING_STATS: struct vfe170_params_grid_stats, up to
 *	VFE170_SHADING_MAX_REGIONS
 * @VFE170_PARAMS_COLOR_HIST_STATS: struct vfe170_params_color_hist_stats
 * @VFE170_PARAMS_ROW_STATS: struct vfe170_params_row_stats
 *
 * A block stays in effect until another one of its type is queued. A block
 * with the V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag restores the state at stream
 * start: an identity for the processing blocks, regions that cover the whole
 * image for the statistics.
 */
enum vfe170_params_block_type {
	VFE170_PARAMS_LINEARIZATION,
	VFE170_PARAMS_BLACK_LEVEL,
	VFE170_PARAMS_PHASE_PIXELS,
	VFE170_PARAMS_CHANNEL_GAIN,
	VFE170_PARAMS_DEFECT_PIXELS,
	VFE170_PARAMS_NOISE_REDUCTION,
	VFE170_PARAMS_LENS_SHADING,
	VFE170_PARAMS_WHITE_BALANCE,
	VFE170_PARAMS_COLOR_CORRECTION,
	VFE170_PARAMS_GAMMA,
	VFE170_PARAMS_COLOR_CONVERSION,
	VFE170_PARAMS_AWB_STATS,
	VFE170_PARAMS_AE_STATS,
	VFE170_PARAMS_HIST_STATS,
	VFE170_PARAMS_FOCUS_STATS,
	VFE170_PARAMS_TONE_MAPPING,
	VFE170_PARAMS_SHADING_STATS,
	VFE170_PARAMS_COLOR_HIST_STATS,
	VFE170_PARAMS_ROW_STATS,
};

#define VFE170_LIN_KNEES	8
#define VFE170_LIN_SEGMENTS	(VFE170_LIN_KNEES + 1)

/**
 * struct vfe170_params_linearization - Piecewise linear input curve
 *
 * Segment n starts at knee n - 1, the first one at 0, and maps an input x to
 * base[n] + (x - start) * slope[n].
 *
 * @header: Block header, type VFE170_PARAMS_LINEARIZATION
 * @knee: Start of the segments 1 to 8, 14 bit, rising
 * @base: Output at the start of each segment, 14 bit
 * @slope: Slope of each segment, unsigned Q11, 18 bit
 */
struct vfe170_params_linearization {
	struct v4l2_isp_block_header header;
	__u16 knee[VFE170_NUM_CH][VFE170_LIN_KNEES];
	__u16 base[VFE170_NUM_CH][VFE170_LIN_SEGMENTS];
	__u32 slope[VFE170_NUM_CH][VFE170_LIN_SEGMENTS];
} __attribute__((aligned(8)));

/**
 * struct vfe170_params_black_level - Black level subtraction
 *
 * @header: Block header, type VFE170_PARAMS_BLACK_LEVEL
 * @offset: Value to subtract, 14 bit
 * @gain: Gain behind the subtraction, unsigned Q11, 17 bit
 */
struct vfe170_params_black_level {
	struct v4l2_isp_block_header header;
	__u32 offset;
	__u32 gain;
} __attribute__((aligned(8)));

/**
 * struct vfe170_color_ratio - Ratios of the white balance gains
 *
 * Used to compare a pixel with neighbours of another colour. All are unsigned
 * Q12, 17 bit.
 *
 * @r_g: Gain of red divided by the one of green
 * @b_g: Gain of blue divided by the one of green
 * @g_r: Gain of green divided by the one of red
 * @g_b: Gain of green divided by the one of blue
 */
struct vfe170_color_ratio {
	__u32 r_g;
	__u32 b_g;
	__u32 g_r;
	__u32 g_b;
};

#define VFE170_PHASE_MAP_SIZE	64

/**
 * struct vfe170_params_phase_pixels - Correction of phase detection pixels
 *
 * Replaces the pixels a sensor uses for phase detection, which do not deliver
 * the colour of their position, by a value estimated from their neighbours.
 *
 * @header: Block header, type VFE170_PARAMS_PHASE_PIXELS
 * @left: First column with phase detection pixels, 14 bit
 * @top: First line with phase detection pixels, 14 bit
 * @right: Last column with phase detection pixels, 14 bit
 * @bottom: Last line with phase detection pixels, 14 bit
 * @map: Positions in a block of 64 x 64 pixels that starts at @left, @top and
 *	repeats. One word per line, one bit per pair of pixels, bit 31 for the
 *	columns 0 and 1.
 * @ratio: Ratios of the white balance gains
 * @max_ratio: Keep a pixel up to this multiple of its brightest neighbour,
 *	unsigned Q6
 * @min_ratio: Keep a pixel down to this part of its darkest neighbour,
 *	unsigned Q6
 * @black_level: Black level at the input, 12 bit
 * @noise_offset: Tolerance added to the limits, 15 bit
 * @phase_offset: Tolerance added to the limits of phase detection pixels, 15
 *	bit
 */
struct vfe170_params_phase_pixels {
	struct v4l2_isp_block_header header;
	__u16 left;
	__u16 top;
	__u16 right;
	__u16 bottom;
	__u32 map[VFE170_PHASE_MAP_SIZE];
	struct vfe170_color_ratio ratio;
	__u8 max_ratio;
	__u8 min_ratio;
	__u16 black_level;
	__u16 noise_offset[2];
	__u16 phase_offset[2];
	__u16 reserved[2];
} __attribute__((aligned(8)));

/**
 * struct vfe170_params_channel_gain - Digital gain of the Bayer channels
 *
 * @header: Block header, type VFE170_PARAMS_CHANNEL_GAIN
 * @gain: Gain, unsigned Q10, 15 bit
 */
struct vfe170_params_channel_gain {
	struct v4l2_isp_block_header header;
	__u16 gain[VFE170_NUM_CH];
} __attribute__((aligned(8)));

/**
 * enum vfe170_defect_flags - Options of the defect pixel correction
 *
 * @VFE170_DEFECT_KEEP_HOT: Do not correct pixels that are too bright
 * @VFE170_DEFECT_KEEP_COLD: Do not correct pixels that are too dark
 * @VFE170_DEFECT_SAME_CHANNEL: Estimate the value from neighbours of the same
 *	colour only
 */
enum vfe170_defect_flags {
	VFE170_DEFECT_KEEP_HOT = 1U << 0,
	VFE170_DEFECT_KEEP_COLD = 1U << 1,
	VFE170_DEFECT_SAME_CHANNEL = 1U << 2,
};

/**
 * struct vfe170_params_defect_pixels - Correction of defective pixels
 *
 * @header: Block header, type VFE170_PARAMS_DEFECT_PIXELS
 * @ratio: Ratios of the white balance gains
 * @flags: Options, see enum vfe170_defect_flags
 * @max_ratio: Keep a pixel up to this multiple of its brightest neighbour,
 *	unsigned Q6, 64 to 127
 * @min_ratio: Keep a pixel down to this part of its darkest neighbour,
 *	unsigned Q6, up to 64
 * @cross_offset: Tolerance of the comparison with other colours, 15 bit
 * @same_offset: Tolerance of the comparison with the same colour, 15 bit
 * @threshold: Smallest correction to be done, 13 bit
 * @black_level: Black level at the input, 12 bit
 */
struct vfe170_params_defect_pixels {
	struct v4l2_isp_block_header header;
	struct vfe170_color_ratio ratio;
	__u16 flags;
	__u8 max_ratio;
	__u8 min_ratio;
	__u16 cross_offset;
	__u16 same_offset;
	__u16 threshold;
	__u16 black_level;
	__u16 reserved[2];
} __attribute__((aligned(8)));

#define VFE170_NOISE_CURVE_POINTS	65

/**
 * struct vfe170_params_noise_reduction - Noise reduction
 *
 * An edge preserving filter on the Bayer image. It averages a pixel with the
 * neighbours that differ from it by less than the noise expected at its
 * brightness. The elements [0] apply to green, [1] to red and blue.
 *
 * @header: Block header, type VFE170_PARAMS_NOISE_REDUCTION
 * @curve: 8192 divided by the accepted difference, at multiples of 1/64 of the
 *	full range, up to 511. Larger values filter less.
 * @distance: Weight of the neighbours by their distance, from near to far, up
 *	to 4, 2 and 1
 * @cross_plane: Take the difference of the other colours into account too
 * @preserve: Part of the noise to keep, up to 64
 * @activity_start: Local activity from which on the strength changes, 10 bit
 * @activity_end: Local activity from which on the strength is constant again,
 *	10 bit, greater than @activity_start
 * @strength_low: Strength up to @activity_start, unsigned Q8, up to 256
 * @strength_high: Strength from @activity_end on, unsigned Q8, up to 256
 * @black_level: Black level at the input, 12 bit
 */
struct vfe170_params_noise_reduction {
	struct v4l2_isp_block_header header;
	__u16 curve[VFE170_NOISE_CURVE_POINTS];
	__u8 distance[2][3];
	__u8 cross_plane;
	__u8 reserved;
	__u8 preserve[4];
	__u16 activity_start;
	__u16 activity_end;
	__u16 strength_low[2];
	__u16 strength_high[2];
	__u16 black_level;
	__u16 reserved2;
} __attribute__((aligned(8)));

#define VFE170_LSC_COLUMNS	17
#define VFE170_LSC_ROWS		13

/**
 * struct vfe170_params_lens_shading - Lens shading correction
 *
 * The nodes of the grid lie on a multiple of 16 x 12 cells centred on the
 * image. In units of one pixel of a Bayer channel, that is with half the image
 * width w and half the image height h, a cell measures
 *
 *	cw = ALIGN(DIV_ROUND_UP(w, 16), 8), ch = ALIGN(DIV_ROUND_UP(h, 12), 8)
 *
 * and node (column, row) lies at
 *
 *	x = column * cw - (16 * cw - w + 1) / 2
 *	y = row * ch - (12 * ch - h + 1) / 2
 *
 * so the outer nodes are outside of the image. @cell_width and @cell_height
 * tell the driver which geometry the table was made for. The alignment is
 * smaller for small images, see the documentation of the format.
 *
 * @header: Block header, type VFE170_PARAMS_LENS_SHADING
 * @cell_width: cw the table was calculated with
 * @cell_height: ch the table was calculated with
 * @reserved: Set to 0
 * @gain: Gain, unsigned Q10, 13 bit
 */
struct vfe170_params_lens_shading {
	struct v4l2_isp_block_header header;
	__u16 cell_width;
	__u16 cell_height;
	__u16 reserved[2];
	__u16 gain[VFE170_NUM_CH][VFE170_LSC_ROWS][VFE170_LSC_COLUMNS];
} __attribute__((aligned(8)));

/**
 * struct vfe170_params_white_balance - White balance gains
 *
 * @header: Block header, type VFE170_PARAMS_WHITE_BALANCE
 * @gain: Gain for R, G, B, unsigned Q7, 12 bit
 * @reserved: Set to 0
 */
struct vfe170_params_white_balance {
	struct v4l2_isp_block_header header;
	__u16 gain[3];
	__u16 reserved;
} __attribute__((aligned(8)));

/**
 * struct vfe170_params_color_correction - Colour correction matrix
 *
 * @header: Block header, type VFE170_PARAMS_COLOR_CORRECTION
 * @coeff: Matrix, one row per output colour, signed 12 bit with
 *	7 + @shift fractional bits
 * @offset: Offset of the output colours, signed 11 bit
 * @shift: Additional fractional bits, 0 to 3
 */
struct vfe170_params_color_correction {
	struct v4l2_isp_block_header header;
	__s16 coeff[3][3];
	__s16 offset[3];
	__u16 shift;
	__u16 reserved[3];
} __attribute__((aligned(8)));

#define VFE170_TONE_SEGMENTS	64

/**
 * struct vfe170_params_tone_mapping - Gain depending on the luminance
 *
 * The same gain is applied to all colours of a pixel, which keeps their ratio.
 * It is a piecewise linear function of the 14 bit luminance
 * x = (R + 2 * G + B) / 4. The segments start at inputs that are fixed in the
 * hardware and get wider towards the highlights. Segment n returns
 * base[n] + (x - start) * slope[n].
 *
 * @header: Block header, type VFE170_PARAMS_TONE_MAPPING
 * @base: Gain at the start of each segment, unsigned Q12, 18 bit
 * @slope: Change of the gain per input step, signed Q20, 26 bit
 */
struct vfe170_params_tone_mapping {
	struct v4l2_isp_block_header header;
	__u32 base[VFE170_TONE_SEGMENTS];
	__s32 slope[VFE170_TONE_SEGMENTS];
} __attribute__((aligned(8)));

#define VFE170_GAMMA_POINTS	65

/**
 * struct vfe170_params_gamma - Tone curve
 *
 * @header: Block header, type VFE170_PARAMS_GAMMA
 * @lut: Output of R, G, B at equidistant inputs, 10 bit. The last point is the
 *	end of the last segment, up to 1024
 */
struct vfe170_params_gamma {
	struct v4l2_isp_block_header header;
	__u16 lut[3][VFE170_GAMMA_POINTS];
	__u16 reserved;
} __attribute__((aligned(8)));

/**
 * struct vfe170_params_color_conversion - Conversion from RGB to YCbCr
 *
 * @header: Block header, type VFE170_PARAMS_COLOR_CONVERSION
 * @coeff: Matrix with the columns R, G, B and the rows Y, Cb, Cr, signed Q10,
 *	13 bit
 * @offset: Offset of Y, Cb, Cr, 10 bit
 * @min: Lower limit of Y, Cb, Cr, 10 bit
 * @max: Upper limit of Y, Cb, Cr, 10 bit
 */
struct vfe170_params_color_conversion {
	struct v4l2_isp_block_header header;
	__s16 coeff[3][3];
	__u16 offset[3];
	__u16 min[3];
	__u16 max[3];
	__u16 reserved[2];
} __attribute__((aligned(8)));

#define VFE170_GRID_MAX_REGIONS		3072
#define VFE170_SHADING_MAX_REGIONS	1024

/*
 * Flag in the header of VFE170_PARAMS_AE_STATS: take the samples behind the
 * lens shading correction, with 14 instead of 13 bits. The header of
 * VFE170_STATS_AE has the flag when its results were taken there.
 */
#define VFE170_GRID_FL_CORRECTED	(1U << V4L2_ISP_FL_DRIVER_FLAGS(0))

/**
 * struct vfe170_grid - Regions of the grid statistics
 *
 * @left: Offset of the grid in pixels, even
 * @top: Offset of the grid in lines, even
 * @columns: Number of regions in a row, 1 to 256
 * @rows: Number of regions in a column, 1 to 128
 * @width: Width of a region, even, 6 to 390
 * @height: Height of a region, even, 2 to 512
 * @min_level: Lowest level of a sample that is counted
 * @max_level: Highest level of a sample that is counted
 *
 * The white balance statistics compare 14 bit samples and leave out all four
 * samples of a Bayer quad when one of them is outside of the limits. The
 * shading statistics have 14 bit limits as well. The exposure statistics
 * compare each sample on its own, 13 bits without and 14 bits with
 * VFE170_GRID_FL_CORRECTED.
 */
struct vfe170_grid {
	__u16 left;
	__u16 top;
	__u16 columns;
	__u16 rows;
	__u16 width;
	__u16 height;
	__u16 min_level;
	__u16 max_level;
} __attribute__((aligned(8)));

/**
 * struct vfe170_params_grid_stats - Setup of the grid statistics
 *
 * @header: Block header, type VFE170_PARAMS_AWB_STATS, VFE170_PARAMS_AE_STATS
 *	or VFE170_PARAMS_SHADING_STATS
 * @grid: Regions, not more than VFE170_GRID_MAX_REGIONS or
 *	VFE170_SHADING_MAX_REGIONS
 */
struct vfe170_params_grid_stats {
	struct v4l2_isp_block_header header;
	struct vfe170_grid grid;
} __attribute__((aligned(8)));

/**
 * enum vfe170_hist_channel - Inputs of the histogram
 *
 * @VFE170_HIST_LUMA: Mean of the four pixels of a Bayer quad
 * @VFE170_HIST_R: Red
 * @VFE170_HIST_GR: Green in the lines with red
 * @VFE170_HIST_GB: Green in the lines with blue
 * @VFE170_HIST_B: Blue
 */
enum vfe170_hist_channel {
	VFE170_HIST_LUMA,
	VFE170_HIST_R,
	VFE170_HIST_GR,
	VFE170_HIST_GB,
	VFE170_HIST_B,
};

/**
 * struct vfe170_hist_config - Setup of the histogram
 *
 * @left: Left edge of the region, even
 * @top: Upper edge of the region, even
 * @width: Width of the region, even
 * @height: Height of the region, even
 * @channel: Input of the histogram, see enum vfe170_hist_channel
 * @reserved: Set to 0
 */
struct vfe170_hist_config {
	__u16 left;
	__u16 top;
	__u16 width;
	__u16 height;
	__u16 channel;
	__u16 reserved[3];
} __attribute__((aligned(8)));

/**
 * struct vfe170_params_hist_stats - Setup of the histogram
 *
 * @header: Block header, type VFE170_PARAMS_HIST_STATS
 * @config: Region and input
 */
struct vfe170_params_hist_stats {
	struct v4l2_isp_block_header header;
	struct vfe170_hist_config config;
} __attribute__((aligned(8)));

/**
 * enum vfe170_color_hist_green - Green pixels in the colour histogram
 *
 * @VFE170_COLOR_HIST_GR: Green in the lines with red
 * @VFE170_COLOR_HIST_GB: Green in the lines with blue
 */
enum vfe170_color_hist_green {
	VFE170_COLOR_HIST_GR,
	VFE170_COLOR_HIST_GB,
};

/**
 * struct vfe170_color_hist_config - Setup of the colour histogram
 *
 * @left: Left edge of the region, multiple of 4
 * @top: Upper edge of the region, multiple of 4
 * @width: Width of the region, even, at least 8
 * @height: Height of the region, even, at least 4
 * @green: Pixels to use for green, see enum vfe170_color_hist_green
 * @reserved: Set to 0
 */
struct vfe170_color_hist_config {
	__u16 left;
	__u16 top;
	__u16 width;
	__u16 height;
	__u16 green;
	__u16 reserved[3];
} __attribute__((aligned(8)));

/**
 * struct vfe170_params_color_hist_stats - Setup of the colour histogram
 *
 * @header: Block header, type VFE170_PARAMS_COLOR_HIST_STATS
 * @config: Region and input
 */
struct vfe170_params_color_hist_stats {
	struct v4l2_isp_block_header header;
	struct vfe170_color_hist_config config;
} __attribute__((aligned(8)));

#define VFE170_ROW_MAX_COLUMNS		16
#define VFE170_ROW_MAX_ROWS		1024

/**
 * struct vfe170_row_config - Setup of the row sums
 *
 * With a rolling shutter each line is exposed at another time. The sums show
 * light that changes with the mains supply.
 *
 * @left: Offset of the regions in pixels, even
 * @top: Offset of the regions in lines, even
 * @columns: Number of regions in a row, 1 to VFE170_ROW_MAX_COLUMNS
 * @rows: Number of regions in a column, 1 to VFE170_ROW_MAX_ROWS
 * @width: Width of a region in pixels, even, up to 16384
 * @height: Height of a region in lines, 1 to 16
 * @shift: The sums are divided by 2^shift. Set by the driver to the smallest
 *	value that keeps them from overflowing, ignored in the parameters.
 * @reserved: Set to 0
 */
struct vfe170_row_config {
	__u16 left;
	__u16 top;
	__u16 columns;
	__u16 rows;
	__u16 width;
	__u16 height;
	__u16 shift;
	__u16 reserved;
} __attribute__((aligned(8)));

/**
 * struct vfe170_params_row_stats - Setup of the row sums
 *
 * @header: Block header, type VFE170_PARAMS_ROW_STATS
 * @config: Regions
 */
struct vfe170_params_row_stats {
	struct v4l2_isp_block_header header;
	struct vfe170_row_config config;
} __attribute__((aligned(8)));

#define VFE170_FOCUS_MAX_REGIONS	180
#define VFE170_FOCUS_FIR_TAPS		13
#define VFE170_FOCUS_CORING_POINTS	17

/**
 * struct vfe170_focus_region - Region of the focus statistics
 *
 * @left: Left edge, even
 * @top: Upper edge, even
 * @width: Width, even, 8 up to half the image width
 * @height: Height, even, 8 up to half the image height
 */
struct vfe170_focus_region {
	__u16 left;
	__u16 top;
	__u16 width;
	__u16 height;
};

/**
 * struct vfe170_focus_iir - Two biquads in series
 *
 * All coefficients are signed Q14. The feedback coefficients a are added.
 *
 * @b1: Feed forward coefficients of the first biquad
 * @a1: Feedback coefficients of the first biquad
 * @b2: Feed forward coefficients of the second biquad
 * @a2: Feedback coefficients of the second biquad
 */
struct vfe170_focus_iir {
	__s16 b1[3];
	__s16 a1[2];
	__s16 b2[3];
	__s16 a2[2];
};

/**
 * struct vfe170_focus_coring - Treatment of the filter output
 *
 * @threshold: Filter output below does not count, 17 bit
 * @lut: Weight for the brightness, 17 points, 0 to 16
 * @gain: Gain, 10 bit
 */
struct vfe170_focus_coring {
	__u32 threshold;
	__u8 lut[VFE170_FOCUS_CORING_POINTS];
	__u8 reserved;
	__u16 gain;
} __attribute__((aligned(4)));

#define VFE170_FOCUS_FL_H_FIR		(1U << 0)
#define VFE170_FOCUS_FL_H_IIR		(1U << 1)
#define VFE170_FOCUS_FL_V_IIR		(1U << 2)

/**
 * struct vfe170_params_focus_stats - Setup of the focus statistics
 *
 * The regions have to be sorted by their upper edge, then by their left edge,
 * and must not overlap. They stay clear of the right edge by 12 pixels and of
 * the lower edge by 4 lines. At most 21 regions may be active in a line.
 *
 * @header: Block header, type VFE170_PARAMS_FOCUS_STATS
 * @flags: Filters to use, VFE170_FOCUS_FL_*
 * @num_regions: Number of regions, 1 to VFE170_FOCUS_MAX_REGIONS
 * @luma: Weight of R, G, B in the input, signed Q11, 12 bit
 * @h_shift: Shift of the horizontal filter output, signed 4 bit
 * @v_shift: Shift of the vertical filter output, signed 4 bit
 * @h_fir: Taps of the horizontal FIR filter, signed 6 bit
 * @h_iir: Horizontal IIR filter
 * @v_iir: Vertical IIR filter
 * @h_coring: Treatment of the horizontal filter output
 * @v_coring: Treatment of the vertical filter output
 * @regions: Regions
 */
struct vfe170_params_focus_stats {
	struct v4l2_isp_block_header header;
	__u16 flags;
	__u16 num_regions;
	__s16 luma[3];
	__s8 h_shift;
	__s8 v_shift;
	__s8 h_fir[VFE170_FOCUS_FIR_TAPS];
	__u8 reserved[3];
	struct vfe170_focus_iir h_iir;
	struct vfe170_focus_iir v_iir;
	__u32 reserved2;
	struct vfe170_focus_coring h_coring;
	struct vfe170_focus_coring v_coring;
	struct vfe170_focus_region regions[VFE170_FOCUS_MAX_REGIONS];
} __attribute__((aligned(8)));

/**
 * define VFE170_PARAMS_MAX_SIZE - Size of one block of each type
 */
#define VFE170_PARAMS_MAX_SIZE					\
	(sizeof(struct vfe170_params_linearization) +		\
	 sizeof(struct vfe170_params_black_level) +		\
	 sizeof(struct vfe170_params_phase_pixels) +		\
	 sizeof(struct vfe170_params_channel_gain) +		\
	 sizeof(struct vfe170_params_defect_pixels) +		\
	 sizeof(struct vfe170_params_noise_reduction) +		\
	 sizeof(struct vfe170_params_lens_shading) +		\
	 sizeof(struct vfe170_params_white_balance) +		\
	 sizeof(struct vfe170_params_color_correction) +	\
	 sizeof(struct vfe170_params_gamma) +			\
	 sizeof(struct vfe170_params_color_conversion) +	\
	 sizeof(struct vfe170_params_grid_stats) * 3 +		\
	 sizeof(struct vfe170_params_hist_stats) +		\
	 sizeof(struct vfe170_params_focus_stats) +		\
	 sizeof(struct vfe170_params_tone_mapping) +		\
	 sizeof(struct vfe170_params_color_hist_stats) +	\
	 sizeof(struct vfe170_params_row_stats))

/* -----------------------------------------------------------------------------
 * Statistics
 */

/**
 * enum vfe170_stats_block_type - Types of the statistics blocks
 *
 * @VFE170_STATS_AWB: struct vfe170_stats_grid, white balance
 * @VFE170_STATS_AE: struct vfe170_stats_grid, exposure
 * @VFE170_STATS_HIST: struct vfe170_stats_hist
 * @VFE170_STATS_FOCUS: struct vfe170_stats_focus
 * @VFE170_STATS_SHADING: struct vfe170_stats_shading
 * @VFE170_STATS_COLOR_HIST: struct vfe170_stats_color_hist
 * @VFE170_STATS_ROW: struct vfe170_stats_row
 *
 * Every buffer contains one block of each type, with the setup it was taken
 * with.
 */
enum vfe170_stats_block_type {
	VFE170_STATS_AWB,
	VFE170_STATS_AE,
	VFE170_STATS_HIST,
	VFE170_STATS_FOCUS,
	VFE170_STATS_SHADING,
	VFE170_STATS_COLOR_HIST,
	VFE170_STATS_ROW,
};

/**
 * enum vfe170_grid_channel - Order of the channels in the grid statistics
 *
 * @VFE170_GRID_R: Red
 * @VFE170_GRID_B: Blue
 * @VFE170_GRID_GR: Green in the lines with red
 * @VFE170_GRID_GB: Green in the lines with blue
 * @VFE170_GRID_NUM_CH: Number of channels
 */
enum vfe170_grid_channel {
	VFE170_GRID_R,
	VFE170_GRID_B,
	VFE170_GRID_GR,
	VFE170_GRID_GB,
	VFE170_GRID_NUM_CH
};

/**
 * struct vfe170_grid_region - Result of one region of the grid statistics
 *
 * @sum: Sum of the samples per channel, in the order of enum
 *	vfe170_grid_channel. The samples have 14 bits, those of the exposure
 *	statistics without VFE170_GRID_FL_CORRECTED 13 bits.
 * @count: Number of samples in the sum
 */
struct vfe170_grid_region {
	__u32 sum[VFE170_GRID_NUM_CH];
	__u16 count[VFE170_GRID_NUM_CH];
};

/**
 * struct vfe170_stats_grid - Grid statistics
 *
 * @header: Block header, type VFE170_STATS_AWB or VFE170_STATS_AE
 * @grid: Regions
 * @region: Results, row by row
 */
struct vfe170_stats_grid {
	struct v4l2_isp_block_header header;
	struct vfe170_grid grid;
	__u32 reserved[8];
	struct vfe170_grid_region region[VFE170_GRID_MAX_REGIONS];
	__u32 reserved2[2];
} __attribute__((aligned(8)));

#define VFE170_HIST_BINS	1024

/**
 * struct vfe170_stats_hist - Histogram
 *
 * The bins are finer for dark samples. A 14 bit sample x is counted in
 *
 *	x / 4				for x < 2048
 *	512 + (x - 2048) / 16		for x < 4096
 *	640 + (x - 4096) / 32		otherwise
 *
 * @header: Block header, type VFE170_STATS_HIST
 * @config: Region and input
 * @bin: Number of samples per bin, 25 bit
 */
struct vfe170_stats_hist {
	struct v4l2_isp_block_header header;
	struct vfe170_hist_config config;
	__u32 reserved[8];
	__u32 bin[VFE170_HIST_BINS];
	__u32 reserved2[2];
} __attribute__((aligned(8)));

/**
 * struct vfe170_focus_result - Result of one focus region
 *
 * The fields are those of the hardware, the masks and shifts below give the
 * valid bits.
 *
 * @h_luma_lo: Sum of the input of the horizontal filter, bits 31:0
 * @h_luma_hi: Bits 4:0: bits 36:32 of the sum, bits 29:7: number of samples in
 *	the sums
 * @h_sharpness_lo: Sum of the horizontal filter output, bits 31:0
 * @h_sharpness_hi: Bits 7:0: bits 39:32 of the sum, bits 29:22: number of the
 *	region
 * @v_luma_lo: Sum of the input of the vertical filter, bits 31:0
 * @v_luma_hi: As @h_luma_hi
 * @v_sharpness_lo: Sum of the vertical filter output, bits 31:0
 * @v_sharpness_hi: Bits 7:0: bits 39:32 of the sum
 */
struct vfe170_focus_result {
	__u32 h_luma_lo;
	__u32 h_luma_hi;
	__u32 h_sharpness_lo;
	__u32 h_sharpness_hi;
	__u32 v_luma_lo;
	__u32 v_luma_hi;
	__u32 v_sharpness_lo;
	__u32 v_sharpness_hi;
};

/**
 * struct vfe170_stats_focus - Focus statistics
 *
 * @header: Block header, type VFE170_STATS_FOCUS
 * @num_regions: Number of regions
 * @hw_header: Written by the hardware, no defined content
 * @result: Results in the order of the regions
 */
struct vfe170_stats_focus {
	struct v4l2_isp_block_header header;
	__u32 num_regions;
	__u32 reserved[11];
	__u32 hw_header[2];
	struct vfe170_focus_result result[VFE170_FOCUS_MAX_REGIONS];
	__u32 reserved2[16];
} __attribute__((aligned(8)));

/**
 * struct vfe170_stats_shading - Statistics to check the lens shading correction
 *
 * @header: Block header, type VFE170_STATS_SHADING
 * @grid: Regions
 * @region: Results, row by row, sums of 14 bit samples
 */
struct vfe170_stats_shading {
	struct v4l2_isp_block_header header;
	struct vfe170_grid grid;
	__u32 reserved[8];
	struct vfe170_grid_region region[VFE170_SHADING_MAX_REGIONS];
	__u32 reserved2[2];
} __attribute__((aligned(8)));

#define VFE170_COLOR_HIST_BINS	256

/**
 * struct vfe170_stats_color_hist - Colour histogram
 *
 * @header: Block header, type VFE170_STATS_COLOR_HIST
 * @config: Region and input
 * @bin: Number of samples of R, G, B per bin, 25 bit. The bins have the same
 *	size.
 */
struct vfe170_stats_color_hist {
	struct v4l2_isp_block_header header;
	struct vfe170_color_hist_config config;
	__u32 reserved[8];
	__u32 bin[VFE170_COLOR_HIST_BINS][3];
	__u32 reserved2[2];
} __attribute__((aligned(8)));

/**
 * struct vfe170_stats_row - Row sums
 *
 * @header: Block header, type VFE170_STATS_ROW
 * @config: Regions, with the shift that was used
 * @sum: Sums, row by row with @config.columns values each
 */
struct vfe170_stats_row {
	struct v4l2_isp_block_header header;
	struct vfe170_row_config config;
	__u32 reserved[8];
	__u16 sum[VFE170_ROW_MAX_ROWS * VFE170_ROW_MAX_COLUMNS];
	__u32 reserved2[2];
} __attribute__((aligned(8)));

/**
 * define VFE170_STATS_MAX_SIZE - Size of all statistics blocks
 */
#define VFE170_STATS_MAX_SIZE				\
	(sizeof(struct vfe170_stats_grid) * 2 +		\
	 sizeof(struct vfe170_stats_hist) +		\
	 sizeof(struct vfe170_stats_focus) +		\
	 sizeof(struct vfe170_stats_shading) +		\
	 sizeof(struct vfe170_stats_color_hist) +	\
	 sizeof(struct vfe170_stats_row))

#endif /* _UAPI_VFE170_CONFIG_H_ */
