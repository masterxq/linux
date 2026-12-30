// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 BPS - register programs of the image processing blocks
 *
 * This file uses no other part of the driver than the writer of the programs, so
 * that it can be tested on its own.
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/string.h>

#include "bps-params.h"
#include "ipe-program.h"

struct writer {
	struct bps_packet *p;
	struct bps_params *params;
	struct ipe_program_writer program;
	u32 width;
	u32 height;
	enum bps_bayer_order order;
};

static void put_table(struct writer *w, u32 offset, unsigned int select,
		      const u32 *values, unsigned int count)
{
	__le32 *table = ipe_program_table(&w->program, offset, select, count);
	unsigned int i;

	for (i = 0; i < count; i++)
		table[i] = cpu_to_le32(values[i]);
}

static __le32 flag(u32 flags, u32 bit)
{
	return cpu_to_le32(!!(flags & bit));
}

static int check_max8(const u8 *values, unsigned int count, u8 max)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		if (values[i] > max)
			return -EINVAL;
	return 0;
}

/* -----------------------------------------------------------------------------
 * Distance from the centre of the image
 */

#define RADIUS_COORDINATE	GENMASK(13, 0)
#define RADIUS_SQUARE		GENMASK(27, 0)
/* Largest value of the scaled squared distance, with 6 fractional bits */
#define RADIUS_MAX		(4095 << 6)

struct radius {
	/* Of the upper left corner */
	u32 x;
	u32 y;
	u32 square;
	u32 shift;
	u32 scale;
};

/* The firmware replaces the start by the one of the stripe */
static struct radius get_radius(const struct writer *w)
{
	u32 x = w->width / 2, y = w->height / 2;
	u32 square = x * x + y * y;
	struct radius r = {
		.x = -x & RADIUS_COORDINATE,
		.y = -y & RADIUS_COORDINATE,
		.square = square & RADIUS_SQUARE,
		.shift = max(fls(square), 13) - 13,
	};

	r.scale = min(RADIUS_MAX / (square >> r.shift), 127U);
	return r;
}

/* -----------------------------------------------------------------------------
 * Defective pixels
 */

#define DEFECT_REGISTERS	0x1a68
#define DEFECT_NUM_REGS		10
#define DEFECT_REGISTERS2	0x1aac
#define DEFECT_NUM_REGS2	3
#define DEFECT_TABLE		0x1a08

#define DEFECT_EXPOSURE_REG	1
/* Ratio of the exposures 1:1, there is no use for another one */
#define DEFECT_EXPOSURE_RATIO	(BIT(10) << 16 | BIT(8))

#define DEFECT(member, ...)						\
	IPE_ARRAY(bps170_params_defect_pixels, member, __VA_ARGS__)
#define DEFECT1(member, ...)						\
	IPE_FIELD(bps170_params_defect_pixels, member, __VA_ARGS__)

static const struct ipe_field defect_fields[] = {
	DEFECT1(black_level, 0, 0, 12),
	DEFECT1(min_ratio, 2, 0, 8),
	DEFECT1(max_ratio, 2, 8, 8),
	DEFECT1(threshold, 2, 16, 14),
	DEFECT(offset[0], 2, 3, 0, 14, 2, 16),
	DEFECT1(ratio.r_g, 4, 0, 17),
	DEFECT1(ratio.b_g, 5, 0, 17),
	DEFECT1(ratio.g_r, 6, 0, 17),
	DEFECT1(ratio.g_b, 7, 0, 17),
	DEFECT1(left, 8, 0, 14),
	DEFECT1(top, 8, 16, 14),
	DEFECT1(right, 9, 0, 14),
	DEFECT1(bottom, 9, 16, 14),
	/* The second group of registers */
	DEFECT(phase_offset[0], 2, 10, 0, 14, 2, 16),
	DEFECT1(saturation, 11, 0, 14),
};

static int check_defect_pixels(const void *block)
{
	return ipe_check_fields(defect_fields, ARRAY_SIZE(defect_fields), block);
}

static void put_defect_pixels(struct writer *w)
{
	const struct bps170_params_defect_pixels *cfg = &w->params->defect_pixels;
	struct bps_fw_defects *s = &w->p->settings.defects;
	u32 regs[DEFECT_NUM_REGS + DEFECT_NUM_REGS2] = {
		[DEFECT_EXPOSURE_REG] = DEFECT_EXPOSURE_RATIO,
	};

	ipe_set_fields(defect_fields, ARRAY_SIZE(defect_fields), cfg, regs);
	ipe_program_registers(&w->program, DEFECT_REGISTERS, regs,
			      DEFECT_NUM_REGS);
	ipe_program_registers(&w->program, DEFECT_REGISTERS2,
			      &regs[DEFECT_NUM_REGS], DEFECT_NUM_REGS2);

	s->enable = cpu_to_le32(1);
	s->phase_pixels = flag(cfg->flags, BPS170_DEFECT_PHASE);
	s->correct = flag(cfg->flags, BPS170_DEFECT_SINGLE);
	s->keep_hot = flag(cfg->flags, BPS170_DEFECT_KEEP_HOT);
	s->keep_cold = flag(cfg->flags, BPS170_DEFECT_KEEP_COLD);
	s->cross_channel = flag(cfg->flags, BPS170_DEFECT_CROSS_CHANNEL);
	s->along_edge = flag(cfg->flags, BPS170_DEFECT_ALONG_EDGE);
	/* The first pixels of the area, and of the block in the table */
	s->phase_x = cpu_to_le32(cfg->left);
	s->phase_y = cpu_to_le32(cfg->top);
	s->phase_x_end = cpu_to_le32(cfg->right);
	s->phase_y_end = cpu_to_le32(cfg->bottom);
}

static void load_defect_pixels(struct writer *w)
{
	put_table(w, DEFECT_TABLE, 1, w->params->defect_pixels.map,
		  VFE170_PHASE_MAP_SIZE);
}

/* -----------------------------------------------------------------------------
 * Parts that several blocks have got
 */

#define CURVE_NUM_SEGMENTS	(BPS170_CURVE_POINTS - 1)

#define RADIAL(type, member, reg)					\
	IPE_ARRAY(type, member.value[0], 6, reg, 0, 10, 1, 0),		\
	IPE_ARRAY(type, member.radius[0], 6, reg, 16, 10, 1, 0),	\
	IPE_ARRAY(type, member.shift[0], 6, (reg) + 6, 0, 4, 1, 0),	\
	IPE_ARRAY(type, member.slope[0], 6, (reg) + 6, 16, 11, 1, 0)

/* -----------------------------------------------------------------------------
 * Green imbalance
 */

#define GREEN_REGISTERS		0x2070
#define GREEN_NUM_REGS		22
#define GREEN_TABLE		0x2008

#define GREEN_CURVE_BASE	GENMASK(13, 0)
#define GREEN_CURVE_DELTA	GENMASK(27, 14)

#define GREEN(member, ...)						\
	IPE_ARRAY(bps170_params_green_imbalance, member, __VA_ARGS__)
#define GREEN1(member, ...)						\
	IPE_FIELD(bps170_params_green_imbalance, member, __VA_ARGS__)

static const struct ipe_field green_fields[] = {
	GREEN1(strength, 0, 0, 9),
	GREEN1(scale, 0, 16, 10),
	GREEN1(max, 1, 0, 14),
	RADIAL(bps170_params_green_imbalance, radial, 2),
	/* Registers 14 to 16: distance from the centre */
	GREEN(noise_scale[0], 4, 17, 0, 10, 1, 0),
	GREEN1(noise_strength, 21, 0, 9),
};

static int check_green_imbalance(const void *block)
{
	const struct bps170_params_green_imbalance *cfg = block;

	if (ipe_check_fields(green_fields, ARRAY_SIZE(green_fields), cfg) ||
	    ipe_check_max(cfg->curve, BPS170_CURVE_POINTS, 0x1fff) ||
	    cfg->strength > 256 || cfg->noise_strength > 256)
		return -EINVAL;
	return 0;
}

static void put_green_imbalance(struct writer *w)
{
	const struct bps170_params_green_imbalance *cfg =
		&w->params->green_imbalance;
	struct bps_fw_green *s = &w->p->settings.green;
	struct radius r = get_radius(w);
	u32 regs[GREEN_NUM_REGS] = {
		[14] = r.x << 16 | r.y,
		[15] = r.square,
		[16] = r.scale << 8 | r.shift,
	};

	ipe_set_fields(green_fields, ARRAY_SIZE(green_fields), cfg, regs);
	ipe_program_registers(&w->program, GREEN_REGISTERS, regs, GREEN_NUM_REGS);

	s->enable = cpu_to_le32(1);
	s->noise = flag(cfg->flags, BPS170_GREEN_NOISE);
	s->imbalance = flag(cfg->flags, BPS170_GREEN_IMBALANCE);
}

static void load_green_imbalance(struct writer *w)
{
	const __u16 *curve = w->params->green_imbalance.curve;
	__le32 *table = ipe_program_table(&w->program, GREEN_TABLE, 1,
					  CURVE_NUM_SEGMENTS);
	unsigned int i;

	for (i = 0; i < CURVE_NUM_SEGMENTS; i++) {
		u32 delta = (curve[i + 1] - curve[i]) &
			    FIELD_MAX(GREEN_CURVE_DELTA);

		table[i] = cpu_to_le32(FIELD_PREP(GREEN_CURVE_BASE, curve[i]) |
				       FIELD_PREP(GREEN_CURVE_DELTA, delta));
	}
}

/* -----------------------------------------------------------------------------
 * Noise reduction in the Bayer image, black level
 */

#define BAYER_REGISTERS		0x2268
#define BAYER_NUM_REGS		42
#define BAYER_TABLE		0x2208
/* The last registers of the block */
#define BLACK_REGISTERS		(BAYER_REGISTERS + BAYER_NUM_REGS * 4)
#define BLACK_NUM_REGS		4

#define BAYER_CURVE_BASE	GENMASK(8, 0)
#define BAYER_CURVE_DELTA	GENMASK(17, 9)

#define BAYER(member, ...)						\
	IPE_ARRAY(bps170_params_bayer_noise_reduction, member, __VA_ARGS__)
#define BAYER1(member, ...)						\
	IPE_FIELD(bps170_params_bayer_noise_reduction, member, __VA_ARGS__)

#define BAYER_PRESERVE(func, reg)					\
	BAYER(func.value[0], 4, reg, 0, 9, 2, 16),			\
	BAYER(func.slope[0], 4, (reg) + 2, 0, 10, 2, 16)

#define BAYER_DISTANCE(index, reg)					\
	BAYER1(distance[0][index], reg, 0, 3),				\
	BAYER1(distance[0][(index) + 1], reg, 4, 2),			\
	BAYER1(distance[0][(index) + 2], reg, 6, 1),			\
	BAYER1(distance[1][index], reg, 8, 3),				\
	BAYER1(distance[1][(index) + 1], reg, 12, 2),			\
	BAYER1(distance[1][(index) + 2], reg, 14, 1),			\
	BAYER1(distance[2][index], reg, 16, 3),				\
	BAYER1(distance[2][(index) + 1], reg, 20, 2),			\
	BAYER1(distance[2][(index) + 2], reg, 22, 1)

static const struct ipe_field bayer_fields[] = {
	/* Both greens share a register, and so do red and blue */
	BAYER(softness[VFE170_CH_GR], 2, 0, 0, 12, 2, 16),
	BAYER1(softness[VFE170_CH_R], 1, 0, 12),
	BAYER1(softness[VFE170_CH_B], 1, 16, 12),
	BAYER_DISTANCE(3, 2),
	BAYER_DISTANCE(0, 3),
	BAYER1(offset[VFE170_CH_GR], 4, 0, 7),
	BAYER1(offset[VFE170_CH_R], 4, 8, 7),
	BAYER1(offset[VFE170_CH_B], 4, 16, 7),
	BAYER1(offset[VFE170_CH_GB], 4, 24, 7),
	BAYER1(preserve[VFE170_CH_GR], 5, 0, 9),
	BAYER1(preserve[VFE170_CH_R], 5, 16, 9),
	BAYER(preserve[VFE170_CH_GB], 2, 6, 0, 9, 2, 16),
	BAYER1(min_max_shift[0], 7, 0, 4),
	BAYER1(min_max_offset, 7, 4, 12),
	BAYER1(min_max_shift[1], 7, 16, 4),
	BAYER1(min_max_black, 7, 20, 12),
	/* Registers 8 to 10: distance from the centre */
	BAYER(radius[0], 4, 11, 0, 12, 2, 16),
	BAYER(radial_softness.value[0], 4, 13, 0, 12, 2, 16),
	/* Up to 4095, without a sign in the hardware */
	BAYER(radial_softness.slope[0], 4, 15, 0, 13, 2, 16),
	BAYER(radial_softness.shift[0], 4, 17, 0, 4, 4, 4),
	BAYER(radial_preserve.shift[0], 4, 17, 16, 4, 4, 4),
	BAYER_PRESERVE(radial_preserve, 18),
	BAYER(level[0], 4, 22, 0, 12, 2, 16),
	BAYER_PRESERVE(level_preserve[0], 24),
	BAYER(level_preserve[0].shift[0], 4, 28, 0, 4, 4, 4),
	BAYER(level_preserve[1].shift[0], 4, 28, 16, 4, 4, 4),
	BAYER_PRESERVE(level_preserve[1], 29),
	BAYER(activity[0], 2, 33, 0, 13, 2, 16),
	BAYER1(activity[2], 34, 0, 13),
	BAYER1(dark[0], 34, 16, 12),
	BAYER(dark[1], 2, 35, 0, 8, 2, 8),
	BAYER1(dark[3], 35, 16, 12),
	BAYER(ratio[0], 6, 36, 0, 12, 2, 16),
	BAYER1(edge_shift, 39, 0, 4),
	BAYER1(edge_threshold, 39, 4, 12),
	BAYER1(edge_count, 39, 16, 5),
	BAYER1(edge_preserve, 39, 24, 7),
	BAYER1(edge_softness[VFE170_CH_GR], 40, 0, 12),
	BAYER1(edge_softness[VFE170_CH_R], 40, 16, 12),
	BAYER(edge_softness[VFE170_CH_GB], 2, 41, 0, 12, 2, 16),
};

static int check_bayer_noise_reduction(const void *block)
{
	const struct bps170_params_bayer_noise_reduction *cfg = block;
	unsigned int i;

	if (ipe_check_fields(bayer_fields, ARRAY_SIZE(bayer_fields), cfg) ||
	    ipe_check_max(cfg->curve, CURVE_NUM_SEGMENTS, 0x1ff) ||
	    cfg->curve[CURVE_NUM_SEGMENTS] > 0x200 ||
	    ipe_check_max(cfg->activity_factor, BPS170_BAYER_ACTIVITY_POINTS,
			  0x1ff) ||
	    ipe_check_max(cfg->dark_factor, BPS170_BAYER_DARK_POINTS, 0x1ff) ||
	    check_max8(cfg->match, ARRAY_SIZE(cfg->match), 4) ||
	    cfg->match_pattern > 2 || cfg->edge_count > 16)
		return -EINVAL;
	/* The table has got no sign for the change */
	for (i = 0; i < CURVE_NUM_SEGMENTS; i++)
		if (cfg->curve[i + 1] < cfg->curve[i])
			return -EINVAL;
	for (i = 0; i < BPS170_BAYER_SEGMENTS; i++)
		if (cfg->radial_softness.slope[i] < 0)
			return -EINVAL;
	return 0;
}

static void put_bayer_noise_reduction(struct writer *w)
{
	const struct bps170_params_bayer_noise_reduction *cfg =
		&w->params->bayer_noise_reduction;
	struct bps_fw_bayer_filter *s = &w->p->settings.bayer_filter;
	struct radius r = get_radius(w);
	u32 regs[BAYER_NUM_REGS] = {
		[8] = r.y << 16 | r.x,
		[9] = r.square,
		[10] = r.scale << 4 | r.shift,
	};

	ipe_set_fields(bayer_fields, ARRAY_SIZE(bayer_fields), cfg, regs);
	ipe_program_registers(&w->program, BAYER_REGISTERS, regs, BAYER_NUM_REGS);

	s->enable = cpu_to_le32(1);
	s->filter = cpu_to_le32(1);
	s->activity = flag(cfg->flags, BPS170_BAYER_ACTIVITY);
	s->dark_smooth = flag(cfg->flags, BPS170_BAYER_DARK_SMOOTH);
	s->dark_desaturate = flag(cfg->flags, BPS170_BAYER_DARK_DESATURATE);
	s->directional = flag(cfg->flags, BPS170_BAYER_DIRECTIONAL);
	s->min_max = flag(cfg->flags, BPS170_BAYER_MIN_MAX);
	s->cross_plane = flag(cfg->flags, BPS170_BAYER_CROSS_PLANE);
	s->match_level_rb = cpu_to_le32(cfg->match[0]);
	s->match_level_g = cpu_to_le32(cfg->match[1]);
	s->match_pattern_rb = cpu_to_le32(cfg->match_pattern);
}

static void load_bayer_noise_reduction(struct writer *w)
{
	const struct bps170_params_bayer_noise_reduction *cfg =
		&w->params->bayer_noise_reduction;
	const __u16 *curve = cfg->curve;
	unsigned int table, i;
	__le32 *t;

	/* One table for green and one for red and blue */
	for (table = 1; table <= 2; table++) {
		t = ipe_program_table(&w->program, BAYER_TABLE, table,
				      CURVE_NUM_SEGMENTS);
		for (i = 0; i < CURVE_NUM_SEGMENTS; i++) {
			u32 delta = min(curve[i + 1] - curve[i], 0x1ff);

			t[i] = cpu_to_le32(FIELD_PREP(BAYER_CURVE_BASE, curve[i]) |
					   FIELD_PREP(BAYER_CURVE_DELTA, delta));
		}
	}
	t = ipe_program_table(&w->program, BAYER_TABLE, 3,
			      BPS170_BAYER_ACTIVITY_POINTS);
	for (i = 0; i < BPS170_BAYER_ACTIVITY_POINTS; i++)
		t[i] = cpu_to_le32(cfg->activity_factor[i]);
	t = ipe_program_table(&w->program, BAYER_TABLE, 4,
			      BPS170_BAYER_DARK_POINTS);
	for (i = 0; i < BPS170_BAYER_DARK_POINTS; i++)
		t[i] = cpu_to_le32(cfg->dark_factor[i]);
}

static int check_black_level(const void *block)
{
	const struct vfe170_params_black_level *cfg = block;

	return cfg->offset > GENMASK(13, 0) || cfg->gain > GENMASK(16, 0) ?
		-EINVAL : 0;
}

static void put_black_level(struct writer *w)
{
	const struct vfe170_params_black_level *cfg = &w->params->black_level;
	struct bps_fw_bayer_filter *s = &w->p->settings.bayer_filter;
	/* The first two hold thresholds of the channels */
	u32 regs[BLACK_NUM_REGS] = { 0, 0, cfg->offset, cfg->gain };

	ipe_program_registers(&w->program, BLACK_REGISTERS, regs,
			      BLACK_NUM_REGS);
	s->enable = cpu_to_le32(1);
	s->black_level = cpu_to_le32(1);
}

/* -----------------------------------------------------------------------------
 * Noise reduction behind the colour conversion
 */

#define NOISE_REGISTERS		0x3c68
#define NOISE_NUM_REGS		48
#define NOISE_TABLE		0x3c08

#define NOISE(member, ...)						\
	IPE_ARRAY(bps170_params_noise_reduction, member, __VA_ARGS__)
#define NOISE1(member, ...)						\
	IPE_FIELD(bps170_params_noise_reduction, member, __VA_ARGS__)

static const struct ipe_field noise_fields[] = {
	NOISE(blend[0], BPS170_NOISE_LEVELS, 0, 0, 8, 4, 8),
	NOISE1(chroma_gap[1], 9, 0, 4),
	NOISE1(chroma_low[1], 9, 4, 8),
	NOISE1(chroma_gap[0], 9, 12, 4),
	NOISE1(chroma_low[0], 9, 16, 8),
	NOISE1(chroma_scale, 10, 0, 4),
	NOISE1(chroma_gain, 10, 4, 6),
	NOISE(chroma[0], BPS170_NOISE_CHROMA_POINTS, 11, 0, 6, 5, 6),
	NOISE1(skin.hue_max, 16, 0, 8),
	NOISE1(skin.hue_min, 16, 8, 10),
	NOISE1(skin.luma_min, 16, 20, 8),
	NOISE1(skin_strength, 16, 28, 2),
	NOISE1(skin.luma_max, 17, 0, 8),
	NOISE1(skin.transition, 17, 8, 8),
	NOISE1(skin.transition_neutral, 17, 16, 8),
	NOISE1(skin.boundary, 17, 24, 4),
	NOISE1(skin.saturation_max_slope, 18, 0, 8),
	NOISE1(skin.saturation_min_slope, 18, 8, 8),
	NOISE1(skin.saturation_max, 18, 16, 8),
	NOISE1(skin.saturation_min, 18, 24, 8),
	/* Registers 19 to 30: positions of faces */
	RADIAL(bps170_params_noise_reduction, radial, 31),
	/* Registers 43 to 45: distance from the centre */
	NOISE1(lowpass_threshold[1], 46, 0, 8),
	NOISE1(lowpass_threshold[0], 46, 8, 8),
	NOISE1(lowpass_shift, 46, 16, 4),
	NOISE1(blend_limit, 47, 0, 8),
	NOISE1(blend_shift, 47, 8, 4),
	NOISE1(fine_shift, 47, 12, 4),
	NOISE1(luma_shift, 47, 16, 4),
};

static int check_noise_reduction(const void *block)
{
	const struct bps170_params_noise_reduction *cfg = block;

	if (ipe_check_fields(noise_fields, ARRAY_SIZE(noise_fields), cfg) ||
	    check_max8(cfg->luma, BPS170_NOISE_LEVELS, 63) ||
	    check_max8(cfg->fine_threshold, BPS170_NOISE_POINTS, 63) ||
	    check_max8(cfg->fine_level, BPS170_NOISE_POINTS, 63) ||
	    check_max8(cfg->blend_chroma, BPS170_NOISE_POINTS, 31) ||
	    check_max8(cfg->skin_gain, BPS170_NOISE_POINTS, 31))
		return -EINVAL;
	return 0;
}

static void put_noise_reduction(struct writer *w)
{
	const struct bps170_params_noise_reduction *cfg =
		&w->params->noise_reduction;
	struct bps_fw_noise *s = &w->p->settings.noise;
	struct radius r = get_radius(w);
	u32 regs[NOISE_NUM_REGS] = {
		[43] = r.x << 16 | r.y,
		[44] = r.square,
		[45] = r.scale << 8 | r.shift,
	};
	u32 flags = cfg->flags;

	if (!(flags & BPS170_NOISE_BLEND))
		flags &= ~(BPS170_NOISE_BLEND_CHROMA | BPS170_NOISE_BLEND_SKIN);

	ipe_set_fields(noise_fields, ARRAY_SIZE(noise_fields), cfg, regs);
	ipe_program_registers(&w->program, NOISE_REGISTERS, regs, NOISE_NUM_REGS);

	s->enable = cpu_to_le32(1);
	s->blend_snr = flag(flags, BPS170_NOISE_BLEND_SKIN);
	s->blend_cnr = flag(flags, BPS170_NOISE_BLEND_CHROMA);
	s->blend = flag(flags, BPS170_NOISE_BLEND);
	s->lpf3 = flag(flags, BPS170_NOISE_LOWPASS);
	s->fnr = flag(flags, BPS170_NOISE_FINE);
	s->snr = flag(flags, BPS170_NOISE_SKIN);
	s->cnr = flag(flags, BPS170_NOISE_CHROMA);
	s->rnr = flag(flags, BPS170_NOISE_RADIAL);
	s->lnr = flag(flags, BPS170_NOISE_LUMA);
	s->skin_strength = cpu_to_le32(cfg->skin_strength);
}

/* A table with the start and the end of each segment, the last one is flat */
static void load_noise_curve(struct writer *w, unsigned int select,
			     const u8 *values, unsigned int count,
			     unsigned int width)
{
	__le32 *t = ipe_program_table(&w->program, NOISE_TABLE, select, count);
	unsigned int i;

	for (i = 0; i < count; i++)
		t[i] = cpu_to_le32(values[i] |
				   values[min(i + 1, count - 1)] << width);
}

static void load_noise_values(struct writer *w, unsigned int select,
			      const u8 *values, unsigned int count)
{
	__le32 *t = ipe_program_table(&w->program, NOISE_TABLE, select, count);
	unsigned int i;

	for (i = 0; i < count; i++)
		t[i] = cpu_to_le32(values[i]);
}

static void load_noise_reduction(struct writer *w)
{
	const struct bps170_params_noise_reduction *cfg =
		&w->params->noise_reduction;
	unsigned int i;
	__le32 *t;

	load_noise_curve(w, 1, cfg->luma, BPS170_NOISE_LEVELS, 6);
	t = ipe_program_table(&w->program, NOISE_TABLE, 2, BPS170_NOISE_POINTS);
	for (i = 0; i < BPS170_NOISE_POINTS; i++) {
		unsigned int next = min(i + 1, BPS170_NOISE_POINTS - 1U);

		t[i] = cpu_to_le32(cfg->fine_gain[i] | cfg->fine_gain[next] << 8 |
				   cfg->fine_threshold[i] << 16 |
				   cfg->fine_threshold[next] << 22);
	}
	load_noise_curve(w, 3, cfg->fine_level, BPS170_NOISE_POINTS, 6);
	load_noise_values(w, 4, cfg->skin_gain, BPS170_NOISE_POINTS);
	load_noise_curve(w, 5, cfg->lowpass, BPS170_NOISE_POINTS, 8);
	load_noise_values(w, 6, cfg->blend_chroma, BPS170_NOISE_POINTS);
}

/* -----------------------------------------------------------------------------
 * Blocks of the VFE
 */

static int check_linearization(const void *block)
{
	const struct vfe170_params_linearization *cfg = block;
	unsigned int c, i;

	for (c = 0; c < VFE170_NUM_CH; c++) {
		if (ipe_check_max(cfg->knee[c], VFE170_LIN_KNEES, 0x3fff) ||
		    ipe_check_max(cfg->base[c], VFE170_LIN_SEGMENTS, 0x3fff))
			return -EINVAL;
		for (i = 1; i < VFE170_LIN_KNEES; i++)
			if (cfg->knee[c][i] < cfg->knee[c][i - 1])
				return -EINVAL;
		for (i = 0; i < VFE170_LIN_SEGMENTS; i++)
			if (cfg->slope[c][i] > GENMASK(17, 0))
				return -EINVAL;
	}
	return 0;
}

static void put_linearization(struct writer *w)
{
	u32 regs[BPS_LINEARIZATION_REGS];

	bps_linearization(&w->params->linearization, regs, w->params->scratch);
	ipe_program_registers(&w->program, BPS_LINEARIZATION, regs,
			      BPS_LINEARIZATION_REGS);
	w->p->settings.linearization = cpu_to_le32(1);
}

static void load_linearization(struct writer *w)
{
	u32 regs[BPS_LINEARIZATION_REGS];

	bps_linearization(&w->params->linearization, regs, w->params->scratch);
	put_table(w, BPS_LINEARIZATION_DMI, BPS_LINEARIZATION_LUT,
		  w->params->scratch, BPS_LINEARIZATION_WORDS);
}

static int check_channel_gain(const void *block)
{
	const struct vfe170_params_channel_gain *cfg = block;

	return ipe_check_max(cfg->gain, VFE170_NUM_CH, 0x7fff);
}

static void put_channel_gain(struct writer *w)
{
	struct bps_fw_defects *s = &w->p->settings.defects;
	u32 regs[BPS_DEMUX_REGS];

	bps_channel_gain(&w->params->channel_gain, w->order, regs);
	ipe_program_registers(&w->program, BPS_DEMUX, regs, BPS_DEMUX_REGS);
	/* The correction of defective pixels has got the switch */
	s->enable = cpu_to_le32(1);
	s->channel_balance = cpu_to_le32(1);
}

static int check_lens_shading(const void *block)
{
	const struct vfe170_params_lens_shading *cfg = block;
	unsigned int c, row;

	for (c = 0; c < VFE170_NUM_CH; c++)
		for (row = 0; row < VFE170_LSC_ROWS; row++)
			if (ipe_check_max(cfg->gain[c][row], VFE170_LSC_COLUMNS,
					  0x1fff))
				return -EINVAL;
	return 0;
}

/* Calculate the registers and the tables, unless they are for another size */
static bool get_lens_shading(struct writer *w, u32 *regs,
			     struct bps_lens_shading_setup *setup)
{
	u32 *table = w->params->scratch;

	return bps_lens_shading(&w->params->lens_shading, w->width, w->height,
				regs, table, table + BPS_LENS_SHADING_WORDS,
				setup);
}

static void put_lens_shading(struct writer *w)
{
	struct bps_lens_shading_setup setup;
	u32 regs[BPS_LENS_SHADING_REGS];

	if (!get_lens_shading(w, regs, &setup))
		return;
	ipe_program_registers(&w->program, BPS_LENS_SHADING, regs,
			      BPS_LENS_SHADING_REGS);
	w->p->settings.shading = (struct bps_fw_shading) {
		.enable = cpu_to_le32(1),
		.num_subgrids = cpu_to_le32(setup.num_subblocks),
		.subgrid_width = cpu_to_le32(setup.subgrid_width),
		.grid_width = cpu_to_le32(setup.mesh_grid_bwidth),
		.first_cell = cpu_to_le32(setup.start_block_index),
		.first_subgrid = cpu_to_le32(setup.start_subgrid_index),
		.top_left = cpu_to_le32(setup.top_left_coordinate),
		.num_columns = cpu_to_le32(setup.num_horizontal_mesh_gains),
		.first_cell_y = cpu_to_le32(setup.init_block_y),
		.first_subgrid_y = cpu_to_le32(setup.init_subblock_y),
		.first_y = cpu_to_le32(setup.init_pixel_y),
	};
}

static void load_lens_shading(struct writer *w)
{
	const u32 *table = w->params->scratch;
	struct bps_lens_shading_setup setup;
	u32 regs[BPS_LENS_SHADING_REGS];

	if (!get_lens_shading(w, regs, &setup))
		return;
	put_table(w, BPS_LENS_SHADING_DMI, BPS_LENS_SHADING_LUT_GR_R, table,
		  BPS_LENS_SHADING_WORDS);
	put_table(w, BPS_LENS_SHADING_DMI, BPS_LENS_SHADING_LUT_GB_B,
		  table + BPS_LENS_SHADING_WORDS, BPS_LENS_SHADING_WORDS);
}

static int check_white_balance(const void *block)
{
	const struct bps170_params_white_balance *cfg = block;

	return ipe_check_max(cfg->gain, ARRAY_SIZE(cfg->gain), 0x7fff);
}

static void put_white_balance(struct writer *w)
{
	u32 regs[BPS_WHITE_BALANCE_REGS];

	bps_white_balance(&w->params->white_balance, regs);
	ipe_program_registers(&w->program, BPS_WHITE_BALANCE, regs,
			      BPS_WHITE_BALANCE_REGS);
}

static void put_demosaic(struct writer *w)
{
	struct bps_demosaic_setup setup;
	u32 regs[BPS_DEMOSAIC_REGS];

	bps_demosaic(regs, &setup);
	ipe_program_registers(&w->program, BPS_DEMOSAIC, regs, BPS_DEMOSAIC_REGS);
	w->p->settings.demosaic = (struct bps_fw_demosaic) {
		.enable = cpu_to_le32(1),
		.cosited = cpu_to_le32(setup.cosited_rgb_en),
		.no_direction_g = cpu_to_le32(setup.dir_g_interp_dis),
		.no_direction_rb = cpu_to_le32(setup.dir_rb_interp_dis),
		.clamp_g = cpu_to_le32(setup.dyn_g_clamp_en),
		.clamp_rb = cpu_to_le32(setup.dyn_rb_clamp_en),
	};
}

static int check_color_correction(const void *block)
{
	const struct vfe170_params_color_correction *cfg = block;
	unsigned int row;

	for (row = 0; row < 3; row++)
		if (ipe_check_signed(cfg->coeff[row], 3, 2048))
			return -EINVAL;
	return ipe_check_signed(cfg->offset, 3, 1024) || cfg->shift > 3 ?
		-EINVAL : 0;
}

static void put_color_correction(struct writer *w)
{
	u32 regs[BPS_COLOR_CORRECTION_REGS];

	bps_color_correction(&w->params->color_correction, regs);
	ipe_program_registers(&w->program, BPS_COLOR_CORRECTION, regs,
			      BPS_COLOR_CORRECTION_REGS);
	w->p->settings.color_correction = cpu_to_le32(1);
}

static int check_tone_mapping(const void *block)
{
	const struct vfe170_params_tone_mapping *cfg = block;
	unsigned int i;

	for (i = 0; i < VFE170_TONE_SEGMENTS; i++)
		if (cfg->base[i] > GENMASK(17, 0) ||
		    cfg->slope[i] < -(1 << 25) || cfg->slope[i] >= 1 << 25)
			return -EINVAL;
	return 0;
}

static void put_tone_mapping(struct writer *w)
{
	w->p->settings.tone_mapping = cpu_to_le32(1);
}

static void load_tone_mapping(struct writer *w)
{
	bps_tone_mapping(&w->params->tone_mapping, w->params->scratch);
	put_table(w, BPS_TONE_MAPPING_DMI, BPS_TONE_MAPPING_LUT,
		  w->params->scratch, BPS_TONE_MAPPING_WORDS);
}

static int check_gamma(const void *block)
{
	const struct vfe170_params_gamma *cfg = block;
	unsigned int c;

	for (c = 0; c < ARRAY_SIZE(cfg->lut); c++)
		if (ipe_check_max(cfg->lut[c], VFE170_GAMMA_POINTS - 1, 1023) ||
		    cfg->lut[c][VFE170_GAMMA_POINTS - 1] > 1024)
			return -EINVAL;
	return 0;
}

static void put_gamma(struct writer *w)
{
	w->p->settings.gamma = cpu_to_le32(1);
}

static void load_gamma(struct writer *w)
{
	u32 *table = w->params->scratch;
	u32 *tables[3] = {
		table, table + BPS_GAMMA_WORDS, table + 2 * BPS_GAMMA_WORDS,
	};
	unsigned int i;

	bps_gamma(&w->params->gamma, tables);
	for (i = 0; i < ARRAY_SIZE(tables); i++)
		put_table(w, BPS_GAMMA_DMI, BPS_GAMMA_LUT(i), tables[i],
			  BPS_GAMMA_WORDS);
}

static int check_color_conversion(const void *block)
{
	const struct vfe170_params_color_conversion *cfg = block;
	unsigned int row;

	for (row = 0; row < 3; row++)
		if (ipe_check_signed(cfg->coeff[row], 3, 4096))
			return -EINVAL;
	return ipe_check_max(cfg->offset, 3, 1023) ||
	       ipe_check_max(cfg->min, 3, 1023) ||
	       ipe_check_max(cfg->max, 3, 1023) ? -EINVAL : 0;
}

static void put_color_conversion(struct writer *w)
{
	u32 regs[BPS_COLOR_CONVERSION_REGS];

	bps_color_conversion(&w->params->color_conversion, regs);
	ipe_program_registers(&w->program, BPS_COLOR_CONVERSION, regs,
			      BPS_COLOR_CONVERSION_REGS);
	w->p->settings.color_conversion = cpu_to_le32(1);
}

/* -----------------------------------------------------------------------------
 * All blocks
 */

#define BLOCK(_member)							\
	.offset = offsetof(struct bps_params, _member),			\
	.size = sizeof(((struct bps_params *)NULL)->_member),		\
	.check = check_##_member,					\
	.put = put_##_member
#define TABLES(_member, _program)					\
	.load = load_##_member,						\
	.program = BPS_PROG_##_program

static const struct {
	size_t offset;
	size_t size;
	int (*check)(const void *block);
	/* Write the registers and set the switches */
	void (*put)(struct writer *w);
	/* Load the tables, which are a program of their own */
	void (*load)(struct writer *w);
	enum bps_program_type program;
} blocks[BPS_NUM_BLOCKS] = {
	[BPS170_PARAMS_LINEARIZATION] = {
		BLOCK(linearization),
		TABLES(linearization, LINEARIZATION),
	},
	[BPS170_PARAMS_DEFECT_PIXELS] = {
		BLOCK(defect_pixels),
		TABLES(defect_pixels, DEFECT_PIXELS),
	},
	[BPS170_PARAMS_CHANNEL_GAIN] = {
		BLOCK(channel_gain),
	},
	[BPS170_PARAMS_GREEN_IMBALANCE] = {
		BLOCK(green_imbalance),
		TABLES(green_imbalance, GREEN_IMBALANCE),
	},
	[BPS170_PARAMS_BAYER_NOISE_REDUCTION] = {
		BLOCK(bayer_noise_reduction),
		TABLES(bayer_noise_reduction, BAYER_FILTER),
	},
	[BPS170_PARAMS_BLACK_LEVEL] = {
		BLOCK(black_level),
	},
	[BPS170_PARAMS_LENS_SHADING] = {
		BLOCK(lens_shading),
		TABLES(lens_shading, LENS_SHADING),
	},
	[BPS170_PARAMS_WHITE_BALANCE] = {
		BLOCK(white_balance),
	},
	[BPS170_PARAMS_COLOR_CORRECTION] = {
		BLOCK(color_correction),
	},
	[BPS170_PARAMS_TONE_MAPPING] = {
		BLOCK(tone_mapping),
		TABLES(tone_mapping, TONE_MAPPING),
	},
	[BPS170_PARAMS_GAMMA] = {
		BLOCK(gamma),
		TABLES(gamma, GAMMA),
	},
	[BPS170_PARAMS_COLOR_CONVERSION] = {
		BLOCK(color_conversion),
	},
	[BPS170_PARAMS_NOISE_REDUCTION] = {
		BLOCK(noise_reduction),
		TABLES(noise_reduction, NOISE_REDUCTION),
	},
};

size_t bps_params_block_size(unsigned int type)
{
	return blocks[type].size;
}

/* Returns an error if a value does not fit into its register */
int bps_params_check(unsigned int type, const void *block)
{
	return blocks[type].check(block);
}

/* Use a block from now on, NULL switches it off */
void bps_params_store(struct bps_params *params, unsigned int type,
		      const void *block)
{
	__assign_bit(type, &params->enabled, block);
	if (block)
		memcpy((void *)params + blocks[type].offset, block,
		       blocks[type].size);
}

/**
 * bps_params_apply() - Add the programs and settings of all blocks to a packet
 * @params: Parameters, the scratch memory in there is overwritten
 * @p: Packet that has been initialized
 * @packet: Address of the packet for the hardware
 * @io: Images of the frame
 *
 * An input image that is not a raw one only goes through the noise reduction.
 *
 * Return: 0, or -EINVAL if the lens shading correction is for another size
 */
int bps_params_apply(struct bps_params *params, struct bps_packet *p, u32 packet,
		     const struct bps_fw_config_io *io)
{
	const struct ipe_fw_image *in = &io->images[BPS_IN];
	struct writer w = {
		.p = p,
		.params = params,
		.program = {
			.commands = p->commands,
			.commands_addr = packet + offsetof(struct bps_packet, commands),
			.max_commands = ARRAY_SIZE(p->commands),
			.tables = p->tables,
			.tables_addr = packet + offsetof(struct bps_packet, tables),
			.max_tables = ARRAY_SIZE(p->tables),
		},
		.width = le32_to_cpu(in->width),
		.height = le32_to_cpu(in->height),
		.order = le32_to_cpu(in->bayer_order),
	};
	unsigned long enabled = params->enabled;
	unsigned int type, start;

	if (in->format == cpu_to_le32(BPS_FMT_BAYER_10P)) {
		p->settings.defects.bayer_order = in->bayer_order;
		put_demosaic(&w);
	} else {
		enabled &= BIT(BPS170_PARAMS_NOISE_REDUCTION);
	}
	for_each_set_bit(type, &enabled, BPS_NUM_BLOCKS)
		blocks[type].put(&w);
	ipe_program_end(&w.program, &p->list.head, ARRAY_SIZE(p->list.programs),
			IPE_PROG_REGISTERS, 0);

	for_each_set_bit(type, &enabled, BPS_NUM_BLOCKS) {
		if (!blocks[type].load)
			continue;
		start = w.program.num_commands;
		blocks[type].load(&w);
		ipe_program_end(&w.program, &p->list.head,
				ARRAY_SIZE(p->list.programs),
				blocks[type].program, start);
	}

	if (test_bit(BPS170_PARAMS_LENS_SHADING, &enabled) &&
	    !p->settings.shading.enable)
		return -EINVAL;
	return 0;
}
