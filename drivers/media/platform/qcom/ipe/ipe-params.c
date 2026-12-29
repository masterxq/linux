// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 IPE - register programs of the image processing blocks
 *
 * The values of the parameters go into bit fields of registers and into tables.
 * The command DMA of the IPE loads them from the packet. This file only uses the
 * calculation of the stripes, so that it can be tested on its own.
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/overflow.h>
#include <linux/string.h>

#include "ipe-packet.h"
#include "ipe-params.h"
#include "ipe-program.h"
#include "ipe-stripe.h"

struct writer {
	struct ipe_packet *p;
	struct ipe_program_writer program;
};

static void end_program(struct writer *w, struct ipe_packet_list *list,
			enum ipe_program_type type, unsigned int start)
{
	ipe_program_end(&w->program, &list->head, ARRAY_SIZE(list->programs),
			type, start);
}

/* -----------------------------------------------------------------------------
 * Noise reduction
 */

/* The registers have got gaps. The indices below count without them. */
static const struct {
	u16 offset;
	u16 count;
} nr_ranges[] = {
	{ 0x1c70, 1 }, { 0x1c80, 32 }, { 0x1d00, 1 }, { 0x1d40, 12 },
	{ 0x1d70, 22 }, { 0x1dd0, 14 }, { 0x1e28, 45 }, { 0x1edc, 125 },
	{ 0x20f0, 75 },
};

#define NR_NUM_REGS		327

#define NR(member, ...)	IPE_ARRAY(ipe170_params_noise_reduction, member, __VA_ARGS__)
#define NR1(member, ...) IPE_FIELD(ipe170_params_noise_reduction, member, __VA_ARGS__)

/* A curve with 10 bit thresholds and one with 8 bit */
#define NR_CURVE10(curve, reg)						\
	NR(curve.value[0], 17, reg, 0, 10, 3, 10),			\
	NR(curve.slope[0], 8, reg + 6, 0, 11, 2, 16),			\
	NR(curve.limit[0], 2, reg + 10, 0, 10, 2, 12)
#define NR_CURVE8(curve, reg)						\
	NR(curve.value[0], 17, reg, 0, 8, 4, 8),			\
	NR(curve.slope[0], 8, reg + 5, 0, 9, 3, 10),			\
	NR(curve.limit[0], 2, reg + 8, 0, 8, 2, 8)

#define NR_KERNEL(kernel, reg)						\
	NR1(kernel.centre, reg, 0, 2),					\
	NR(kernel.tap[0], 2, reg, 3, 2, 2, 3),				\
	NR(kernel.tap[2], 9, reg, 9, 2, 9, 2),				\
	NR1(kernel.rest, reg, 27, 4)

#define NR_SCALE(scale_, reg, width)					\
	NR1(scale_.scale, reg, 0, 6),					\
	NR1(scale_.offset, reg, 6, width)

#define NR_LUMA_REFERENCE(row, reg)					\
	NR(luma_reference[row][0], 5, reg, 0, 6, 5, 6)
#define NR_CHROMA_REFERENCE(row, reg)					\
	NR(chroma_reference[row][0], 4, reg, 0, 6, 4, 6)

static const struct ipe_field nr_fields[] = {
	/* Indications */
	NR(indications.luma_size[0], 2, 4, 0, 1, 2, 1),
	NR1(indications.luma_mode, 4, 2, 3),
	NR1(indications.luma_shift, 4, 12, 3),
	NR1(indications.luma[0], 5, 0, 3),
	NR1(indications.luma[1], 5, 3, 4),
	NR1(indications.luma[2], 5, 7, 5),
	NR1(indications.luma2[0], 6, 0, 3),
	NR1(indications.luma2[1], 6, 3, 4),
	NR1(indications.luma2[2], 6, 7, 5),
	NR1(indications.chroma_size, 7, 0, 1),
	NR1(indications.chroma_mode, 7, 1, 3),
	NR1(indications.chroma_shift, 7, 11, 3),
	NR1(indications.chroma[0], 8, 0, 3),
	NR1(indications.chroma[1], 8, 3, 4),
	NR1(indications.chroma[0], 9, 0, 3),
	NR1(indications.chroma[1], 9, 3, 4),
	NR1(lowpass_threshold, 31, 23, 3),
	NR1(lowpass_weight, 31, 26, 5),

	/* Second chroma filter */
	NR1(filter2.mode, 37, 0, 3),
	NR1(filter2.threshold[0], 38, 0, 4),
	NR1(filter2.threshold[1], 39, 0, 4),
	NR1(filter2.threshold[2], 40, 0, 5),
	NR1(filter2.threshold[3], 41, 0, 6),
	NR1(filter2.shift, 42, 0, 2),
	NR1(filter2.edge_mode, 43, 0, 2),
	NR1(filter2.edge[0], 43, 2, 4),
	NR1(filter2.edge[1], 43, 9, 5),
	NR1(filter2.edge2_mode, 44, 0, 2),
	NR(filter2.edge2[0], 2, 44, 2, 3, 2, 3),
	NR1(filter2.edge2[2], 44, 8, 4),
	NR(filter2.edge2[3], 2, 44, 12, 5, 2, 5),
	NR1(filter2.edge2_mode, 45, 0, 2),
	NR(filter2.edge2[0], 2, 45, 2, 3, 2, 3),
	NR1(filter2.edge2[2], 45, 8, 4),
	NR1(filter2.edge2[4], 45, 17, 5),
	NR1(filter2.edge2[5], 45, 12, 5),

	/* Blending */
	NR(blend.luma[0][0], 20, 52, 0, 8, 4, 8),
	NR(blend.detail[0][0], 20, 57, 0, 8, 4, 8),
	NR(blend.chroma[0][0], 12, 62, 0, 8, 2, 8),

	/* Luma and chroma filter */
	NR(radial.luma[0][0], 17, 82, 0, 11, 2, 16),
	NR(radial.luma[1][0], 17, 91, 0, 11, 2, 16),
	NR(radial.chroma[0][0], 17, 100, 0, 11, 2, 16),
	NR(radial.chroma[1][0], 17, 109, 0, 11, 2, 16),
	NR1(luma_gain, 127, 0, 7),
	NR_CURVE10(luma[0], 130),
	NR_CURVE8(luma[1], 141),
	NR_CURVE8(luma[2], 150),
	NR1(chroma_gain, 159, 0, 7),
	NR_CURVE10(chroma[0], 162),
	NR_CURVE8(chroma[1], 173),
	NR_CURVE8(chroma[2], 182),
	NR(luma_size[0], 2, 191, 0, 3, 2, 12),
	NR1(luma_shift[0], 191, 3, 2),
	NR1(luma_shift[1], 191, 15, 2),
	NR_KERNEL(kernel[0], 192),
	NR_KERNEL(kernel[1], 193),
	NR(luma_shape[0], 2, 194, 0, 24, 1, 0),
	NR_SCALE(luma_scale[0], 199, 11),
	NR_SCALE(luma_scale[1], 200, 11),
	NR_SCALE(luma_scale[2], 201, 11),
	NR_SCALE(luma_scale[3], 202, 9),
	NR_SCALE(luma_scale[4], 203, 9),
	NR_SCALE(luma_scale[5], 204, 11),
	NR_SCALE(luma_scale[6], 205, 11),
	NR_SCALE(luma_scale[7], 206, 9),
	NR_SCALE(luma_scale[8], 207, 9),
	NR_LUMA_REFERENCE(0, 208),
	NR_LUMA_REFERENCE(0, 209),
	NR_LUMA_REFERENCE(1, 210),
	NR_LUMA_REFERENCE(1, 211),
	NR_LUMA_REFERENCE(0, 212),
	NR_LUMA_REFERENCE(1, 213),
	NR_LUMA_REFERENCE(0, 214),
	NR_LUMA_REFERENCE(1, 215),
	NR_LUMA_REFERENCE(1, 216),
	NR1(chroma_size, 217, 0, 2),
	NR1(grey.luma_mode, 217, 6, 2),
	NR(chroma_level[0], 2, 218, 0, 8, 2, 8),
	NR(chroma_slope[0], 2, 219, 0, 12, 2, 12),
	NR1(grey.chroma_slope, 220, 0, 12),
	NR1(grey.chroma_offset, 220, 16, 12),
	NR1(grey.luma_slope, 221, 0, 13),
	NR1(grey.luma_offset, 221, 16, 11),
	NR1(grey.luma_factor[0], 223, 0, 6),
	NR1(grey.luma_factor[1], 224, 0, 7),
	NR(grey.factor[0], 3, 225, 0, 8, 3, 8),
	NR1(grey.factor[3], 226, 0, 10),
	NR1(grey.threshold[0], 227, 0, 10),
	NR(grey.threshold[1], 2, 227, 12, 8, 2, 8),
	NR1(grey.threshold[0], 228, 0, 10),
	NR(grey.threshold[1], 2, 228, 12, 8, 2, 8),
	NR(chroma_shape[0], 2, 229, 0, 16, 1, 0),
	NR_SCALE(chroma_scale[0], 233, 11),
	NR_SCALE(chroma_scale[1], 234, 9),
	NR_SCALE(chroma_scale[2], 235, 9),
	NR_SCALE(chroma_scale[3], 236, 9),
	NR_SCALE(chroma_scale[4], 237, 9),
	NR_SCALE(chroma_scale[5], 238, 11),
	NR_SCALE(chroma_scale[6], 239, 11),
	NR_SCALE(chroma_scale[7], 240, 9),
	NR_SCALE(chroma_scale[8], 241, 9),
	NR_CHROMA_REFERENCE(0, 242),
	NR_CHROMA_REFERENCE(0, 243),
	NR_CHROMA_REFERENCE(1, 244),
	NR_CHROMA_REFERENCE(1, 245),
	NR_CHROMA_REFERENCE(0, 246),
	NR_CHROMA_REFERENCE(1, 247),
	NR_CHROMA_REFERENCE(0, 248),
	NR_CHROMA_REFERENCE(1, 249),
	NR_CHROMA_REFERENCE(2, 250),
	NR_CHROMA_REFERENCE(1, 251),
};

#define NR_NO_KERNEL		5

static const struct ipe_field nr_lowpass_fields[] = {
	NR1(luma_lowpass.range, 22, 4, 2),
	NR1(luma_lowpass.kernel, 24, 0, 3),
	NR1(luma_lowpass.strength[0], 24, 6, 2),
	NR1(luma_lowpass.strength[1], 24, 8, 3),
	NR1(luma_lowpass.shift[0], 24, 11, 3),
	NR1(luma_lowpass.shift[0], 24, 14, 3),
	NR1(luma_lowpass.strength[0], 24, 17, 2),
	NR1(luma_lowpass.strength[1], 24, 19, 3),
	NR1(luma_lowpass.shift[1], 24, 22, 3),
	NR1(luma_lowpass.weight[0], 26, 0, 5),
	NR1(luma_lowpass.level[0], 26, 5, 3),
	NR1(luma_lowpass.rest[0], 26, 8, 5),
	NR1(luma_lowpass.weight[1], 26, 13, 5),
	NR1(luma_lowpass.weight2[0], 26, 18, 5),
	NR1(luma_lowpass.level[1], 26, 23, 3),
	NR1(luma_lowpass.rest[1], 26, 26, 5),
	NR1(luma_lowpass.weight[2], 27, 0, 5),
	NR1(luma_lowpass.weight2[1], 27, 5, 5),
	NR1(luma_lowpass.level[2], 27, 10, 3),
	NR1(luma_lowpass.rest[2], 27, 13, 5),
	NR1(luma_lowpass.weight[3], 28, 0, 5),
	NR1(luma_lowpass.weight2[2], 28, 5, 5),
	NR1(luma_lowpass.level[3], 28, 10, 3),
	NR1(luma_lowpass.rest[3], 28, 13, 5),
	NR1(luma_lowpass.share[0], 28, 18, 5),
	NR1(luma_lowpass.threshold, 28, 23, 3),
	NR1(luma_lowpass.share[1], 28, 26, 5),
};

/* Without the low pass for luma */
static const struct ipe170_params_noise_reduction nr_no_lowpass = {
	.luma_lowpass = {
		.kernel = NR_NO_KERNEL,
		.range = 2,
		.threshold = 4,
		.level = { 4, 4, 4, 4 },
		.weight = { 10, 10, 10, 10 },
		.weight2 = { 9, 9, 9 },
		.rest = { 10, 10, 10, 10 },
		.share = { 10, 10 },
	},
};

/* Values without a parameter: neutral weights and shapes of filters */
static const struct {
	u16 reg;
	u16 count;
	u32 value;
} nr_defaults[] = {
	/* The filters for the pixels have got other bypass bits */
	{ 2, 1, BIT(0) | BIT(3) },
	{ 4, 1, 1 << 5 | 1 << 8 },
	{ 5, 2, 1 << 12 | 3 << 13 | 5 << 15 },
	{ 7, 1, 1 << 4 | 1 << 7 },
	{ 8, 2, 1 << 7 | 3 << 8 },
	/* Low pass for chroma */
	{ 25, 1, 0x00000006 },
	{ 29, 1, 0x2aa54aaa },
	{ 30, 1, 0x0001552a },
	{ 31, 1, 0x0029552a },
	{ 32, 1, 0x0001552a },
	{ 51, 1, 1 << 3 | 2 << 5 },
	{ 69, 1, 1 << 18 | 1 << 19 },
	{ 71, 1, 2 << 1 },
	{ 72, 1, 1 },
	{ 197, 1, 0xffff0000 },
	{ 198, 1, 0xff00 },
	{ 217, 1, 1 << 8 | 1 << 15 },
	{ 222, 1, 64 },
	{ 231, 1, 0xffff0000 },
	{ 232, 1, 0xff00 },
	/* The first filter for chroma is not used */
	{ 252, 1, 1 },
	{ 304, 1, 0x80808080 },
	{ 305, 1, 0x80 },
	{ 306, 1, 0x80808080 },
	{ 307, 1, 0x80 },
	{ 308, 1, 0x80808080 },
	{ 309, 1, 0x80 },
};

/* Bits that are set if a part is used, and if it is not used */
static const struct {
	u32 flag;
	u8 reg;
	u32 on;
	u32 off;
} nr_switches[] = {
	{ IPE170_NR_INDICATIONS_LUMA, 2, 0, BIT(2) },
	{ IPE170_NR_INDICATIONS_CHROMA, 2, 0, BIT(5) },
	{ IPE170_NR_CHROMA_LOWPASS, 2, 0, BIT(4) },
	{ IPE170_NR_LUMA_LOWPASS, 2, 0, BIT(1) },
	{ IPE170_NR_FILTER2, 34, 0, BIT(0) },
	{ IPE170_NR_FILTER2, 42, 1 << 2, 0 },
	{ IPE170_NR_FILTER2_EDGE, 43, 4 << 6 | 4 << 14 | 4 << 17, 0 },
	{ IPE170_NR_BLEND_LUMA, 46, 0, BIT(0) },
	{ IPE170_NR_BLEND_CHROMA, 47, 0, BIT(0) },
	{ IPE170_NR_NO_BLEND_CURVE, 50, BIT(4), 0 },
	{ IPE170_NR_BLEND_DETAIL_SAME, 50, BIT(5), 0 },
	{ IPE170_NR_BLEND_LUMA_SAME, 50, BIT(6), 0 },
	{ IPE170_NR_BLEND_GREY, 51, BIT(0) | BIT(1) | BIT(2), 0 },
	{ IPE170_NR_BLEND_CHROMA_SAME, 51, BIT(11), 0 },
	{ IPE170_NR_LUMA, 69, 0, BIT(1) | BIT(10) },
	{ IPE170_NR_CHROMA, 69, 0, BIT(2) | BIT(11) | BIT(15) },
	{ IPE170_NR_RADIAL, 69, 0, BIT(8) },
	{ IPE170_NR_GREY, 69, 0, BIT(9) },
	{ IPE170_NR_LUMA_REFERENCE, 69, 0, BIT(16) },
	{ IPE170_NR_CHROMA_REFERENCE, 69, 0, BIT(17) },
	{ IPE170_NR_GREY_BY_LUMA, 71, 0, BIT(0) },
	{ IPE170_NR_GREY_BY_CHROMA, 71, BIT(14), 0 },
	{ IPE170_NR_GREY_CHROMA, 217, BIT(17), 0 },
	{ IPE170_NR_GREY_LUMA, 217, BIT(18), 0 },
};

#define NR_ALL_FLAGS		GENMASK(24, 0)

static int check_noise_reduction(const void *block)
{
	const struct ipe170_params_noise_reduction *nr = block;

	if (nr->flags & ~NR_ALL_FLAGS || nr->radial.range > 7 ||
	    nr->radial.x_start != sign_extend32(nr->radial.x_start, 23) ||
	    nr->radial.y_start != sign_extend32(nr->radial.y_start, 23) ||
	    nr->radial.x_step != sign_extend32(nr->radial.x_step, 16) ||
	    nr->radial.y_step != sign_extend32(nr->radial.y_step, 16))
		return -EINVAL;
	return ipe_check_fields(nr_fields, ARRAY_SIZE(nr_fields), nr) ?:
	       ipe_check_fields(nr_lowpass_fields, ARRAY_SIZE(nr_lowpass_fields), nr);
}

static void apply_noise_reduction(struct writer *w,
				  const struct ipe170_params_noise_reduction *nr,
				  enum ipe_stage stage, bool last, u32 request)
{
	const struct ipe170_params_noise_reduction *lowpass;
	struct ipe_fw_anr *s = &w->p->settings.anr[stage];
	unsigned int start = w->program.num_commands, index = 0, i;
	u32 regs[NR_NUM_REGS] = {};
	u32 flags = nr->flags;

	if (last)
		flags &= ~(IPE170_NR_LUMA_REFERENCE | IPE170_NR_CHROMA_REFERENCE |
			   IPE170_NR_FILTER2_REFERENCE | IPE170_NR_BLEND_LUMA |
			   IPE170_NR_BLEND_CHROMA);
	if (stage == IPE_STAGE_FULL)
		flags &= ~(IPE170_NR_INDICATIONS_LUMA |
			   IPE170_NR_INDICATIONS_CHROMA);
	if (!(flags & IPE170_NR_LUMA))
		flags &= ~IPE170_NR_LUMA_REFERENCE;
	if (!(flags & IPE170_NR_CHROMA))
		flags &= ~(IPE170_NR_CHROMA_REFERENCE | IPE170_NR_GREY);

	for (i = 0; i < ARRAY_SIZE(nr_defaults); i++)
		memset32(&regs[nr_defaults[i].reg], nr_defaults[i].value,
			 nr_defaults[i].count);
	for (i = 0; i < ARRAY_SIZE(nr_switches); i++)
		regs[nr_switches[i].reg] |= flags & nr_switches[i].flag ?
			nr_switches[i].on : nr_switches[i].off;
	ipe_set_fields(nr_fields, ARRAY_SIZE(nr_fields), nr, regs);

	lowpass = flags & IPE170_NR_LUMA_LOWPASS ? nr : &nr_no_lowpass;
	ipe_set_fields(nr_lowpass_fields, ARRAY_SIZE(nr_lowpass_fields), lowpass,
		       regs);
	/* The kernel for the other direction */
	if (lowpass->luma_lowpass.kernel != NR_NO_KERNEL)
		regs[24] |= lowpass->luma_lowpass.kernel << 3;

	if (flags & IPE170_NR_RADIAL) {
		memset32(&regs[118], 0x80808080, 8);
		regs[126] = 0x80;
	}

	/* Input from the next smaller stage */
	regs[0] |= last;
	regs[33] |= last;
	if (flags & IPE170_NR_FILTER2) {
		if (!(flags & IPE170_NR_FILTER2_GREY))
			regs[36] |= BIT(2);
		if (!(flags & IPE170_NR_FILTER2_REFERENCE))
			regs[36] |= BIT(3);
		if (!(flags & IPE170_NR_FILTER2_EDGE))
			regs[36] |= BIT(4);
	}
	if (!(flags & (IPE170_NR_INDICATIONS_LUMA | IPE170_NR_LUMA_LOWPASS)))
		regs[1] |= BIT(0);
	if (!(flags & (IPE170_NR_INDICATIONS_CHROMA | IPE170_NR_CHROMA_LOWPASS)))
		regs[1] |= BIT(1);
	if (!(flags & (IPE170_NR_LUMA_REFERENCE | IPE170_NR_CHROMA_REFERENCE)))
		regs[69] |= BIT(12);
	if (!(flags & (IPE170_NR_LUMA | IPE170_NR_CHROMA)))
		regs[68] |= BIT(0);

	for (i = 0; i < ARRAY_SIZE(nr_ranges); i++) {
		ipe_program_registers(&w->program, nr_ranges[i].offset, &regs[index],
				      nr_ranges[i].count);
		index += nr_ranges[i].count;
	}
	end_program(w, &w->p->lists.anr[stage], IPE_PROG_ANR, start);

	s->enable = cpu_to_le32(1);
	s->bypass_luma = cpu_to_le32(!!regs[1]);
	s->bypass_chroma = s->bypass_luma;
	s->bypass_filter2 = cpu_to_le32(regs[34] & 1);
	s->bypass_cylpf = cpu_to_le32(regs[68] & 1);
	s->lnr_x_start = cpu_to_le32(nr->radial.x_start);
	s->lnr_x_inc = cpu_to_le32(nr->radial.x_step);
	s->lnr_y_start = cpu_to_le32(nr->radial.y_start);
	s->lnr_y_inc = cpu_to_le32(nr->radial.y_step);
	s->lnr_radius_range = cpu_to_le32(nr->radial.range);
	s->dither_seed = cpu_to_le32((request & 0xffff) * 2 + 0x17);
}

/* -----------------------------------------------------------------------------
 * Colours
 */

#define CAC(member, ...)						\
	IPE_FIELD(ipe170_params_chromatic_aberration, member, __VA_ARGS__)

static const struct ipe_field cac_fields[] = {
	CAC(luma, 0, 0, 6),
	CAC(chroma, 0, 16, 10),
	CAC(flatness, 1, 0, 10),
	CAC(saturation, 1, 16, 9),
};

static int check_chromatic_aberration(const void *block)
{
	const struct ipe170_params_chromatic_aberration *cac = block;

	if (cac->second > 1)
		return -EINVAL;
	return ipe_check_fields(cac_fields, ARRAY_SIZE(cac_fields), cac);
}

static void apply_chromatic_aberration(struct writer *w,
		const struct ipe170_params_chromatic_aberration *cac)
{
	struct ipe_fw_settings *s = &w->p->settings;
	u32 regs[2] = {};

	ipe_set_fields(cac_fields, ARRAY_SIZE(cac_fields), cac, regs);
	ipe_program_registers(&w->program, 0x5268, regs, ARRAY_SIZE(regs));
	s->cac_enable = cpu_to_le32(1);
	s->cac_second = cpu_to_le32(cac->second);
	s->cac_noise = cpu_to_le32(1);
}

#define CST(member, ...) IPE_ARRAY(ipe170_params_yuv_to_rgb, member, __VA_ARGS__)

static const struct ipe_field yuv_to_rgb_fields[] = {
	CST(coeff[0][0], 3, 0, 0, 13, 2, 16),
	CST(coeff[1][0], 3, 4, 0, 13, 2, 16),
	CST(coeff[2][0], 3, 8, 0, 13, 2, 16),
	CST(input_offset[0], 1, 2, 0, 11, 1, 0),
	CST(input_offset[1], 1, 6, 0, 11, 1, 0),
	CST(input_offset[2], 1, 10, 0, 11, 1, 0),
	CST(output_offset[0], 1, 2, 16, 11, 1, 0),
	CST(output_offset[1], 1, 6, 16, 11, 1, 0),
	CST(output_offset[2], 1, 10, 16, 11, 1, 0),
	CST(min[0], 1, 3, 0, 10, 1, 0),
	CST(min[1], 1, 7, 0, 10, 1, 0),
	CST(min[2], 1, 11, 0, 10, 1, 0),
	CST(max[0], 1, 3, 16, 10, 1, 0),
	CST(max[1], 1, 7, 16, 10, 1, 0),
	CST(max[2], 1, 11, 16, 10, 1, 0),
};

static int check_yuv_to_rgb(const void *block)
{
	return ipe_check_fields(yuv_to_rgb_fields, ARRAY_SIZE(yuv_to_rgb_fields),
			    block);
}

static void apply_yuv_to_rgb(struct writer *w,
			     const struct ipe170_params_yuv_to_rgb *cst)
{
	u32 regs[12] = {};

	ipe_set_fields(yuv_to_rgb_fields, ARRAY_SIZE(yuv_to_rgb_fields), cst, regs);
	ipe_program_registers(&w->program, 0x5a68, regs, ARRAY_SIZE(regs));
	w->p->settings.color_conversion = cpu_to_le32(1);
}

#define CC(member, ...)	IPE_FIELD(ipe170_params_color_correction, member, __VA_ARGS__)

/* The hardware counts green, blue, red */
static const struct ipe_field color_correction_fields[] = {
	CC(coeff[1][1], 0, 0, 12),
	CC(coeff[2][1], 0, 16, 12),
	CC(coeff[0][1], 1, 0, 12),
	CC(coeff[1][2], 2, 0, 12),
	CC(coeff[2][2], 2, 16, 12),
	CC(coeff[0][2], 3, 0, 12),
	CC(coeff[1][0], 4, 0, 12),
	CC(coeff[2][0], 4, 16, 12),
	CC(coeff[0][0], 5, 0, 12),
	CC(offset[1], 6, 0, 11),
	CC(offset[2], 6, 16, 11),
	CC(offset[0], 7, 0, 11),
	CC(shift, 8, 0, 2),
};

static int check_color_correction(const void *block)
{
	return ipe_check_fields(color_correction_fields,
			    ARRAY_SIZE(color_correction_fields), block);
}

static void apply_color_correction(struct writer *w,
		const struct ipe170_params_color_correction *cc)
{
	u32 regs[9] = {};

	ipe_set_fields(color_correction_fields, ARRAY_SIZE(color_correction_fields),
		       cc, regs);
	ipe_program_registers(&w->program, 0x5e68, regs, ARRAY_SIZE(regs));
	w->p->settings.color_correction = cpu_to_le32(1);
}

static int check_gamma(const void *block)
{
	const struct ipe170_params_gamma *gamma = block;
	int c, i;

	for (c = 0; c < 3; c++) {
		if (ipe_check_max(gamma->lut[c], IPE170_GAMMA_POINTS - 1, 1023) ||
		    ipe_check_max(&gamma->lut[c][IPE170_GAMMA_POINTS - 1], 1, 1024))
			return -EINVAL;
		for (i = 0; i < IPE170_GAMMA_POINTS - 1; i++) {
			int delta = gamma->lut[c][i + 1] - gamma->lut[c][i];

			if (delta < -512 || delta > 511)
				return -EINVAL;
		}
	}
	return 0;
}

static void apply_gamma(struct writer *w,
			const struct ipe170_params_gamma *gamma)
{
	/* The hardware counts green, blue, red */
	static const u8 channels[] = { 1, 2, 0 };
	unsigned int start = w->program.num_commands;
	int c, i;

	for (c = 0; c < 3; c++) {
		const u16 *lut = gamma->lut[channels[c]];
		__le32 *table = ipe_program_table(&w->program, 0x6008, c + 1,
					  IPE170_GAMMA_POINTS - 1);

		for (i = 0; i < IPE170_GAMMA_POINTS - 1; i++)
			table[i] = cpu_to_le32(lut[i] |
				((lut[i + 1] - lut[i]) & 0x3ff) << 10);
	}
	end_program(w, &w->p->lists.post_ltm, IPE_PROG_GAMMA, start);
	w->p->settings.gamma = cpu_to_le32(1);
}

#define TABLE(member, ...) IPE_ARRAY(ipe170_params_color_table, member, __VA_ARGS__)

static const struct ipe_field color_table_fields[] = {
	TABLE(hue_shift, 1, 0, 0, 3, 1, 0),
	TABLE(saturation_shift, 1, 1, 0, 2, 1, 0),
	TABLE(ramp[0], 4, 2, 0, 11, 1, 0),
	TABLE(ramp_inverse[0], 2, 6, 0, 11, 1, 0),
	TABLE(boundary, 1, 8, 0, 5, 1, 0),
	TABLE(coeff[0], 2, 9, 0, 8, 1, 0),
};

static int check_color_table(const void *block)
{
	const struct ipe170_params_color_table *lut = block;

	if (ipe_check_max(lut->hue_knee, IPE170_TABLE_HUES, 0x3fff) ||
	    ipe_check_max(lut->saturation_knee, IPE170_TABLE_SATURATIONS, 0xfff) ||
	    ipe_check_max(lut->hue_inverse, IPE170_TABLE_HUES - 1, 0x3fff) ||
	    ipe_check_max(lut->saturation_inverse, IPE170_TABLE_SATURATIONS - 1,
			  0x7ff) ||
	    ipe_check_signed(lut->hue[0], IPE170_TABLE_HUES *
			 IPE170_TABLE_SATURATIONS, 512) ||
	    ipe_check_signed(lut->saturation[0], IPE170_TABLE_HUES *
			 IPE170_TABLE_SATURATIONS, 512))
		return -EINVAL;
	return ipe_check_fields(color_table_fields, ARRAY_SIZE(color_table_fields),
			    lut);
}

/* Four tables, for even and odd hues and saturations */
static void put_color_table(struct writer *w, unsigned int select,
			    const s16 (*lut)[IPE170_TABLE_SATURATIONS])
{
	int odd, i, j;

	for (odd = 0; odd < 4; odd++) {
		__le32 *table = ipe_program_table(&w->program, 0x6208, select + odd, 112);

		for (i = odd >> 1; i < IPE170_TABLE_HUES; i += 2)
			for (j = odd & 1; j < IPE170_TABLE_SATURATIONS; j += 2)
				*table++ = cpu_to_le32(lut[i][j]);
	}
}

static void put_values(struct writer *w, unsigned int select, const u16 *values,
		       unsigned int count)
{
	__le32 *table = ipe_program_table(&w->program, 0x6208, select, count);
	unsigned int i;

	for (i = 0; i < count; i++)
		table[i] = cpu_to_le32(values[i]);
}

static void apply_color_table(struct writer *w,
			      const struct ipe170_params_color_table *lut)
{
	unsigned int start = w->program.num_commands;

	put_color_table(w, 1, lut->hue);
	put_color_table(w, 5, lut->saturation);
	put_values(w, 9, lut->hue_inverse, ARRAY_SIZE(lut->hue_inverse));
	put_values(w, 10, lut->saturation_inverse,
		   ARRAY_SIZE(lut->saturation_inverse));
	put_values(w, 11, lut->hue_knee, ARRAY_SIZE(lut->hue_knee));
	put_values(w, 12, lut->saturation_knee, ARRAY_SIZE(lut->saturation_knee));
	end_program(w, &w->p->lists.post_ltm, IPE_PROG_LUT2D, start);
	w->p->settings.lut2d = cpu_to_le32(1);
}

static void put_color_table_registers(struct writer *w,
				      const struct ipe170_params_color_table *lut)
{
	u32 regs[11] = {};

	ipe_set_fields(color_table_fields, ARRAY_SIZE(color_table_fields), lut, regs);
	ipe_program_registers(&w->program, 0x6268, regs, ARRAY_SIZE(regs));
}

#define CV(member, ...)	IPE_ARRAY(ipe170_params_rgb_to_yuv, member, __VA_ARGS__)

static const struct ipe_field rgb_to_yuv_fields[] = {
	CV(luma[0], 3, 0, 0, 12, 2, 16),
	CV(luma_offset, 1, 1, 16, 11, 1, 0),
	CV(chroma[0], 8, 2, 0, 12, 2, 16),
	CV(chroma_offset[0], 1, 7, 0, 11, 1, 0),
	CV(chroma_offset[1], 1, 6, 0, 11, 1, 0),
};

static int check_rgb_to_yuv(const void *block)
{
	return ipe_check_fields(rgb_to_yuv_fields, ARRAY_SIZE(rgb_to_yuv_fields),
			    block);
}

static void apply_rgb_to_yuv(struct writer *w,
			     const struct ipe170_params_rgb_to_yuv *cv)
{
	u32 regs[8] = {};

	ipe_set_fields(rgb_to_yuv_fields, ARRAY_SIZE(rgb_to_yuv_fields), cv, regs);
	/* The offsets are signed in 13 bit */
	regs[6] = sign_extend32(regs[6], 10) & GENMASK(12, 0);
	regs[7] = sign_extend32(regs[7], 10) & GENMASK(12, 0);
	ipe_program_registers(&w->program, 0x6468, regs, ARRAY_SIZE(regs));
	w->p->settings.chroma_enhancement = cpu_to_le32(1);
}

/* -----------------------------------------------------------------------------
 * Local tone mapping
 */

static int check_local_tone_mapping(const void *block)
{
	static const u8 max_mask[IPE170_LTM_MASK_COEFFS] = { 6, 5, 4, 3, 2, 1 };
	const struct ipe170_params_local_tone_mapping *ltm = block;
	int i;

	for (i = 0; i < IPE170_LTM_MASK_COEFFS; i++)
		if (ltm->mask[i] > max_mask[i])
			return -EINVAL;
	if (!ltm->mask[0] || ltm->mask_enable > 1 || ltm->local_contrast > 1 ||
	    ltm->contrast_threshold > 1023 || ltm->max_ratio > 1023 ||
	    ipe_check_max(ltm->luma, 3, 63) || ltm->luma[3] > 127 ||
	    ipe_check_max(ltm->level, IPE170_LTM_POINTS, 4095) ||
	    ipe_check_max(ltm->average, IPE170_LTM_POINTS, 4095) ||
	    ipe_check_max(ltm->average_scale, IPE170_LTM_POINTS, 4095) ||
	    ipe_check_max(ltm->inverse_gamma, IPE170_LTM_POINTS, 16383) ||
	    ipe_check_signed(ltm->contrast, IPE170_LTM_POINTS, 2048) ||
	    ipe_check_signed(ltm->contrast_scale[0], 2 * IPE170_LTM_SCALE_POINTS,
			     2048))
		return -EINVAL;
	return 0;
}

/* A value and the difference to the next one */
static void put_curve(struct writer *w, unsigned int select, const void *values,
		      unsigned int count, unsigned int bits)
{
	__le32 *table = ipe_program_table(&w->program, 0x5c08, select, count);
	const u16 *v = values;
	u32 mask = GENMASK(bits - 1, 0);
	unsigned int i;

	for (i = 0; i < count; i++)
		table[i] = cpu_to_le32((v[i] & mask) |
				       ((v[i + 1] - v[i]) & mask) << bits);
}

static void apply_local_tone_mapping(struct writer *w,
		const struct ipe170_params_local_tone_mapping *ltm)
{
	/* Number of pixels of the filter with the same weight */
	static const u8 pixels[IPE170_LTM_MASK_COEFFS] = { 1, 4, 4, 4, 8, 4 };
	struct ipe_fw_ltm *s = &w->p->settings.ltm;
	unsigned int start = w->program.num_commands;
	unsigned int sum = 0, shift = 16;
	__le32 *table;
	int i;

	table = ipe_program_table(&w->program, 0x5c08, 1, IPE170_LTM_WEIGHTS);
	for (i = 0; i < IPE170_LTM_WEIGHTS; i++)
		table[i] = cpu_to_le32(ltm->weight[i][0] | ltm->weight[i][1] << 8);
	put_curve(w, 2, ltm->level, 64, 12);
	put_curve(w, 3, ltm->level, 64, 12);
	put_curve(w, 4, ltm->average_scale, 64, 12);
	put_curve(w, 5, ltm->contrast, 64, 12);
	put_curve(w, 6, ltm->average, 64, 12);
	put_curve(w, 7, ltm->contrast_scale[0], 16, 12);
	put_curve(w, 8, ltm->contrast_scale[1], 16, 12);
	for (i = 9; i <= 13; i++)
		put_curve(w, i, ltm->inverse_gamma, 64, 14);
	end_program(w, &w->p->lists.pre_ltm, IPE_PROG_LTM, start);

	/* The scale makes up for the sum of the weights */
	for (i = 0; i < IPE170_LTM_MASK_COEFFS; i++)
		if (ltm->mask[i])
			sum += pixels[i] << (ltm->mask[i] - 1);
	while (BIT(shift) / sum >= 0xfff)
		shift--;

	s->enable = cpu_to_le32(1);
	s->inverse_gamma_enable = cpu_to_le32(1);
	s->la_enable = cpu_to_le32(ltm->local_contrast);
	s->mask_enable = cpu_to_le32(ltm->mask_enable);
	for (i = 0; i < 4; i++)
		s->rgb2y[i] = cpu_to_le32(ltm->luma[i]);
	s->lce_threshold = cpu_to_le32(ltm->contrast_threshold);
	s->y_ratio_max = cpu_to_le32(ltm->max_ratio);
	for (i = 0; i < IPE170_LTM_MASK_COEFFS; i++)
		s->mask_coeff[i] = cpu_to_le32(ltm->mask[i]);
	s->mask_shift = cpu_to_le32(shift);
	s->mask_scale = cpu_to_le32(BIT(shift) / sum);
	s->collect = cpu_to_le32(1);
	s->apply = cpu_to_le32(1);
}

/* -----------------------------------------------------------------------------
 * Sharpening
 */

/* The registers have got gaps. The indices below count without them. */
static const struct {
	u16 offset;
	u16 count;
} sharp_ranges[] = {
	{ 0x6a68, 27 }, { 0x6ad8, 4 }, { 0x6aec, 24 }, { 0x6b50, 10 },
};

#define SHARP_NUM_REGS		65

#define SHARP(member, ...) IPE_ARRAY(ipe170_params_sharpening, member, __VA_ARGS__)
#define SHARP1(member, ...) IPE_FIELD(ipe170_params_sharpening, member, __VA_ARGS__)

#define SHARP_FILTER10(filter, reg)					\
	SHARP(filter[0], 8, reg, 0, 10, 2, 16),				\
	SHARP1(filter[8], reg + 4, 0, 11),				\
	SHARP1(filter[9], reg + 4, 16, 12)
#define SHARP_FILTER6(filter, reg)					\
	SHARP(filter[0], 4, reg, 0, 8, 2, 16),				\
	SHARP1(filter[4], reg + 2, 0, 9),				\
	SHARP1(filter[5], reg + 2, 16, 10)
#define SHARP_RADIAL(radial, reg)					\
	SHARP(radial.base[0], 3, reg, 0, 11, 1, 0),			\
	SHARP(radial.slope[0], 3, reg + 3, 0, 12, 1, 0),		\
	SHARP(radial.shift[0], 3, reg + 6, 0, 5, 1, 0)

static const struct ipe_field sharp_fields[] = {
	SHARP1(layer[0].clamp_max, 0, 12, 9),
	SHARP1(layer[0].clamp_min, 0, 0, 9),
	SHARP1(layer[0].clamp_scale, 0, 23, 8),
	SHARP1(layer[1].clamp_max, 1, 12, 9),
	SHARP1(layer[1].clamp_min, 1, 0, 9),
	SHARP1(layer[1].clamp_scale, 1, 23, 8),
	SHARP1(layer[0].median, 2, 0, 1),
	SHARP1(layer[0].clamp_shift, 2, 2, 8),
	SHARP1(layer[1].median, 2, 16, 1),
	SHARP1(layer[1].clamp_shift, 2, 18, 8),
	SHARP1(total_max, 3, 0, 8),
	SHARP1(total_scale, 3, 10, 8),
	SHARP1(median_blend[1], 3, 20, 4),
	SHARP1(median_blend[0], 3, 26, 4),
	SHARP_FILTER10(high_pass1, 5),
	SHARP_FILTER10(low_pass1, 10),
	SHARP_FILTER6(activity1, 15),
	SHARP_FILTER6(high_pass2, 18),
	SHARP_FILTER6(low_pass2, 21),
	SHARP_FILTER6(activity2, 24),
	SHARP(radius[0], 3, 27, 0, 12, 1, 0),
	SHARP1(radius_shift, 30, 0, 5),
	SHARP1(radius_weight, 30, 8, 7),
	SHARP_RADIAL(radial_activity, 31),
	SHARP_RADIAL(radial_gain, 40),
	SHARP1(smooth_threshold, 49, 0, 13),
	SHARP1(smooth_shift, 49, 16, 8),
	SHARP1(corner_threshold, 50, 0, 16),
	SHARP1(smooth_strength, 50, 18, 10),
	SHARP1(skin.hue_max, 51, 0, 8),
	SHARP1(skin.hue_min, 51, 9, 10),
	SHARP1(skin.luma_min, 51, 20, 8),
	SHARP1(skin.luma_max, 52, 0, 8),
	SHARP1(skin.transition, 52, 9, 8),
	SHARP1(skin.transition_neutral, 52, 18, 8),
	SHARP1(skin.boundary, 52, 27, 4),
	SHARP1(skin.saturation_max_slope, 53, 0, 8),
	SHARP1(skin.saturation_min_slope, 53, 8, 8),
	SHARP1(skin.saturation_max, 53, 16, 8),
	SHARP1(skin.saturation_min, 53, 24, 8),
};

#define SHARP_ALL_FLAGS		GENMASK(6, 0)

static int check_sharpening(const void *block)
{
	const struct ipe170_params_sharpening *sharp = block;

	if (sharp->flags & ~SHARP_ALL_FLAGS || sharp->smooth_shift > 8 ||
	    sharp->normalization > 16)
		return -EINVAL;
	return ipe_check_fields(sharp_fields, ARRAY_SIZE(sharp_fields), sharp);
}

static void put_sharp_registers(struct writer *w,
				const struct ipe170_params_sharpening *sharp)
{
	u32 regs[SHARP_NUM_REGS] = {};
	unsigned int index = 0, i;

	/* Same weight for all directions */
	regs[4] = 0x5555;
	ipe_set_fields(sharp_fields, ARRAY_SIZE(sharp_fields), sharp, regs);
	for (i = 0; i < ARRAY_SIZE(sharp_ranges); i++) {
		ipe_program_registers(&w->program, sharp_ranges[i].offset, &regs[index],
				      sharp_ranges[i].count);
		index += sharp_ranges[i].count;
	}
}

static void put_sharp_table(struct writer *w, unsigned int select,
			    const u8 *b0, const u8 *b1, const u8 *b2,
			    const u8 *b3, unsigned int count)
{
	__le32 *table = ipe_program_table(&w->program, 0x6a08, select, count);
	unsigned int i;

	for (i = 0; i < count; i++)
		table[i] = cpu_to_le32(b0[i] | (b1 ? b1[i] << 8 : 0) |
				       (b2 ? b2[i] << 16 : 0) |
				       (b3 ? (u32)b3[i] << 24 : 0));
}

static void apply_sharpening(struct writer *w,
			     const struct ipe170_params_sharpening *sharp)
{
	struct ipe_fw_asf *s = &w->p->settings.asf;
	unsigned int start = w->program.num_commands;
	int i;

	for (i = 0; i < 2; i++) {
		const struct ipe170_sharp_layer *l = &sharp->layer[i];

		put_sharp_table(w, 3 * i + 1, l->threshold, l->gain_negative,
				l->gain_positive, l->activity, IPE170_SHARP_LUT);
		put_sharp_table(w, 3 * i + 2, l->gain_weight, NULL, NULL, NULL,
				IPE170_SHARP_LUT);
		put_sharp_table(w, 3 * i + 3, l->weight, NULL, NULL, NULL,
				IPE170_SHARP_LUT);
	}
	put_sharp_table(w, 7, sharp->chroma_negative, sharp->chroma_positive,
			NULL, NULL, IPE170_SHARP_LUT);
	put_sharp_table(w, 8, sharp->contrast_negative, sharp->contrast_positive,
			NULL, NULL, IPE170_SHARP_LUT);
	put_sharp_table(w, 9, sharp->skin_gain, sharp->skin_activity, NULL, NULL,
			IPE170_SHARP_SKIN);
	end_program(w, &w->p->lists.post_ltm, IPE_PROG_ASF, start);

	s->enable = cpu_to_le32(1);
	s->layer1 = cpu_to_le32(!!(sharp->flags & IPE170_SHARP_LAYER1));
	s->layer2 = cpu_to_le32(!!(sharp->flags & IPE170_SHARP_LAYER2));
	s->contrast = cpu_to_le32(!!(sharp->flags & IPE170_SHARP_CONTRAST));
	s->chroma_gradient = cpu_to_le32(!!(sharp->flags & IPE170_SHARP_CHROMA));
	s->edge_align = cpu_to_le32(!!(sharp->flags & IPE170_SHARP_ALIGN));
	s->skin = cpu_to_le32(!!(sharp->flags & IPE170_SHARP_SKIN_TONES));
	s->radial = cpu_to_le32(!!(sharp->flags & IPE170_SHARP_RADIAL));
	s->sp = cpu_to_le32(sharp->normalization);
}

/* -----------------------------------------------------------------------------
 * Temporal filter
 */

#define TF_REGISTERS		0x2e68
#define TF_NUM_REGS		94

/* First register */
#define TF_NO_REFERENCE		BIT(0)
#define TF_NO_INDICATIONS_OUT	BIT(1)
#define TF_INDICATIONS_IN	BIT(2)
#define TF_NO_GHOST_LUMA	BIT(3)
#define TF_NO_GHOST_CHROMA	BIT(4)
#define TF_SMEAR		BIT(5)
#define TF_DECIDE_LUMA		BIT(6)
#define TF_DECIDE_CHROMA	BIT(7)
#define TF_RADIAL		BIT(8)
#define TF_NOISE_BY_LUMA	BIT(9)
#define TF_NOISE_BY_CHROMA	BIT(10)
#define TF_REFLECT		BIT(11)
#define TF_LUMA_COMPARE		GENMASK(13, 12)
#define TF_COMPARE_CHROMA	BIT(14)
#define TF_RADIAL_SHIFT_LUMA	BIT(15)
#define TF_RADIAL_SHIFT_CHROMA	BIT(16)
#define TF_EDGE			BIT(17)
#define TF_INDICATIONS_FIRST	BIT(18)
#define TF_RANK			BIT(19)
#define TF_LOWPASS		BIT(20)
/* Pixels outside of the reference take the confidence from the register */
#define TF_FIXED_CONFIDENCE	BIT(21)
#define TF_SAME_WEIGHTS		BIT(22)
#define TF_SHIFT_LUMA		GENMASK(24, 23)
#define TF_SHIFT_CHROMA		GENMASK(26, 25)
#define TF_CONFIDENCE		GENMASK(30, 27)

/* Second register */
#define TF_CONFIDENCE_LOSS	GENMASK(6, 2)
#define TF_KEEP_CONFIDENCE	16
#define TF_INVERT		BIT(7)
#define TF_BLEND_MODE		GENMASK(10, 8)
#define TF_DITHER_LUMA		BIT(11)
#define TF_DITHER_CB		BIT(12)
#define TF_DITHER_CR		BIT(13)
#define TF_GHOST_MODE		GENMASK(15, 14)
#define TF_INPUT_REDUCED	BIT(16)
#define TF_REFERENCE_IS_INPUT	BIT(17)

/* Registers of the erosion and of the dilation */
#define TF_MASK_ENABLE		BIT(0)
#define TF_MASK_SIZE		GENMASK(2, 1)

#define TF_SEED			GENMASK(29, 0)

/* Expected noise: 17 levels, slopes, upper and lower limit */
#define TF_NOISE_VALUE		19
#define TF_NOISE_SLOPE		36
#define TF_NOISE_CHROMA		48
#define TF_NOISE_MAX		49
#define TF_NOISE_MIN		50

#define TF_BLOCKS_ENABLE	BIT(0)
#define TF_BLOCKS_THRESHOLD	GENMASK(7, 2)
#define TF_BLOCKS_DEAD_ZONE	GENMASK(12, 11)
#define TF_BLOCKS_X		GENMASK(9, 0)
/* The number of blocks in the stripe, set by the firmware */
#define TF_BLOCKS_NUM_X		GENMASK(12, 10)
#define TF_BLOCKS_WIDTH		GENMASK(22, 13)
#define TF_BLOCKS_Y		GENMASK(13, 0)
#define TF_BLOCKS_NUM_Y		GENMASK(18, 14)
#define TF_BLOCKS_HEIGHT	GENMASK(27, 19)

#define TF(member, ...)	IPE_ARRAY(ipe170_params_temporal_filter, member, __VA_ARGS__)
#define TF1(member, ...) IPE_FIELD(ipe170_params_temporal_filter, member, __VA_ARGS__)

#define TF_SIMILARITY(member, reg, outside)				\
	TF(member.low_offset[0], 9, reg, 0, 5, 1, 0),			\
	TF(member.low_scale[0], 9, reg, 5, 10, 1, 0),			\
	TF(member.high_offset[0], 9, reg, 15, 6, 1, 0),			\
	TF(member.high_scale[0], 9, reg, 21, 11, 1, 0),			\
	TF1(member.low_offset[9], outside, 0, 5),			\
	TF1(member.low_scale[9], outside, 5, 10),			\
	TF1(member.high_offset[9], outside, 15, 6),			\
	TF1(member.high_scale[9], outside, 21, 11)

static const struct ipe_field tf_fields[] = {
	TF(radial.x_step, 1, 16, 0, 16, 1, 0),
	TF(radial.y_step, 1, 16, 16, 16, 1, 0),
	TF(noise.value[0][0], 17, 19, 0, 12, 1, 0),
	TF(noise.value[1][0], 17, 19, 12, 10, 1, 0),
	TF(noise.value[2][0], 17, 19, 22, 10, 1, 0),
	TF(noise.slope[0][0], 24, 36, 0, 11, 2, 11),
	TF(noise.chroma[0], 3, 48, 0, 9, 3, 9),
	TF1(noise.max[0], 49, 0, 12),
	TF1(noise.max[1], 49, 12, 10),
	TF1(noise.max[2], 49, 22, 10),
	TF1(noise.min[0], 50, 0, 12),
	TF1(noise.min[1], 50, 12, 10),
	TF1(noise.min[2], 50, 22, 10),
	TF(radial.luma[0], 16, 51, 0, 8, 4, 8),
	TF(radial.chroma[0], 16, 55, 0, 8, 4, 8),
	TF_SIMILARITY(luma, 59, 68),
	TF_SIMILARITY(chroma, 69, 78),
	TF(edge.low_scale[0], 2, 79, 0, 5, 2, 5),
	TF(edge.high_scale[0], 2, 79, 10, 6, 2, 6),
	TF(edge.low_offset[0], 2, 80, 0, 10, 2, 10),
	TF(edge.high_offset[0], 2, 81, 0, 12, 2, 12),
	TF1(luma_weights.reduced_slope, 83, 0, 8),
	TF1(chroma_weights.reduced_slope, 83, 8, 8),
	TF(luma_weights.similarity[0], 9, 84, 0, 8, 1, 0),
	TF(chroma_weights.similarity[0], 9, 84, 8, 8, 1, 0),
	TF(luma_weights.similarity2[0], 9, 84, 16, 8, 1, 0),
	TF(chroma_weights.similarity2[0], 9, 84, 24, 8, 1, 0),
	TF1(luma_weights.constant, 93, 0, 8),
	TF1(chroma_weights.constant, 93, 8, 8),
};

/* Values that share a register with others */
static const struct ipe_field tf_checks[] = {
	TF1(radial.x_start, 0, 0, 21),
	TF1(radial.y_start, 0, 0, 21),
	TF1(radial.luma_shift, 0, 0, 1),
	TF1(radial.chroma_shift, 0, 0, 1),
	TF1(luma.shift, 0, 0, 2),
	TF1(chroma.shift, 0, 0, 2),
	TF1(blocks.threshold, 0, 0, 6),
	TF1(blocks.dead_zone, 0, 0, 2),
	TF1(blend_mode, 0, 0, 3),
	TF1(luma_compare, 0, 0, 2),
	TF1(confidence, 0, 0, 4),
};

#define TF_ALL_FLAGS		GENMASK(22, 0)

/* Bits of the first and the second register */
static const struct {
	u32 flag;
	u8 reg;
	u32 on;
	u32 off;
} tf_switches[] = {
	{ IPE170_TF_INDICATIONS, 0, TF_INDICATIONS_IN, 0 },
	{ IPE170_TF_INDICATIONS_FIRST, 0, TF_INDICATIONS_FIRST, 0 },
	{ IPE170_TF_GHOST_LUMA, 0, 0, TF_NO_GHOST_LUMA },
	{ IPE170_TF_GHOST_CHROMA, 0, 0, TF_NO_GHOST_CHROMA },
	{ IPE170_TF_SMEAR, 0, TF_SMEAR, 0 },
	{ IPE170_TF_DECIDE_LUMA, 0, TF_DECIDE_LUMA, 0 },
	{ IPE170_TF_DECIDE_CHROMA, 0, TF_DECIDE_CHROMA, 0 },
	{ IPE170_TF_RADIAL, 0, TF_RADIAL, 0 },
	{ IPE170_TF_NOISE_BY_LUMA, 0, TF_NOISE_BY_LUMA, 0 },
	{ IPE170_TF_NOISE_BY_CHROMA, 0, TF_NOISE_BY_CHROMA, 0 },
	{ IPE170_TF_REFLECT, 0, TF_REFLECT, 0 },
	{ IPE170_TF_COMPARE_CHROMA, 0, TF_COMPARE_CHROMA, 0 },
	{ IPE170_TF_RANK, 0, TF_RANK, 0 },
	{ IPE170_TF_LOWPASS, 0, TF_LOWPASS, 0 },
	{ IPE170_TF_EDGE, 0, TF_EDGE, 0 },
	{ IPE170_TF_NO_REFERENCE, 0, TF_FIXED_CONFIDENCE, 0 },
	{ IPE170_TF_SAME_WEIGHTS, 0, TF_SAME_WEIGHTS, 0 },
	{ IPE170_TF_INVERT, 1, TF_INVERT, 0 },
	{ IPE170_TF_DITHER_LUMA, 1, TF_DITHER_LUMA, 0 },
	{ IPE170_TF_DITHER_CB, 1, TF_DITHER_CB, 0 },
	{ IPE170_TF_DITHER_CR, 1, TF_DITHER_CR, 0 },
	{ IPE170_TF_INPUT_REDUCED, 1, TF_INPUT_REDUCED, 0 },
	{ IPE170_TF_NO_REFERENCE, 1, TF_REFERENCE_IS_INPUT, 0 },
};

static int check_temporal_filter(const void *block)
{
	const struct ipe170_params_temporal_filter *tf = block;

	if (tf->flags & ~TF_ALL_FLAGS ||
	    tf->confidence_loss > TF_KEEP_CONFIDENCE ||
	    tf->erode > IPE170_TF_MASK_LARGE ||
	    tf->dilate > IPE170_TF_MASK_LARGE || tf->start_weight > 100)
		return -EINVAL;
	if (tf->blocks.num_x && (tf->blocks.num_x > 10 ||
				 !tf->blocks.num_y || tf->blocks.num_y > 8))
		return -EINVAL;
	return ipe_check_fields(tf_checks, ARRAY_SIZE(tf_checks), tf) ?:
	       ipe_check_fields(tf_fields, ARRAY_SIZE(tf_fields), tf);
}

static u32 tf_mask(u8 size)
{
	return size == IPE170_TF_MASK_OFF ? 0 :
		TF_MASK_ENABLE | FIELD_PREP(TF_MASK_SIZE, size);
}

/*
 * The lowest and the highest weight of the image behind the noise reduction.
 * They are the same in the first frame of several ones.
 */
static u32 tf_reduced(const struct ipe170_params_temporal_filter *tf,
		     const struct ipe170_tf_weights *weights, bool starting)
{
	int min = weights->reduced_min, max = weights->reduced_max;

	if (starting)
		min = max = min + (max - min) * tf->start_weight / 100;
	return min | max << 8;
}

static void set_refinement(struct writer *w,
			   const struct ipe170_params_temporal_filter *tf,
			   const struct ipe_fw_config_io *io,
			   enum ipe_stage stage, bool reference, u32 *regs)
{
	static const u8 max_blocks[IPE_NUM_STAGES][2] = {
		[IPE_STAGE_DS4] = { 10, 8 },
		[IPE_STAGE_DS16] = { 4, 4 },
		[IPE_STAGE_DS64] = { 4, 4 },
	};
	const struct ipe170_tf_blocks *blocks = &tf->blocks;
	struct ipe_fw_refinement *s;
	struct ipe_blocks b;

	regs[10] = FIELD_PREP(TF_BLOCKS_THRESHOLD, blocks->threshold);
	if (!max_blocks[stage][0] || !reference || !blocks->num_x ||
	    tf->flags & IPE170_TF_NO_REFERENCE ||
	    !ipe_stripe_blocks(io, stage,
			       min(blocks->num_x, max_blocks[stage][0]),
			       min(blocks->num_y, max_blocks[stage][1]), &b))
		return;

	regs[10] |= TF_BLOCKS_ENABLE |
		    FIELD_PREP(TF_BLOCKS_DEAD_ZONE, blocks->dead_zone);
	regs[12] = FIELD_PREP(TF_BLOCKS_X, b.x) |
		   (b.num_x << 10 & TF_BLOCKS_NUM_X) |
		   FIELD_PREP(TF_BLOCKS_WIDTH, b.width);
	regs[18] = FIELD_PREP(TF_BLOCKS_Y, b.y) |
		   FIELD_PREP(TF_BLOCKS_NUM_Y, b.num_y) |
		   FIELD_PREP(TF_BLOCKS_HEIGHT, b.height);

	s = &w->p->settings.refinement[stage - 1];
	s->enable = cpu_to_le32(1);
	s->threshold = cpu_to_le32(blocks->threshold);
	s->dead_zone = cpu_to_le32(blocks->dead_zone);
	s->x = cpu_to_le32(b.x);
	s->num_x = cpu_to_le32(b.num_x);
	s->size_x = cpu_to_le32(b.width);
	s->y = cpu_to_le32(b.y);
	s->num_y = cpu_to_le32(b.num_y);
	s->size_y = cpu_to_le32(b.height);
}

/*
 * Without any search for motion the image comes out four pixels too far to the
 * right in all stripes but the first one, again with each frame. Leave the
 * search on in that case, but expect so much noise that it never finds any.
 * Nothing else uses the noise.
 */
static void disable_ghosts(u32 *regs)
{
	unsigned int i;

	regs[0] &= ~(TF_NO_GHOST_LUMA | TF_NO_GHOST_CHROMA);
	for (i = TF_NOISE_VALUE; i < TF_NOISE_SLOPE; i++)
		regs[i] = GENMASK(31, 0);
	for (i = TF_NOISE_SLOPE; i < TF_NOISE_CHROMA; i++)
		regs[i] = 0;
	regs[TF_NOISE_MAX] = GENMASK(31, 0);
	regs[TF_NOISE_MIN] = GENMASK(31, 0);
}

/* The firmware wants to know most of the registers, too */
static void set_tf_settings(struct ipe_fw_tf *s, const u32 *regs,
			    const struct ipe170_params_temporal_filter *tf)
{
	const struct ipe170_tf_weights *luma = &tf->luma_weights;
	const struct ipe170_tf_weights *chroma = &tf->chroma_weights;
	unsigned int i;

#define BITS(member, reg, mask) \
	s->member = cpu_to_le32(FIELD_GET(mask, regs[reg]))
	BITS(invalid_ref, 0, TF_NO_REFERENCE);
	BITS(disable_ind_out, 0, TF_NO_INDICATIONS_OUT);
	s->disable_ind_use = cpu_to_le32(!(regs[0] & TF_INDICATIONS_IN));
	BITS(disable_luma_ghost, 0, TF_NO_GHOST_LUMA);
	BITS(disable_chroma_ghost, 0, TF_NO_GHOST_CHROMA);
	BITS(smear, 0, TF_SMEAR);
	BITS(anr_decision_y, 0, TF_DECIDE_LUMA);
	BITS(anr_decision_c, 0, TF_DECIDE_CHROMA);
	BITS(lnr_enable, 0, TF_RADIAL);
	BITS(noise_by_luma, 0, TF_NOISE_BY_LUMA);
	BITS(noise_by_chroma, 0, TF_NOISE_BY_CHROMA);
	BITS(pad_reflect, 0, TF_REFLECT);
	BITS(sad_y_mode, 0, TF_LUMA_COMPARE);
	BITS(sad_c_5x3, 0, TF_COMPARE_CHROMA);
	BITS(lnr_shift_y, 0, TF_RADIAL_SHIFT_LUMA);
	BITS(lnr_shift_c, 0, TF_RADIAL_SHIFT_CHROMA);
	BITS(is_dci, 0, TF_EDGE);
	BITS(ind_dominate, 0, TF_INDICATIONS_FIRST);
	BITS(fs_rank_filter, 0, TF_RANK);
	BITS(fs_lpf, 0, TF_LOWPASS);
	BITS(oof_ind_from, 0, TF_FIXED_CONFIDENCE);
	BITS(same_blend, 0, TF_SAME_WEIGHTS);
	BITS(fs_free_shift_y, 0, TF_SHIFT_LUMA);
	BITS(fs_free_shift_c, 0, TF_SHIFT_CHROMA);
	BITS(oof_confidence, 0, TF_CONFIDENCE);
	BITS(blend_mode, 1, TF_BLEND_MODE);
	BITS(ind_decrease, 1, TF_CONFIDENCE_LOSS);
	s->ind_decrease_enable =
		cpu_to_le32(tf->confidence_loss != TF_KEEP_CONFIDENCE);
	BITS(invert_weights, 1, TF_INVERT);
	BITS(dither_y, 1, TF_DITHER_LUMA);
	BITS(dither_cb, 1, TF_DITHER_CB);
	BITS(dither_cr, 1, TF_DITHER_CR);
	BITS(anr_as_input, 1, TF_INPUT_REDUCED);
	BITS(input_as_ref, 1, TF_REFERENCE_IS_INPUT);
	BITS(erode, 2, TF_MASK_SIZE);
	BITS(dilate, 3, TF_MASK_SIZE);
	BITS(a2_min_y, 82, GENMASK(7, 0));
	BITS(a2_max_y, 82, GENMASK(15, 8));
	BITS(a2_min_c, 82, GENMASK(23, 16));
	BITS(a2_max_c, 82, GENMASK(31, 24));
#undef BITS
	s->enable = cpu_to_le32(1);
	if (tf->flags & IPE170_TF_RADIAL) {
		s->lnr_start_h = cpu_to_le32(tf->radial.x_start);
		s->lnr_start_v = cpu_to_le32(tf->radial.y_start);
		s->lnr_scale_h = cpu_to_le32(tf->radial.x_step);
		s->lnr_scale_v = cpu_to_le32(tf->radial.y_step);
	}
	for (i = 0; i < IPE_TF_CURVE; i++) {
		s->a1_y[i] = cpu_to_le32(luma->similarity[i]);
		s->a1_c[i] = cpu_to_le32(chroma->similarity[i]);
		s->a4_y[i] = cpu_to_le32(luma->similarity2[i]);
		s->a4_c[i] = cpu_to_le32(chroma->similarity2[i]);
	}
	s->a2_slope_y = cpu_to_le32(luma->reduced_slope);
	s->a2_slope_c = cpu_to_le32(chroma->reduced_slope);
}

static void finish_temporal_filter(struct writer *w,
		const struct ipe170_params_temporal_filter *tf,
		enum ipe_stage stage, u32 request, u32 *regs)
{
	unsigned int start = w->program.num_commands;

	regs[9] = (request * 2 + 1) & TF_SEED;
	ipe_program_registers(&w->program, TF_REGISTERS, regs, TF_NUM_REGS);
	end_program(w, &w->p->lists.tf[stage], IPE_PROG_TF, start);
	set_tf_settings(&w->p->settings.tf[stage], regs, tf);
}

/* All weights are 0 */
static void apply_temporal_copy(struct writer *w, enum ipe_stage stage,
				const struct ipe_params_frame *frame)
{
	static const struct ipe170_params_temporal_filter none = {};
	u32 regs[TF_NUM_REGS] = {
		TF_NO_INDICATIONS_OUT | TF_SAME_WEIGHTS |
			(frame->reference ? 0 : TF_NO_REFERENCE) |
			(frame->reference && !frame->blend ? 0 :
			 TF_FIXED_CONFIDENCE),
		FIELD_PREP_CONST(TF_GHOST_MODE, 2),
	};

	finish_temporal_filter(w, &none, stage, frame->request, regs);
}

static void apply_temporal_filter(struct writer *w,
		const struct ipe170_params_temporal_filter *tf,
		const struct ipe_fw_config_io *io, enum ipe_stage stage,
		bool last, const struct ipe_params_frame *frame, bool single)
{
	bool reference = frame->reference && !single;
	bool starting = !reference && !single;
	u32 regs[TF_NUM_REGS] = {};
	u32 flags = tf->flags;
	unsigned int i;

	if (flags & IPE170_TF_COPY) {
		apply_temporal_copy(w, stage, frame);
		return;
	}

	if (!(flags & IPE170_TF_NO_REFERENCE) && !reference) {
		regs[0] = TF_NO_REFERENCE | TF_FIXED_CONFIDENCE;
		flags &= ~IPE170_TF_INDICATIONS;
	}
	if (frame->blend)
		regs[0] |= TF_FIXED_CONFIDENCE;
	if (last)
		flags &= ~IPE170_TF_INDICATIONS;
	if (!(flags & IPE170_TF_INDICATIONS))
		flags &= ~IPE170_TF_INDICATIONS_FIRST;
	if (!(flags & IPE170_TF_GHOST_LUMA))
		flags &= ~IPE170_TF_NOISE_BY_LUMA;
	if (!(flags & IPE170_TF_GHOST_CHROMA))
		flags &= ~IPE170_TF_NOISE_BY_CHROMA;
	if (!tf->blend_mode)
		flags &= ~IPE170_TF_SMEAR;

	for (i = 0; i < ARRAY_SIZE(tf_switches); i++)
		regs[tf_switches[i].reg] |= flags & tf_switches[i].flag ?
			tf_switches[i].on : tf_switches[i].off;
	if (stage == IPE_STAGE_FULL)
		regs[0] |= TF_NO_INDICATIONS_OUT;
	regs[0] |= FIELD_PREP(TF_LUMA_COMPARE, tf->luma_compare) |
		   FIELD_PREP(TF_RADIAL_SHIFT_LUMA, tf->radial.luma_shift) |
		   FIELD_PREP(TF_RADIAL_SHIFT_CHROMA, tf->radial.chroma_shift) |
		   FIELD_PREP(TF_SHIFT_LUMA, tf->luma.shift) |
		   FIELD_PREP(TF_SHIFT_CHROMA, tf->chroma.shift) |
		   FIELD_PREP(TF_CONFIDENCE, tf->confidence);
	regs[1] |= FIELD_PREP(TF_CONFIDENCE_LOSS, tf->confidence_loss) |
		   FIELD_PREP(TF_BLEND_MODE, tf->blend_mode) |
		   FIELD_PREP_CONST(TF_GHOST_MODE, 2);
	regs[2] = tf_mask(tf->erode);
	regs[3] = tf_mask(tf->dilate);
	regs[6] = tf->radial.x_start & GENMASK(20, 0);
	set_refinement(w, tf, io, stage, reference, regs);
	regs[15] = tf->radial.y_start & GENMASK(20, 0);
	regs[82] = tf_reduced(tf, &tf->luma_weights, starting) |
		   tf_reduced(tf, &tf->chroma_weights, starting) << 16;
	ipe_set_fields(tf_fields, ARRAY_SIZE(tf_fields), tf, regs);
	if (!(flags & (IPE170_TF_GHOST_LUMA | IPE170_TF_GHOST_CHROMA)))
		disable_ghosts(regs);
	finish_temporal_filter(w, tf, stage, frame->request, regs);
}

/* -----------------------------------------------------------------------------
 * Several frames
 */

#define WARP_MATRIX_SELECT	1
/* The table has got room for a grid of 3x3 matrices */
#define WARP_MATRIX_WORDS	(9 * IPE170_MOTION_COEFFS)
#define WARP_MANTISSA		GENMASK(15, 0)
#define WARP_EXPONENT		GENMASK(21, 16)

static int check_motion(const void *block)
{
	const struct ipe170_params_motion *motion = block;
	int i;

	for (i = 0; i < IPE170_MOTION_COEFFS; i++)
		if (motion->exponent[i] < -32 || motion->exponent[i] > 31)
			return -EINVAL;
	return motion->confidence > IPE170_MOTION_CONFIDENCE ? -EINVAL : 0;
}

/* The first unit warps the input image, the second one the reference */
static void apply_motion(struct writer *w,
			 const struct ipe170_params_motion *motion, bool blend)
{
	unsigned int unit = blend ? 0 : 1, start = w->program.num_commands, i;
	struct ipe_fw_settings *s = &w->p->settings;
	__le32 *table;

	table = ipe_program_table(&w->program, unit ? 0x1608 : 0x1208,
				  WARP_MATRIX_SELECT, WARP_MATRIX_WORDS);
	for (i = 0; i < IPE170_MOTION_COEFFS; i++)
		table[i] = cpu_to_le32(FIELD_PREP(WARP_MANTISSA,
						  (u16)motion->mantissa[i]) |
				       FIELD_PREP(WARP_EXPONENT,
						  motion->exponent[i] & 0x3f));
	end_program(w, &w->p->lists.warp[unit], IPE_PROG_WARP1 + unit, start);
	s->warp[unit].perspective_enable = cpu_to_le32(1);
	s->warp[unit].perspective_m = cpu_to_le32(1);
	s->warp[unit].perspective_n = cpu_to_le32(1);

	/* The firmware lowers the weights of the reference by this share */
	for (i = 0; i < IPE_NUM_STAGES; i++) {
		s->tf[i].confidence_enable =
			cpu_to_le32(motion->confidence < IPE170_MOTION_CONFIDENCE);
		s->tf[i].confidence = cpu_to_le32(motion->confidence);
	}
}

static int check_sequence(const void *block)
{
	const struct ipe170_params_sequence *sequence = block;

	return sequence->position > IPE170_SEQUENCE_LAST ? -EINVAL : 0;
}

/* -----------------------------------------------------------------------------
 * All blocks
 */

#define BLOCK(_type, _member, _check)					\
	[IPE170_PARAMS_##_type] = {					\
		.offset = offsetof(struct ipe_params, _member),		\
		.size = sizeof(((struct ipe_params *)NULL)->_member),	\
		.check = check_##_check,				\
	}

static const struct {
	size_t offset;
	size_t size;
	int (*check)(const void *block);
} blocks[IPE_NUM_BLOCKS] = {
	BLOCK(NOISE_REDUCTION, noise_reduction[0], noise_reduction),
	BLOCK(NOISE_REDUCTION_DS4, noise_reduction[1], noise_reduction),
	BLOCK(NOISE_REDUCTION_DS16, noise_reduction[2], noise_reduction),
	BLOCK(NOISE_REDUCTION_DS64, noise_reduction[3], noise_reduction),
	BLOCK(CHROMATIC_ABERRATION, chromatic_aberration, chromatic_aberration),
	BLOCK(YUV_TO_RGB, yuv_to_rgb, yuv_to_rgb),
	BLOCK(LOCAL_TONE_MAPPING, local_tone_mapping, local_tone_mapping),
	BLOCK(COLOR_CORRECTION, color_correction, color_correction),
	BLOCK(GAMMA, gamma, gamma),
	BLOCK(COLOR_TABLE, color_table, color_table),
	BLOCK(RGB_TO_YUV, rgb_to_yuv, rgb_to_yuv),
	BLOCK(SHARPENING, sharpening, sharpening),
	BLOCK(TEMPORAL_FILTER, temporal_filter[0], temporal_filter),
	BLOCK(TEMPORAL_FILTER_DS4, temporal_filter[1], temporal_filter),
	BLOCK(TEMPORAL_FILTER_DS16, temporal_filter[2], temporal_filter),
	BLOCK(TEMPORAL_FILTER_DS64, temporal_filter[3], temporal_filter),
	BLOCK(MOTION, motion, motion),
	BLOCK(SEQUENCE, sequence, sequence),
};

size_t ipe_params_block_size(unsigned int type)
{
	return blocks[type].size;
}

/* Returns an error if a value does not fit into its register */
int ipe_params_check(unsigned int type, const void *block)
{
	return blocks[type].check(block);
}

/* Use a block from now on, NULL switches it off */
void ipe_params_store(struct ipe_params *params, unsigned int type,
		      const void *block)
{
	__assign_bit(type, &params->enabled, block);
	if (block)
		memcpy((void *)params + blocks[type].offset, block,
		       blocks[type].size);
}

/* Forget what only applies to one frame */
void ipe_params_new_frame(struct ipe_params *params)
{
	__clear_bit(IPE170_PARAMS_MOTION, &params->enabled);
	__clear_bit(IPE170_PARAMS_SEQUENCE, &params->enabled);
}

/* A stage of the noise reduction needs the ones above it */
static unsigned int noise_reduction_stages(const struct ipe_params *params,
					   unsigned int num_images)
{
	unsigned int stages = 0;

	while (stages < min_t(unsigned int, num_images, IPE_NUM_STAGES) &&
	       test_bit(IPE170_PARAMS_NOISE_REDUCTION + stages,
			&params->enabled))
		stages++;
	return stages;
}

/**
 * ipe_params_temporal_stages() - Number of stages with a temporal filter
 * @params: Parameters
 * @num_images: Number of sizes of the input image
 *
 * Return: Number of stages that need an image of the frame before and one for
 * the next frame, 0 if the filter is off
 */
unsigned int ipe_params_temporal_stages(const struct ipe_params *params,
					unsigned int num_images)
{
	unsigned int stages = noise_reduction_stages(params, num_images), i;

	for (i = 0; i < stages; i++)
		if (!test_bit(IPE170_PARAMS_TEMPORAL_FILTER + i,
			      &params->enabled))
			return 0;
	return stages;
}

/* Only the full size is on: nothing to compare with the frame before */
static bool is_single_frame_filter(const struct ipe_params *params)
{
	return (params->enabled >> IPE170_PARAMS_TEMPORAL_FILTER &
		GENMASK(IPE_NUM_STAGES - 1, 0)) == 1;
}

/**
 * ipe_params_apply() - Add the programs and settings of all blocks to a packet
 * @params: Parameters
 * @p: Packet that has been initialized
 * @packet: Address of the packet for the hardware
 * @io: Images of the frame
 * @frame: What the blocks have to know about the frame
 *
 * Blocks that need another one or an image that is missing are left out.
 */
void ipe_params_apply(const struct ipe_params *params, struct ipe_packet *p,
		      u32 packet, const struct ipe_fw_config_io *io,
		      const struct ipe_params_frame *frame)
{
	struct writer w = {
		.p = p,
		.program = {
			.commands = p->commands,
			.commands_addr = packet + offsetof(struct ipe_packet, commands),
			.max_commands = ARRAY_SIZE(p->commands),
			.tables = p->tables,
			.tables_addr = packet + offsetof(struct ipe_packet, tables),
			.max_tables = ARRAY_SIZE(p->tables),
		},
	};
	unsigned long enabled = params->enabled;
	unsigned int start, stages = 0, i;

	while (stages < IPE_NUM_STAGES &&
	       io->images[IPE_IN_FULL + stages].format)
		stages++;
	stages = noise_reduction_stages(params, stages);
	for (i = 0; i < stages; i++)
		apply_noise_reduction(&w, &params->noise_reduction[i], i,
				      i == stages - 1, frame->request);

	if (io->images[IPE_IN_REF_FULL].format) {
		stages = ipe_params_temporal_stages(params, stages);
		for (i = 0; i < stages; i++)
			apply_temporal_filter(&w, &params->temporal_filter[i],
					      io, i, i == stages - 1, frame,
					      false);
		if (stages && frame->reference &&
		    test_bit(IPE170_PARAMS_MOTION, &enabled))
			apply_motion(&w, &params->motion, frame->blend);
	} else if (stages && is_single_frame_filter(params)) {
		apply_temporal_filter(&w, &params->temporal_filter[0], io,
				      IPE_STAGE_FULL, true, frame, true);
	}
	p->settings.refined_warp = cpu_to_le32(!frame->blend);
	if (frame->blend)
		return;

	if (!test_bit(IPE170_PARAMS_YUV_TO_RGB, &enabled) ||
	    !test_bit(IPE170_PARAMS_RGB_TO_YUV, &enabled))
		enabled &= ~(BIT(IPE170_PARAMS_YUV_TO_RGB) |
			     BIT(IPE170_PARAMS_LOCAL_TONE_MAPPING) |
			     BIT(IPE170_PARAMS_COLOR_CORRECTION) |
			     BIT(IPE170_PARAMS_GAMMA) |
			     BIT(IPE170_PARAMS_COLOR_TABLE) |
			     BIT(IPE170_PARAMS_RGB_TO_YUV));
	if (stages < 2)
		__clear_bit(IPE170_PARAMS_LOCAL_TONE_MAPPING, &enabled);

	/* The registers of each list come first */
	start = w.program.num_commands;
	if (test_bit(IPE170_PARAMS_CHROMATIC_ABERRATION, &enabled))
		apply_chromatic_aberration(&w, &params->chromatic_aberration);
	if (test_bit(IPE170_PARAMS_YUV_TO_RGB, &enabled))
		apply_yuv_to_rgb(&w, &params->yuv_to_rgb);
	end_program(&w, &p->lists.pre_ltm, IPE_PROG_REGISTERS, start);
	if (test_bit(IPE170_PARAMS_LOCAL_TONE_MAPPING, &enabled))
		apply_local_tone_mapping(&w, &params->local_tone_mapping);

	start = w.program.num_commands;
	if (test_bit(IPE170_PARAMS_COLOR_CORRECTION, &enabled))
		apply_color_correction(&w, &params->color_correction);
	if (test_bit(IPE170_PARAMS_COLOR_TABLE, &enabled))
		put_color_table_registers(&w, &params->color_table);
	if (test_bit(IPE170_PARAMS_RGB_TO_YUV, &enabled))
		apply_rgb_to_yuv(&w, &params->rgb_to_yuv);
	if (test_bit(IPE170_PARAMS_SHARPENING, &enabled))
		put_sharp_registers(&w, &params->sharpening);
	end_program(&w, &p->lists.post_ltm, IPE_PROG_REGISTERS, start);
	if (test_bit(IPE170_PARAMS_GAMMA, &enabled))
		apply_gamma(&w, &params->gamma);
	if (test_bit(IPE170_PARAMS_COLOR_TABLE, &enabled))
		apply_color_table(&w, &params->color_table);
	if (test_bit(IPE170_PARAMS_SHARPENING, &enabled))
		apply_sharpening(&w, &params->sharpening);
}
