// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 BPS - division of a frame into stripes
 *
 * The line buffers of the BPS hold 448 pixels. The first pass turns the Bayer
 * image into the full YCbCr image and DS4, the second one reduces DS4 to DS16
 * and DS64. A scaler for any ratio can write one more image, that is meant for
 * the registration of several frames. Each pass works in vertical stripes from
 * right to left.
 *
 * As in ipe-stripe.c the range to fetch is first calculated backwards from the
 * wanted output, and then forwards again, to find out what each block really
 * gets. The vertical direction is a single "stripe" that covers all lines.
 *
 * This file uses no other part of the driver, so that it can be tested on its
 * own.
 */

#include <linux/align.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>

#include "bps-stripe.h"

#define FRAC_BITS	21
#define ONE		(1 << FRAC_BITS)

#define MAX_WIDTH	448
/* No limit in the vertical direction */
#define MAX_LINES	0x7fff
#define MAX_SIZE	8192
#define ALIGN_IN	4
/* Width that is fetched for the last stripe, at the left edge */
#define LAST_FETCH	200
#define MAX_TRIES	8
#define MAX_RATIO	64

/* Length of the filters. Half of it is lost at each inner edge. */
#define TAPS_DEFECTS	13
#define TAPS_GREEN	5
#define TAPS_GREEN_BOTH	9
#define TAPS_BAYER	9
#define TAPS_DEMOSAIC	9
#define TAPS_NOISE	13
#define TAPS_NOISE_FACE	21
#define TAPS_DS4	5

/* A stripe can't start closer to the next cell of the shading correction */
#define SHADING_CELL_MIN	18
#define SHADING_SUBGRID_MIN	9

struct range {
	int a;
	int e;
};

/* Scaler of the image for the registration, the same for luma and chroma */
struct ratio {
	/* Input pixels for each output pixel, with FRAC_BITS */
	u32 step;
	int interp_reso;
};

/* One direction of a pass */
struct axis {
	int max;
	int in;
	int full;
	int reduced;
	/* 0 if there is no such image */
	int reg;
	struct ratio ratio;
	const struct ipe_fw_scaler_rounding *rounding;
	int al_full;
	int al_reg;
	/* The full image is smaller than the input */
	bool reduce_full;
	bool bayer;
	bool shading;
	bool horizontal;
	int k_defects;
	int k_green;
	int k_bayer;
	int k_demosaic;
	int k_noise;
};

/* The work left to do and the limits of the next stripe */
struct cursor {
	int full;
	int reduced;
	int reg;
	int full_width;
	int reduced_width;
	int reg_width;
	/* Ends of the last stripe if it only fetches LAST_FETCH pixels */
	int last_full;
	int last_reduced;
	int last_reg;
};

struct shading_start {
	int cell;
	int subgrid;
	int offset;
};

/* A stripe, or all lines */
struct stripe {
	struct range fetch;
	bool left;
	bool right;
	struct range full;
	struct range reduced;
	struct range reg;
	/* Input and output of the scalers for luma and chroma */
	struct range reg_in[2];
	struct range reg_out[2];
	struct range crop[BPS_NUM_CROPS];
	int scaler_in;
	int green;
	int bayer;
	int noise;
	int first_rgb;
	int hdr_first;
	int width;
	struct shading_start shading;
};

static u32 val(__le32 v)
{
	return le32_to_cpu(v);
}

static int align_out(u32 format)
{
	switch (format) {
	case IPE_FMT_PD10:
		return 8;
	case IPE_FMT_TP10:
		return 6;
	default:
		return 2;
	}
}

static struct range filter_back(struct range r, int taps)
{
	r.a -= taps / 2;
	r.e += taps / 2;
	return r;
}

static struct range filter_fwd(struct range r, int taps, const struct stripe *s)
{
	if (!s->left)
		r.a += taps / 2;
	if (!s->right)
		r.e -= taps / 2;
	return r;
}

static struct range limit(struct range r, int max)
{
	if (r.e - r.a >= max)
		r.a = r.e + 1 - max;
	return r;
}

/* Align a range inwards. The end of the image needs no alignment. */
static struct range align_range(struct range r, int al, int last)
{
	r.e = min(r.e, last);
	if (r.a > last)
		return (struct range){ last + 1, last + 1 };
	if (r.e < last)
		r.e = rounddown(r.e + 1, al) - 1;
	r.a = roundup(r.a, al);
	return r;
}

/* Reductions by four work with whole groups of eight pixels */
static struct range reduce_back(struct range r)
{
	r.a = rounddown(4 * r.a, 8);
	r.e = roundup(4 * r.e + 4, 8) - 1;
	return filter_back(r, TAPS_DS4);
}

/* The crops don't contain what the filter of the reduction takes away */
static struct range reduce_fwd(struct range r, const struct stripe *s,
			       bool reduce, struct range *luma,
			       struct range *chroma)
{
	struct range in = r, crop;

	/* Whole pairs of pixels, for the chroma */
	r.a = rounddown(r.a, 2);
	r.e |= 1;
	crop = r;
	if (reduce) {
		struct range behind = filter_fwd(r, TAPS_DS4, s);

		r.a = roundup(behind.a, 8);
		r.e = rounddown(behind.e + 1, s->right ? 2 : 8) - 1;
		crop.a += r.a - behind.a;
		crop.e += r.e - behind.e;
	}
	luma->a = crop.a - in.a;
	luma->e = crop.e - in.a;
	chroma->a = crop.a / 2 - in.a / 2;
	chroma->e = crop.e / 2 - in.a / 2;
	if (reduce) {
		r.a /= 4;
		r.e = DIV_ROUND_UP(r.e + 1, 4) - 1;
		if (s->right)
			r.e |= 1;
	}
	return r;
}

static struct range half(struct range r)
{
	return (struct range){ r.a / 2, r.e / 2 };
}

/* From pixels of chroma to pixels of luma */
static struct range twice(struct range r)
{
	return (struct range){ 2 * r.a, 2 * r.e + 1 };
}

/* The scaler knows its position with a limited number of fractional bits */
static int position(const struct ratio *f, u64 pos)
{
	return pos >> (FRAC_BITS - f->interp_reso);
}

static struct range ratio_back(const struct ratio *f, struct range r)
{
	u64 a = (u64)f->step * r.a, e = (u64)f->step * (r.e + 1);
	int last = e >> FRAC_BITS;

	if (f->step == ONE)
		return r;
	if (position(f, e) == last << f->interp_reso)
		last--;
	return (struct range){ a >> FRAC_BITS, last };
}

static struct range ratio_fwd(const struct ratio *f, struct range r)
{
	int a = div_u64((u64)r.a << FRAC_BITS, f->step);
	int e = div_u64((u64)(r.e + 1) << FRAC_BITS, f->step);

	if (f->step == ONE)
		return r;
	if (position(f, (u64)f->step * (a + 1)) <= r.a << f->interp_reso)
		a++;
	if (position(f, (u64)f->step * a) != r.a << f->interp_reso)
		a++;
	if (position(f, (u64)f->step * (e + 1)) <= (r.e + 1) << f->interp_reso)
		e++;
	return (struct range){ a, e - 1 };
}

/* Luma and chroma have to end up with the same pixels */
static int reg_fwd(const struct axis *x, struct range r, int last,
		   struct stripe *s)
{
	struct range luma = ratio_fwd(&x->ratio, r);
	struct range chroma = twice(ratio_fwd(&x->ratio, half(r)));

	luma.a = roundup(max(luma.a, chroma.a), 2);
	luma.e = rounddown(min(luma.e, chroma.e) + 1, 2) - 1;
	if (luma.e < luma.a)
		return -EINVAL;

	s->reg_in[0] = ratio_back(&x->ratio, luma);
	s->reg_in[1] = ratio_back(&x->ratio, half(luma));
	s->reg_out[0] = ratio_fwd(&x->ratio, s->reg_in[0]);
	s->reg_out[1] = ratio_fwd(&x->ratio, s->reg_in[1]);
	s->reg = align_range(twice(s->reg_out[1]), x->al_reg, last);

	s->crop[BPS_CROP_PRE_REG_L].a = s->reg_in[0].a - r.a;
	s->crop[BPS_CROP_PRE_REG_L].e = s->reg_in[0].e - r.a;
	s->crop[BPS_CROP_PRE_REG_C].a = s->reg_in[1].a - r.a / 2;
	s->crop[BPS_CROP_PRE_REG_C].e = s->reg_in[1].e - r.a / 2;
	s->crop[BPS_CROP_REG_L].a = s->reg.a - s->reg_out[0].a;
	s->crop[BPS_CROP_REG_L].e = s->reg.e - s->reg_out[0].a;
	s->crop[BPS_CROP_REG_C].a = s->reg.a / 2 - s->reg_out[1].a;
	s->crop[BPS_CROP_REG_C].e = s->reg.e / 2 - s->reg_out[1].a;
	return 0;
}

static int stripe_back(const struct axis *x, const struct cursor *c,
		       struct stripe *s)
{
	struct range r, full;

	r.e = c->reduced;
	r.a = max(r.e - c->reduced_width + 1, 0);
	r = limit(reduce_back(r), x->max);

	full.e = c->full;
	full.a = max(full.e - c->full_width + 1, 0);
	r.a = min(r.a, full.a);
	r.e = max(r.e, full.e);
	r = limit(r, x->max);
	if (x->reduce_full)
		r = limit(reduce_back(r), x->max);

	if (x->reg) {
		struct range reg, luma, chroma;

		reg.e = c->reg;
		reg.a = max(reg.e - c->reg_width + 1, 0);
		luma = ratio_back(&x->ratio, reg);
		chroma = twice(ratio_back(&x->ratio, half(reg)));
		r.a = min3(r.a, luma.a, chroma.a);
		r.e = max3(r.e, luma.e, chroma.e);
		r = limit(r, x->max);
	}

	r = filter_back(r, x->k_noise);
	if (x->bayer)
		r = twice(half(r));
	r = filter_back(r, x->k_demosaic);
	r = filter_back(r, x->k_bayer);
	r = filter_back(r, x->k_green);
	r = filter_back(r, x->k_defects);
	r = limit(r, x->max);

	s->left = r.a < 1;
	s->right = r.e >= x->in - 1;
	r.a = rounddown(max(r.a, 0), ALIGN_IN);
	r.e = roundup(min(r.e, x->in - 1) + 1, ALIGN_IN) - 1;
	r = limit(r, x->max);
	r.e = min(r.e, x->in - 1);
	s->fetch = r;
	return r.a < r.e ? 0 : -EINVAL;
}

/*
 * Find a start of the stripe that is not too close to the end of a cell. The
 * grid counts pairs of pixels.
 */
static int shading_start(int a, int size, const struct bps_fw_shading *sh,
			 struct shading_start *start)
{
	int subgrid = val(sh->subgrid_width) + 1;
	int cell = val(sh->grid_width) + 1;
	int base = subgrid * val(sh->first_subgrid) + val(sh->top_left);
	int pos = a / 2, end = pos + cell;

	for (; pos < size && pos <= end; pos++) {
		int p = base + pos;

		if (cell - p % cell >= SHADING_CELL_MIN &&
		    subgrid - p % subgrid >= SHADING_SUBGRID_MIN)
			break;
	}

	base += pos;
	start->cell = base / cell;
	start->subgrid = base % cell / subgrid;
	start->offset = base % cell % subgrid;
	return 2 * pos;
}

static int stripe_fwd(const struct axis *x, const struct bps_fw_settings *iq,
		      const struct cursor *c, struct stripe *s)
{
	struct range r = s->fetch, reduced;
	struct range *crop = s->crop;
	int a0, ret;

	memset(crop, 0, sizeof(s->crop));
	r = filter_fwd(r, x->k_defects, s);
	s->hdr_first = r.a % 4 >= 2;
	s->green = r.a - x->in / 2;
	r = filter_fwd(r, x->k_green, s);
	s->bayer = r.a - x->in / 2;
	r = filter_fwd(r, x->k_bayer, s);

	if (!x->horizontal) {
		crop[BPS_CROP_SHADING] = s->fetch;
	} else if (x->shading) {
		int a = shading_start(roundup(r.a, 2), x->in, &iq->shading,
				      &s->shading);

		crop[BPS_CROP_SHADING].a = a - r.a;
		crop[BPS_CROP_SHADING].e = r.e - r.a;
		if (!s->left)
			r.a = a;
	}

	r = filter_fwd(r, x->k_demosaic, s);
	a0 = r.a;
	r.a = roundup(r.a, 2);
	r.e = rounddown(r.e + 1, 2) - 1;
	crop[BPS_CROP_RGB_L].a = r.a - a0;
	crop[BPS_CROP_RGB_L].e = r.e - a0;
	crop[BPS_CROP_RGB_C] = x->bayer ? crop[BPS_CROP_RGB_L] :
					  half(crop[BPS_CROP_RGB_L]);
	s->scaler_in = r.e - r.a + 1;

	s->first_rgb = r.a;
	s->noise = r.a + 2 - x->in / 2;
	r = filter_fwd(r, x->k_noise, s);
	s->width = r.e - r.a + 1;

	if (x->reg) {
		ret = reg_fwd(x, r, c->reg, s);
		if (ret)
			return ret;
	}

	r = reduce_fwd(r, s, x->reduce_full, &crop[BPS_CROP_PRE_FULL_L],
		       &crop[BPS_CROP_PRE_FULL_C]);
	s->full = align_range(r, x->al_full, c->full);
	crop[BPS_CROP_FULL_L].a = s->full.a - r.a;
	crop[BPS_CROP_FULL_L].e = s->full.e - r.a;

	reduced = reduce_fwd(r, s, true, &crop[BPS_CROP_PRE_REDUCED_L],
			     &crop[BPS_CROP_PRE_REDUCED_C]);
	s->reduced = align_range(reduced, align_out(IPE_FMT_PD10), c->reduced);
	crop[BPS_CROP_REDUCED_L].a = s->reduced.a - reduced.a;
	crop[BPS_CROP_REDUCED_L].e = s->reduced.e - reduced.a;

	/*
	 * The hardware takes horizontal positions of the chroma in pixels of
	 * luma, and vertical ones in lines of chroma.
	 */
	crop[BPS_CROP_FULL_C] = crop[BPS_CROP_FULL_L];
	crop[BPS_CROP_REDUCED_C] = crop[BPS_CROP_REDUCED_L];
	if (x->horizontal) {
		crop[BPS_CROP_PRE_FULL_C] = twice(crop[BPS_CROP_PRE_FULL_C]);
		crop[BPS_CROP_PRE_REDUCED_C] =
			twice(crop[BPS_CROP_PRE_REDUCED_C]);
	} else {
		crop[BPS_CROP_FULL_C] = half(crop[BPS_CROP_FULL_C]);
		crop[BPS_CROP_REDUCED_C] = half(crop[BPS_CROP_REDUCED_C]);
	}
	return 0;
}

static int init_cursor(const struct axis *x, struct cursor *c)
{
	struct stripe s = { .left = true };
	struct range r = { 0, LAST_FETCH - 1 }, unused;
	int ret;

	c->full = x->full - 1;
	c->reduced = x->reduced - 1;
	c->reg = x->reg - 1;
	c->full_width = x->max;
	c->reduced_width = x->max;
	c->reg_width = x->max;

	r = filter_fwd(r, x->k_defects, &s);
	r = filter_fwd(r, x->k_green, &s);
	r = filter_fwd(r, x->k_bayer, &s);
	r = filter_fwd(r, x->k_demosaic, &s);
	r.e = rounddown(r.e + 1, 2) - 1;
	r = filter_fwd(r, x->k_noise, &s);
	if (x->reg) {
		ret = reg_fwd(x, r, c->reg, &s);
		if (ret)
			return ret;
		c->last_reg = s.reg.e;
	}
	r = reduce_fwd(r, &s, x->reduce_full, &unused, &unused);
	c->last_full = align_range(r, x->al_full, c->full).e;
	r = reduce_fwd(r, &s, true, &unused, &unused);
	c->last_reduced = align_range(r, align_out(IPE_FMT_PD10), c->reduced).e;
	return 0;
}

static int next_stripe(const struct axis *x, const struct bps_fw_settings *iq,
		       struct cursor *c, struct stripe *s)
{
	int tries, ret;

	/* Leave enough for the last stripe, it must not become too narrow */
	for (tries = 0; tries < MAX_TRIES; tries++) {
		ret = stripe_back(x, c, s);
		if (ret)
			return ret;
		ret = stripe_fwd(x, iq, c, s);
		if (ret)
			return ret;
		if ((!s->full.a && !s->reduced.a && !s->reg.a) ||
		    s->full.a > c->last_full ||
		    s->reduced.a > c->last_reduced ||
		    (x->reg && s->reg.a > c->last_reg))
			break;
		c->full_width = clamp(c->full - c->last_full, 0, x->max);
		c->reduced_width = max(c->reduced - c->last_reduced, 0);
		c->reg_width = max(c->reg - c->last_reg, 0);
	}
	if (tries == MAX_TRIES)
		return -EINVAL;

	c->full = s->full.a - 1;
	c->reduced = s->reduced.a - 1;
	c->reg = s->reg.a - 1;
	c->full_width = x->max;
	c->reduced_width = x->max;
	c->reg_width = x->max;
	return 0;
}

/* -----------------------------------------------------------------------------
 * Output
 */

static void put_range(struct ipe_fw_range *out, int first, int last)
{
	out->first = cpu_to_le16(first);
	out->last = cpu_to_le16(last);
}

/* Options 1 and 2 round alternately, so they depend on the first pixel */
static u32 round_option(__le32 option, bool odd)
{
	u32 v = val(option);

	return odd && (v == 1 || v == 2) ? 3 - v : v;
}

static void put_ratio(struct ipe_fw_scaler *out, const struct ratio *f,
		      struct range in, struct range wanted,
		      const struct ipe_fw_scaler_rounding *rounding)
{
	bool odd = wanted.a % 2;

	out->phase_init = cpu_to_le32((f->step * wanted.a) & (ONE - 1));
	out->phase_step = cpu_to_le32(f->step);
	out->enable = cpu_to_le16(1);
	out->input = cpu_to_le16(in.e - in.a + 1);
	out->output = cpu_to_le16(wanted.e - wanted.a + 1);
	out->pixel_offset = cpu_to_le16((((u64)f->step * wanted.a) >> FRAC_BITS) -
					in.a);
	out->interp_reso = cpu_to_le16(f->interp_reso);
	if (rounding) {
		out->rounding_v = cpu_to_le16(round_option(rounding->v, odd));
		out->rounding_h = cpu_to_le16(round_option(rounding->h, odd));
	}
}

static void put_1d(struct bps_fw_1d *out, const struct axis *x,
		   const struct stripe *s, const struct bps_fw_settings *iq)
{
	struct ipe_fw_scaler *scaler = &out->scaler[2];
	int factor = x->bayer ? 2 : 1, i;

	for (i = 0; i < BPS_NUM_CROPS; i++)
		put_range(&out->crop[i], s->crop[i].a, s->crop[i].e);

	if (x->reg) {
		put_ratio(&out->scaler[0], &x->ratio, s->reg_in[0],
			  s->reg_out[0], NULL);
		put_ratio(&out->scaler[1], &x->ratio, s->reg_in[1],
			  s->reg_out[1], x->rounding);
	}

	/* Behind the demosaicing the chroma still has the size of the luma */
	if (x->bayer) {
		bool odd = s->first_rgb / 2 % 2;

		scaler->rounding_v =
			cpu_to_le16(round_option(iq->chroma_subsample.v, odd));
		scaler->rounding_h =
			cpu_to_le16(round_option(iq->chroma_subsample.h, odd));
	}
	scaler->phase_step = cpu_to_le32(factor * ONE);
	scaler->enable = cpu_to_le16(x->bayer);
	scaler->input = cpu_to_le16(s->scaler_in);
	scaler->output = cpu_to_le16(s->scaler_in / factor);
	scaler->interp_reso = cpu_to_le16(3);
}

/*
 * Squared distance from the centre, in a floating point format with 13 bits.
 * The scale maps the one of a corner to the end of the table.
 */
static void put_radius(struct bps_fw_radius *out, int x, int y,
		       const struct axis *h, const struct axis *v, int offset)
{
	int left = offset - h->in / 2, top = offset - v->in / 2;
	int half_w = h->in / 2, half_h = v->in / 2;
	u32 corner = left * left + top * top;
	int shift = max(fls(half_w * half_w + half_h * half_h) - 13, 0);

	corner >>= shift;
	out->x = cpu_to_le16(x);
	out->y = cpu_to_le16(y);
	out->square = cpu_to_le32(x * x + y * y);
	out->shift = cpu_to_le16(shift);
	out->scale = cpu_to_le16(min(0x3ffc0 / corner, 0x7f));
}

static void put_stripe(struct bps_fw_stripe *out, const struct axis *x,
		       const struct axis *y, const struct stripe *h,
		       const struct stripe *v, const struct bps_fw_settings *iq)
{
	const struct bps_fw_defects *defects = &iq->defects;
	int phase_x = 0, table_x = 0, x_end = 0, hdr_first = 0;
	int a = h->fetch.a, i;

	memset(out, 0, sizeof(*out));
	put_range(&out->range[BPS_CLIENT_FETCH], h->fetch.a, h->fetch.e);
	put_range(&out->range[BPS_CLIENT_REDUCED], h->reduced.a, h->reduced.e);
	put_range(&out->range[BPS_CLIENT_FULL], h->full.a, h->full.e);
	put_range(&out->range[BPS_CLIENT_REG], h->reg.a, h->reg.e);
	out->left_edge = h->left;
	out->right_edge = h->right;

	put_1d(&out->h, x, h, iq);
	for (i = 0; i < BPS_NUM_CROPS; i++)
		out->crop_enable[i] = 1;
	out->crop_enable[BPS_CROP_PRE_REG_L] = x->reg > 0;
	out->crop_enable[BPS_CROP_PRE_REG_C] = x->reg > 0;
	out->crop_enable[BPS_CROP_REG_L] = x->reg > 0;
	out->crop_enable[BPS_CROP_REG_C] = x->reg > 0;
	out->crop_enable[BPS_CROP_SHADING] = x->shading;

	out->shading.cell_l = cpu_to_le16(h->shading.cell);
	out->shading.subgrid_l = cpu_to_le16(h->shading.subgrid);
	out->shading.offset_l = cpu_to_le16(h->shading.offset);
	out->shading.cell_r = out->shading.cell_l;
	out->shading.subgrid_r = out->shading.subgrid_l;
	out->shading.offset_r = out->shading.offset_l;

	put_radius(&out->green, h->green, v->green, x, y, 0);
	put_radius(&out->bayer_filter, h->bayer, v->bayer, x, y, 0);
	put_radius(&out->noise, h->noise, v->noise, x, y, 2);
	out->face_x = cpu_to_le16(h->first_rgb);
	out->face_y = cpu_to_le16(v->first_rgb);

	if (x->bayer && val(defects->enable)) {
		phase_x = val(defects->phase_x);
		table_x = val(defects->phase_table_x);
		x_end = val(defects->phase_x_end);
		hdr_first = val(defects->hdr_first);
	}
	if (a >= phase_x)
		table_x = (table_x + (a - phase_x) / 2) % 32;
	out->phase.x = cpu_to_le32(max(phase_x - a, 0));
	out->phase.table_x = cpu_to_le32(table_x);
	out->phase.x_end = cpu_to_le32(max(x_end - a, 0));
	out->phase.hdr_first = cpu_to_le32(a % 4 < 2 ? hdr_first : 1 - hdr_first);
	out->hdr_first = cpu_to_le16(h->hdr_first);

	out->qos_pixels = cpu_to_le32(h->width * v->width);
}

static int init_axis(struct axis *x, const struct bps_fw_config_io *io,
		     const struct bps_fw_settings *iq, int pass, bool horizontal)
{
	const struct ipe_fw_image *in = &io->images[pass ? BPS_OUT_DS4 : BPS_IN];
	const struct ipe_fw_image *full =
		&io->images[pass ? BPS_OUT_DS16 : BPS_OUT_FULL];
	const struct ipe_fw_image *reduced =
		&io->images[pass ? BPS_OUT_DS64 : BPS_OUT_DS4];
	/* The second pass has no use for it, but the scaler stays on */
	const struct ipe_fw_image *reg =
		&io->images[pass ? BPS_OUT_DS16 : BPS_OUT_REG1];

	memset(x, 0, sizeof(*x));
	x->horizontal = horizontal;
	x->max = horizontal ? MAX_WIDTH : MAX_LINES;
	x->in = val(horizontal ? in->width : in->height);
	x->full = val(horizontal ? full->width : full->height);
	x->reduced = val(horizontal ? reduced->width : reduced->height);
	x->al_full = align_out(val(full->format));
	x->reduce_full = pass;
	x->bayer = !pass && val(in->format) == BPS_FMT_BAYER_10P;
	if (val(io->images[BPS_OUT_REG1].format) &&
	    (!pass || val(io->images[BPS_IN].format) == BPS_FMT_BAYER_10P)) {
		x->reg = val(horizontal ? reg->width : reg->height);
		x->al_reg = align_out(val(io->images[BPS_OUT_REG1].format));
		x->rounding = pass ? NULL : &iq->registration[0];
		if (x->reg < 2 || x->reg > x->in ||
		    x->in > MAX_RATIO * x->reg)
			return -EINVAL;
		x->ratio.step = div_u64((u64)x->in << FRAC_BITS, x->reg);
		if (x->ratio.step <= 16 * ONE)
			x->ratio.interp_reso = 3;
		else if (x->ratio.step <= 32 * ONE)
			x->ratio.interp_reso = 2;
		else
			x->ratio.interp_reso = 1;
	}
	/* All other blocks are only used in the first pass */
	if (pass)
		return 0;

	x->shading = val(iq->shading.enable);
	if (val(iq->defects.enable) &&
	    (val(iq->defects.phase_pixels) || val(iq->defects.correct)))
		x->k_defects = TAPS_DEFECTS;
	if (val(iq->green.enable)) {
		if (val(iq->green.noise) && val(iq->green.imbalance))
			x->k_green = TAPS_GREEN_BOTH;
		else if (val(iq->green.noise) || val(iq->green.imbalance))
			x->k_green = TAPS_GREEN;
	}
	if (val(iq->bayer_filter.enable))
		x->k_bayer = TAPS_BAYER;
	if (val(iq->demosaic.enable))
		x->k_demosaic = TAPS_DEMOSAIC;
	if (val(iq->noise.enable)) {
		x->k_noise = TAPS_NOISE;
		if (val(iq->noise.fnr))
			x->k_noise = TAPS_NOISE_FACE;
		else if (val(iq->noise.snr))
			x->k_noise += 4 * val(iq->noise.skin_strength);
	}
	return 0;
}

static int do_pass(const struct bps_fw_config_io *io,
		   const struct bps_fw_settings *iq, int pass,
		   struct bps_fw_stripes *out, unsigned int max_stripes)
{
	struct bps_fw_pass *p = &out->passes[pass];
	unsigned int first = le16_to_cpu(out->num_stripes), n = first;
	u32 pixels = val(out->pixels);
	struct stripe v = {}, h;
	struct axis x, y;
	struct cursor c;
	int ret;

	ret = init_axis(&x, io, iq, pass, true);
	if (ret)
		return ret;
	ret = init_axis(&y, io, iq, pass, false);
	if (ret)
		return ret;

	ret = init_cursor(&y, &c);
	if (ret)
		return ret;
	ret = stripe_back(&y, &c, &v);
	if (ret)
		return ret;
	ret = stripe_fwd(&y, iq, &c, &v);
	if (ret)
		return ret;
	put_range(&p->lines[BPS_CLIENT_FETCH], v.fetch.a, v.fetch.e);
	put_range(&p->lines[BPS_CLIENT_REDUCED], v.reduced.a, v.reduced.e);
	put_range(&p->lines[BPS_CLIENT_FULL], v.full.a, v.full.e);
	put_range(&p->lines[BPS_CLIENT_REG], v.reg.a, v.reg.e);
	put_1d(&p->v, &y, &v, iq);

	ret = init_cursor(&x, &c);
	if (ret)
		return ret;
	while (c.full >= 0 && c.reduced >= 0) {
		if (n == max_stripes)
			return -ENOSPC;
		memset(&h, 0, sizeof(h));
		ret = next_stripe(&x, iq, &c, &h);
		if (ret)
			return ret;
		put_stripe(&out->stripes[n++], &x, &y, &h, &v, iq);
		pixels += h.width * v.width;
	}
	/* A part of the image would be missing */
	if (c.full >= 0 || c.reduced >= 0 || c.reg >= 0)
		return -EINVAL;

	p->num_stripes = cpu_to_le16(n - first);
	p->stripes = cpu_to_le32(offsetof(struct bps_fw_stripes, stripes) +
				 first * sizeof(struct bps_fw_stripe) -
				 offsetof(struct bps_fw_stripes, passes) -
				 pass * sizeof(struct bps_fw_pass));
	out->num_stripes = cpu_to_le16(n);
	out->pixels = cpu_to_le32(pixels);
	return 0;
}

/* -----------------------------------------------------------------------------
 * Interface
 */

/* Most stripes of a pass, with all filters on */
static unsigned int pass_max(const struct bps_fw_config_io *io, int pass)
{
	const struct ipe_fw_image *full =
		&io->images[pass ? BPS_OUT_DS16 : BPS_OUT_FULL];
	const struct ipe_fw_image *reduced =
		&io->images[pass ? BPS_OUT_DS64 : BPS_OUT_DS4];
	unsigned int width = pass ? 90 : 364;
	unsigned int al = align_out(val(full->format));
	unsigned int num, reg;

	num = DIV_ROUND_UP(val(full->width), rounddown(width + 1 - al, al));
	al = align_out(val(reduced->format));
	width = rounddown((width + 3) / 4, 2);
	num = max(num, DIV_ROUND_UP(val(reduced->width),
				    rounddown(width + 1 - al, al)));
	reg = val(io->images[BPS_OUT_REG1].width);
	if (pass || !val(io->images[BPS_OUT_REG1].format))
		return num;

	width = rounddown(reg * 364 / val(io->images[BPS_IN].width) - 1, 2);
	return max(num, DIV_ROUND_UP(reg, width));
}

/* Number of stripes that the output of bps_stripe_frame() needs room for */
unsigned int bps_stripe_max(const struct bps_fw_config_io *io)
{
	return pass_max(io, 0) + pass_max(io, 1);
}

/* Room that the firmware needs for the register programs */
size_t bps_stripe_programs_size(const struct bps_fw_config_io *io)
{
	return ALIGN(bps_stripe_max(io) * 6000 + BPS_NUM_PASSES * 0x1450, 32);
}

/**
 * bps_stripe_frame() - Calculate the stripes of a frame
 * @io: Images, the input and all four outputs have to be there
 * @iq: Settings of the blocks
 * @out: Result
 * @max_stripes: Number of stripes that fit into @out
 *
 * Return: 0, or a negative error code if the hardware can't process the frame
 */
int bps_stripe_frame(const struct bps_fw_config_io *io,
		     const struct bps_fw_settings *iq,
		     struct bps_fw_stripes *out, unsigned int max_stripes)
{
	const struct ipe_fw_image *in = &io->images[BPS_IN];
	int i, ret;

	if (val(in->width) > MAX_SIZE || val(in->height) > MAX_SIZE)
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	for (i = 0; i < BPS_NUM_PASSES; i++) {
		ret = do_pass(io, iq, i, out, max_stripes);
		if (ret)
			return ret;
	}
	out->max_stripes = cpu_to_le16(max_stripes);
	out->num_passes = cpu_to_le32(BPS_NUM_PASSES);
	out->recalculate = 1;
	return 0;
}
