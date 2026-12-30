// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 IPE - division of a frame into stripes
 *
 * The line buffers of the IPE hold 336 pixels. A frame is processed in up to
 * four passes, from the smallest stage of the pyramid to the full image, and
 * each pass in vertical stripes from right to left. The number of stripes
 * follows from the pixels that the filters consume at an inner edge.
 *
 * For every stripe the ranges are first calculated backwards, from the wanted
 * output to the pixels to fetch, and then forwards again, from the fetched
 * pixels to what each block really gets. The same calculation is used for the
 * vertical direction, where a single "stripe" covers all lines.
 *
 * All numbers are integers, scale factors are Q21. This file uses no other
 * part of the driver, so that it can be tested on its own.
 */

#include <linux/align.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>

#include "ipe-stripe.h"

#define Q		21
#define ONE		(1 << Q)

#define MAX_WIDTH	336
#define MAX_HEIGHT	8192
#define MIN_FETCH	30
#define MIN_STAGE_W	30
#define MIN_STAGE_H	26
/* LTM collects its statistics in DS16 from this size on */
#define LTM_DS16_W	3840
#define LTM_DS16_H	2160
/* Limit for the search, more never fit into the buffers */
#define MAX_PER_PASS	128

/* Blocks for the refinement of the motion */
#define MAX_BLOCKS	4	/* in a stripe */
#define BLOCK_MIN_W	59
#define BLOCK_MAX_W	304
/* Larger ones don't fit to the stripes of all sizes */
#define BLOCK_MAX_W_DS4	256
#define BLOCK_MIN_H	32
#define BLOCK_MAX_H	510

/* Length of the filters. Half of it is lost at each inner edge. */
#define TAPS_ANR	5
#define TAPS_ANR_CYLPF	13
#define TAPS_ANR_F2	9
#define TAPS_TF		13
#define TAPS_MORPH	5
#define TAPS_REFINE	9
#define TAPS_DS4	5
#define TAPS_CAC	13
#define TAPS_LTM_MASK	5
#define TAPS_ASF_1	9
#define TAPS_ASF_2	13
#define TAPS_ASF_CON	15
#define TAPS_ASF_ALIGN	8

/* Statistics grid of LTM: 12x9 cells of 24x24 samples */
#define LTM_COLS	12
#define LTM_ROWS	9
#define LTM_CELL	24

/* Step of the pseudo random generators for one pixel pair and for one line */
#define PRNG_STEP	0x2e523085
#define PRNG_LINE	0x0e858601

enum out {
	OUT_DS4,
	OUT_FULL,
	OUT_PDI,
	OUT_VID,
	OUT_DSP,
	OUT_TFI,
	OUT_LTM,
	NUM_OUT
};

struct range {
	int a;
	int e;
};

struct scaler {
	s64 step;
	int in;
	int out;
	int reso;
	int r1;
	int r2;
};

/* One direction of a pass */
struct axis {
	int stage;
	int max_fetch;
	/* Input and the part of it that is used */
	int in_fmt;
	int in_size;
	int off;
	int size;
	bool zoom;
	int zoom_l;
	int zoom_b;
	int win_l;
	int win_b;
	/* Reference and images from the next smaller stage */
	int ref_fmt;
	int pdi_in;
	int pdi_in_size;
	int tfi_in;
	int tfi_in_size;
	/* Filters */
	int k_anr;
	int k_cyl;
	int k_f2;
	int k_tf;
	int k_erode;
	int k_dilate;
	int k_cup;
	int k_mask;
	int k_asf;
	/* Blocks for the refinement of the motion, relative to the used part */
	int block_off;
	int num_blocks;
	int block_size;
	/* Outputs */
	int fmt[NUM_OUT];
	int out_size[NUM_OUT];
	bool ds4_scale;
	bool chroma_up;
	int cosited;
	int even;
	/* Video and display: part of the input and rounding */
	int crop_l[2];
	int crop_b[2];
	int round1[2];
	int round2[2];
	int ltm_shift;
};

/* Values of a pass that do not depend on the direction */
struct pass_info {
	bool ltm_apply;
	bool has_ref;
	u32 anr_seed;
	u32 lnr[6];
	u32 tf_lnr[4];
	u32 tf_seed;
	bool tf_dither;
	bool grain;
	u32 grain_seed;
	u32 grain_mult;
};

/* Alignment and scale factors of a direction */
struct scale {
	bool split;
	int al_in;
	int al_ref;
	int al_pdi_in;
	int al_tfi_in;
	int al[NUM_OUT];
	int min[NUM_OUT];
	int out_off[2];
	int out_b[2];
	struct scaler luma[2];
	struct scaler chroma[2];
	struct scaler ltm;
};

/* Next open pixel of each output on the way from right to left */
struct cursor {
	int n;
	int open[NUM_OUT];
	int left[NUM_OUT];
	int right[NUM_OUT];
	int rounded[NUM_OUT];
	/* Next open block, -1 if there is none left */
	int block;
};

struct stripe {
	struct range fetch;
	bool left_edge;
	bool right_edge;
	int ref_a;
	struct range anr;
	struct range tf;
	bool in_zoom;
	struct range ref;
	struct range behind_tf;
	struct range chroma_in;
	struct range chroma_cl;
	struct range luma_cl;
	bool has_luma_cl;
	struct range ltm;
	int ltm_last;
	int asf_a;
	struct range nps;
	bool has_nps;
	struct range out[NUM_OUT];
	struct range d4_in;
	struct range d4_out;
	struct range out_l[2];
	struct range out_c[2];
	/* Blocks for the refinement that lie in this stripe */
	int first_block;
	int num_blocks;
};

struct ipe_stripe_work {
	struct {
		struct axis x;
		struct axis y;
		struct pass_info info;
	} passes[IPE_NUM_STAGES];
	struct scale sx;
	struct scale sy;
	struct cursor cursor;
	struct stripe sv;
	struct stripe sh[MAX_PER_PASS];
};

size_t ipe_stripe_work_size(void)
{
	return sizeof(struct ipe_stripe_work);
}

/* -----------------------------------------------------------------------------
 * Helpers
 */

static int div_q(s64 a, s64 b)
{
	return div64_s64(a, b);
}

static int half(int v)
{
	return v / 2;
}

static int mod(int a, int b)
{
	int r = a % b;

	return r < 0 ? r + b : r;
}

static int down(int v, int al)
{
	return v / al * al;
}

static int next_stage(int v)
{
	return ((v + 7) >> 3) << 1;
}

static int align_in(int fmt)
{
	switch (fmt) {
	case 0:
	case IPE_FMT_INDICATIONS + 1:
		return 1;
	case IPE_FMT_PDI10:
		return 10;
	case IPE_FMT_PD10:
		return 4;
	case IPE_FMT_UBWC_TP10:
	case IPE_FMT_TP10:
		return 6;
	default:
		return 2;
	}
}

static int align_out(int fmt)
{
	return fmt == IPE_FMT_PD10 ? 8 : align_in(fmt);
}

static int align_y(int fmt)
{
	return fmt && fmt != IPE_FMT_INDICATIONS && fmt != IPE_FMT_REFINEMENT ?
		2 : 1;
}

/* Compressed formats write whole tiles */
static int min_width(int fmt)
{
	switch (fmt) {
	case IPE_FMT_UBWC_TP10:
		return 98;
	case IPE_FMT_UBWC_NV12:
	case IPE_FMT_UBWC_NV12_4R:
		return 130;
	default:
		return 0;
	}
}

/* Precision of the phase, coarser for strong reductions */
static int scaler_reso(s64 step)
{
	if (step > 64 * ONE)
		return 0;
	if (step > 32 * ONE)
		return 1;
	return step > 16 * ONE ? 2 : 3;
}

static void scaler_init(struct scaler *s, s64 step, int in, int out, int r1,
			int r2)
{
	s->step = step;
	s->in = in;
	s->out = out;
	s->reso = scaler_reso(step);
	s->r1 = r1;
	s->r2 = r2;
}

/* Input pixels needed for an output pixel */
static int scaler_back_first(int x, const struct scaler *s)
{
	return (s->step * x) >> Q;
}

static int scaler_back_last(int x, const struct scaler *s)
{
	s64 v = s->step * (x + 1);
	int full = v >> Q;

	return full - ((v >> (Q - s->reso)) == ((s64)full << s->reso));
}

static struct range scaler_back(int a, int e, const struct scaler *s)
{
	struct range r = { a, e };

	if (s->step != ONE) {
		r.a = scaler_back_first(a, s);
		r.e = scaler_back_last(e, s);
	}
	return r;
}

/* Output pixels available from the input */
static int scaler_fwd_first(int x, const struct scaler *s)
{
	int q = div_q((s64)x << Q, s->step);

	if (((s64)x << s->reso) >= ((q + 1) * s->step) >> (Q - s->reso))
		q++;
	return ((q * s->step) >> (Q - s->reso)) == (s64)x << s->reso ? q : q + 1;
}

static int scaler_fwd_last(int x, const struct scaler *s)
{
	int q = div_q((s64)++x << Q, s->step);

	if (((s64)x << s->reso) >= ((q + 1) * s->step) >> (Q - s->reso))
		q++;
	return q - 1;
}

/* What is left behind a filter. Outer edges are padded and lose nothing. */
static struct range filter_fwd(struct range r, int taps, bool left, bool right)
{
	if (taps > 1) {
		if (!left)
			r.a += taps >> 1;
		if (!right)
			r.e -= taps >> 1;
	}
	return r;
}

static struct range filter_back(struct range r, int taps)
{
	if (taps > 1) {
		r.a -= taps >> 1;
		r.e += (taps >> 1) - !(taps & 1);
	}
	return r;
}

static struct range chroma_back(struct range r, int cosited, int even)
{
	int u = cosited == 1 && even == 1 ? 1 : 2;

	r.a -= 2 * u;
	r.e += ((!cosited || !even) + (u ^ 3)) * 2;
	return r;
}

static struct range ds4_back(int a, int e, bool scale)
{
	struct range r = { a, e };

	if (scale) {
		r.a = down(4 * a, 8) - TAPS_DS4 / 2;
		r.e = (down(4 * e + 3, 8) | 7) + TAPS_DS4 / 2;
	}
	return r;
}

/* Align a range inwards */
static struct range align_range(int a, int e, int al, int last)
{
	struct range r;

	e = min(e, last);
	a = max(a, 0);
	if (a > last) {
		r.a = last + 1;
		r.e = last + 1;
		return r;
	}
	r.a = a + mod(al - mod(a, al), al);
	r.e = e - (e < last ? mod(e + 1, al) : 0);
	return r;
}

/* Widen an output that is too narrow for its format */
static struct range widen(struct range r, int width, int al, int size,
			  int last, int first)
{
	int a = r.a, e;

	if (r.e + 1 - a >= width)
		return r;
	e = down(a + width - 1, al) + al - 1;
	if (last < e) {
		e = (last < size - 1 ? down(last + 1, al) : size) - 1;
		if (e + 1 - a >= width)
			return r;
		a = down(1 - width + e, al);
		if (a < first)
			a = down(first + al - 1, al);
	}
	r.a = a;
	r.e = min(e, size - 1);
	return r;
}

/* -----------------------------------------------------------------------------
 * Setup of a direction
 */

static int scale_setup(const struct axis *d, struct scale *s, bool split)
{
	int i;

	memset(s, 0, sizeof(*s));
	s->split = split;

	if (split) {
		s->al_in = align_in(d->in_fmt);
		s->al_ref = align_in(d->ref_fmt);
		s->al_tfi_in = align_in(d->tfi_in);
		s->al_pdi_in = align_in(d->pdi_in);
	} else {
		s->al_in = align_y(d->in_fmt);
		s->al_ref = align_y(d->ref_fmt);
		s->al_tfi_in = align_y(d->tfi_in);
		s->al_pdi_in = align_y(d->pdi_in);
	}
	for (i = 0; i < NUM_OUT; i++)
		s->al[i] = split ? align_out(d->fmt[i]) : align_y(d->fmt[i]);
	s->al[OUT_LTM] = 1;

	if (split) {
		if (d->stage == IPE_STAGE_FULL) {
			s->min[OUT_VID] = min_width(d->fmt[OUT_VID]);
			s->min[OUT_DSP] = min_width(d->fmt[OUT_DSP]);
			s->min[OUT_FULL] = min_width(d->fmt[OUT_FULL]);
		}
		s->min[OUT_DS4] = s->al[OUT_DS4];
		s->min[OUT_PDI] = s->al[OUT_PDI];
	}

	for (i = 0; i < 2; i++) {
		int o = OUT_VID + i;
		s64 step = ONE, step_c = ONE;

		if (d->fmt[o]) {
			/* Enlarging needs a different block */
			if (d->out_size[o] > d->crop_b[i] ||
			    d->out_size[o] < 2)
				return -EINVAL;
			s->out_off[i] = (s16)(d->crop_l[i] - d->off);
			s->out_b[i] = min(d->crop_b[i],
					  d->size - s->out_off[i]);
			step = div_q((s64)s->out_b[i] << Q, d->out_size[o]);
			step_c = div_q((s64)s->out_b[i] << Q,
				       d->out_size[o] >> 1);
		}
		scaler_init(&s->luma[i], step, s->out_b[i], d->out_size[o],
			    0, 0);
		scaler_init(&s->chroma[i], step_c, s->out_b[i],
			    d->out_size[o] >> 1, d->round1[i], d->round2[i]);
	}
	scaler_init(&s->ltm, d->fmt[OUT_LTM] ?
		    div_q((s64)d->in_size << Q, d->out_size[OUT_LTM]) : ONE,
		    d->in_size, d->out_size[OUT_LTM], 0, 0);
	return 0;
}

static bool scaled_outputs(const struct axis *d)
{
	return d->fmt[OUT_VID] || d->fmt[OUT_DSP];
}

/* Loss at an edge between the input and the noise reduced image */
static int edge_front(const struct axis *d)
{
	return half(d->k_anr) + half(d->k_f2) + half(d->k_cyl);
}

static int num_stripes(const struct axis *d, const struct scale *s)
{
	int front = edge_front(d), tf = front + half(d->k_tf);
	int al = max(s->al[OUT_DS4] * 2 | 1,
		     s->al[OUT_FULL] > 3 ? s->al[OUT_FULL] / 2 - 1 : 0);
	int max_fetch = d->max_fetch;
	int edge, out = tf, w, size;
	s64 step = 0;

	if (scaled_outputs(d))
		out += half(d->k_cup) + 4 + half(d->k_asf) + half(d->k_mask);
	edge = max3(al + tf, out, front + 4);
	if (d->stage == IPE_STAGE_DS4 && d->zoom)
		max_fetch -= (s->al_in + 17) / s->al_in * s->al_in * 2;

	w = max_fetch + 2 - half(edge + 1) * 4 - 2 * s->al_in;
	if (scaled_outputs(d)) {
		int loss = 0, i;

		for (i = 0; i < 2; i++)
			if (d->stage == IPE_STAGE_FULL && d->fmt[OUT_VID + i])
				loss = max(loss, (int)(((s->al[OUT_VID + i] - 1) *
					s->luma[i].step + ONE - 1) >> Q));
		w -= 2 + loss;
		step = d->fmt[OUT_VID] &&
			s->luma[0].step >= s->luma[1].step ?
			s->luma[0].step : s->luma[1].step;
	}

	if (step) {
		w = div_q((s64)w << Q, step) & ~1;
		size = div_q(((s64)d->size << Q) + step - 1, step);
	} else {
		w &= ~1;
		size = d->size;
	}
	return w > 0 ? (w + size - 1) / w : -EINVAL;
}

/* -----------------------------------------------------------------------------
 * Backwards: from the outputs to the pixels to fetch
 */

static bool is_open(const struct axis *d, const struct cursor *c, enum out o)
{
	return d->fmt[o] && c->open[o] >= 0;
}

/* Where the outputs of stripe i should start, spread evenly */
static void wanted_left(const struct axis *d, const struct scale *s, int i,
			struct cursor *c)
{
	int n = c->n, q = (++i * d->size + n - 1) / n;
	bool last = i >= n;
	int o, v;

	for (o = 0; o < NUM_OUT; o++) {
		c->left[o] = 0;
		if (!d->fmt[o] || last)
			continue;
		switch (o) {
		case OUT_DS4:
			v = d->out_size[o] - (i * d->out_size[o] + n - 1) / n;
			break;
		case OUT_LTM:
			v = div_q((s64)(d->off + d->size - q) * d->out_size[o],
				  d->in_size);
			break;
		case OUT_VID:
		case OUT_DSP:
			v = div_q((s64)(d->size - d->crop_l[o - OUT_VID] +
					d->off - q) * d->out_size[o],
				  d->crop_b[o - OUT_VID]);
			break;
		default:
			v = d->size - q;
			break;
		}
		c->left[o] = max(down(v, s->al[o]), 0);
	}
}

static void wanted_right(const struct axis *d, const struct scale *s,
			 struct cursor *c)
{
	int o;

	for (o = 0; o < NUM_OUT; o++) {
		int e = c->open[o];

		c->right[o] = o == OUT_LTM ? 0xff : 0;
		if (!d->fmt[o])
			continue;
		if (o < OUT_TFI && e >= 0) {
			if (e + 1 - c->left[o] < s->min[o])
				e = c->left[o] + s->min[o] - 1;
			e = min(down(e, s->al[o]) + s->al[o] - 1,
				d->out_size[o] - 1);
		}
		c->right[o] = e;
	}
}

static struct range ltm_back(const struct axis *d, const struct scale *s,
			     int a, int e)
{
	struct range r = scaler_back(max(a, 0),
				     min(e, d->out_size[OUT_LTM] - 1), &s->ltm);

	r.a = max(r.a, 0);
	r.e = min(r.e, d->in_size - 1);
	if (d->max_fetch && r.e - r.a >= d->max_fetch)
		r.a = r.e + 1 - d->max_fetch;
	return filter_back(chroma_back(r, d->cosited, d->even), d->k_cup);
}

static int fetch_right(const struct axis *d, const struct scale *s,
		       const struct cursor *c)
{
	int front = edge_front(d), tf = half(d->k_tf);
	int first = 0, ltm = 0, scaled = 0, v = 0, i;
	bool any = false;

	if (is_open(d, c, OUT_DS4)) {
		v = ds4_back(0, c->right[OUT_DS4], d->ds4_scale).e;
		any = true;
	}
	if (is_open(d, c, OUT_TFI)) {
		v = max(v, c->right[OUT_TFI]);
		any = true;
	}
	if (is_open(d, c, OUT_FULL)) {
		v = max(v, c->right[OUT_FULL]);
		any = true;
	}
	v = max(v, 0) + tf;
	if (is_open(d, c, OUT_PDI)) {
		v = max(v, c->right[OUT_PDI]);
		any = true;
	}
	if (any)
		first = max(v, 0) + front + d->off;

	if (is_open(d, c, OUT_LTM))
		ltm = ltm_back(d, s, 0, c->right[OUT_LTM]).e + tf + front +
			d->off;

	if (d->stage == IPE_STAGE_FULL) {
		struct range r = { 0, 0 };

		for (i = 0; i < 2; i++) {
			int e = c->right[OUT_VID + i];

			if (!is_open(d, c, OUT_VID + i))
				continue;
			r.e = max(r.e, s->out_off[i] +
				  max(scaler_back(0, e, &s->luma[i]).e,
				      scaler_back(0, half(e), &s->chroma[i]).e));
		}
		r.e = min(r.e, d->size - 1);
		r.e += half(d->k_mask) + half(d->k_asf);
		r = chroma_back(r, d->cosited, d->even);
		scaled = r.e + half(d->k_cup) + tf + front + d->off;
	}
	return max3(first, ltm, scaled);
}

static int aligned_left(const struct scale *s, const struct cursor *c, enum out o)
{
	int a = c->left[o];

	if (c->right[o] + 1 - a < s->min[o])
		a = c->right[o] + 1 - s->min[o];
	return down(max(a, 0), s->al[o]);
}

static int fetch_left(const struct axis *d, const struct scale *s,
		      const struct cursor *c)
{
	int front = edge_front(d), tf = half(d->k_tf);
	int none = d->in_size - 1;
	int first = none, ltm = none, scaled = none, v = none, i;
	bool any = false;

	if (is_open(d, c, OUT_DS4)) {
		v = min(v, ds4_back(aligned_left(s, c, OUT_DS4), 0,
				    d->ds4_scale).a);
		any = true;
	}
	if (is_open(d, c, OUT_TFI)) {
		v = min(v, down(c->left[OUT_TFI], s->al[OUT_TFI]));
		any = true;
	}
	if (is_open(d, c, OUT_FULL)) {
		v = min(v, aligned_left(s, c, OUT_FULL));
		any = true;
	}
	v -= tf;
	if (is_open(d, c, OUT_PDI)) {
		v = min(v, aligned_left(s, c, OUT_PDI));
		any = true;
	}
	if (any)
		first = min(v, none) - front + d->off;

	if (is_open(d, c, OUT_LTM))
		ltm = max(ltm_back(d, s, c->left[OUT_LTM],
				   c->right[OUT_LTM]).a - tf - front + d->off, 0);

	if (d->stage == IPE_STAGE_FULL) {
		struct range r = { none, 0 };

		for (i = 0; i < 2; i++) {
			int a;

			if (!is_open(d, c, OUT_VID + i))
				continue;
			a = aligned_left(s, c, OUT_VID + i);
			r.a = min(r.a, s->out_off[i] +
				  min(scaler_back(a, 0, &s->luma[i]).a,
				      scaler_back(a >> 1, 0, &s->chroma[i]).a));
		}
		r.a = max(r.a, 0) - half(d->k_asf) - half(d->k_mask);
		r = chroma_back(r, d->cosited, d->even);
		scaled = r.a - half(d->k_cup) - tf - front + d->off;
	}
	return min3(first, ltm, scaled);
}

/* A stripe with a block for the refinement must contain it with a margin */
static int blocks_right(const struct axis *d, const struct cursor *c, int e)
{
	int margin = half(TAPS_REFINE) + edge_front(d);

	if (c->block < 0)
		return e;
	return max(e, d->zoom_l + d->block_off +
		      (c->block + 1) * d->block_size - 1 + margin);
}

/* Fetch as many of the open blocks as fit */
static int blocks_left(const struct axis *d, const struct cursor *c, int a,
		       int e)
{
	int margin = half(TAPS_REFINE) + edge_front(d);
	int off = d->zoom_l + d->block_off;
	int left;

	if (c->block < 0)
		return a;
	if (off <= a) {
		int n = ((c->block + 1) * d->block_size + off - a - 1 - margin +
			 d->block_size) / d->block_size;

		n = min(n, MAX_BLOCKS);
		off += (n >= 1 ? c->block + 1 - n : c->block) * d->block_size;
	}
	left = min(max(off - margin, 0), a);
	return e - left >= d->max_fetch ? a : left;
}

static void find_blocks(const struct axis *d, const struct cursor *c,
			struct stripe *r)
{
	int size = d->block_size, start = d->zoom_l + d->block_off;
	int a = r->ref.a, e = r->ref.e, first, last;

	if (c->block < 0)
		return;
	/* The filter needs pixels around a block, except for the edges */
	if (e < d->zoom_l + d->zoom_b - 1)
		e -= TAPS_REFINE / 2;
	if (a > d->zoom_l)
		a += TAPS_REFINE / 2;
	last = min((e + 1 - start) / size - 1, c->block);
	first = max3((a - 1 + size - start) / size, last - (MAX_BLOCKS - 1), 0);
	if (first > last)
		return;
	r->first_block = first;
	r->num_blocks = last - first + 1;
}

static void fetch_range(const struct axis *d, const struct scale *s, int i,
			struct cursor *c, struct stripe *r)
{
	int max_fetch = d->max_fetch, al = s->al_in;
	int first = d->off, last = d->off + d->size - 1;
	int front = edge_front(d);
	int a, e;

	if (d->stage == IPE_STAGE_DS4 && d->zoom)
		max_fetch -= (al + 17) / al * al * 2;

	wanted_left(d, s, i, c);
	wanted_right(d, s, c);
	e = fetch_right(d, s, c);
	a = fetch_left(d, s, c);
	e = blocks_right(d, c, e);
	a = blocks_left(d, c, a, e);

	a = down(a, al);
	e = down(e + al, al) - 1;
	if (e - a >= max_fetch)
		a = down(e - max_fetch + al, al);
	if (e - a < -1) {
		e = (al + MIN_FETCH - 1) / al * al - 1;
		a = 0;
	}
	if (e - a < MIN_FETCH - 1) {
		e = min(down(al + a + MIN_FETCH - 1, al) - 1, last);
		a = down(min(a, e - (MIN_FETCH - 1)), al);
	}
	if (e >= last) {
		r->right_edge = true;
		a = blocks_left(d, c, fetch_left(d, s, c), last);
		a = down(max(min(a, last + 1 - MIN_FETCH), first), al);
		if (last - a >= max_fetch)
			a = down(last - max_fetch + al, al);
		e = last;
	}
	if (a <= first) {
		r->left_edge = true;
		e = max(first + MIN_FETCH - 1,
			blocks_right(d, c, fetch_right(d, s, c)));
		e = min(down(e + al, al) - 1, last);
		if (e - first >= max_fetch)
			e = min(down(first + max_fetch - al, al) - 1, last);
		a = first;
	}

	/* A stripe must not end within the first pixels of the used part */
	if (d->stage == IPE_STAGE_DS4 && d->zoom) {
		int v = e - front, z = d->zoom_b + d->zoom_l;

		if (!r->right_edge && d->zoom_l <= v && v - d->zoom_l < 19)
			e = min(down(al + 18 - (v - d->zoom_l), al) + e,
				d->size + d->off - 1);
		v = a + front;
		if (!r->left_edge && v < z && z - v - 1 < 19) {
			a = max(a - down(al + 18 - (z - v - 1), al), d->off);
			if (e + 1 - a > max_fetch)
				a = z;
		}
	}
	if (!d->zoom) {
		if (!r->left_edge)
			a -= mod(a + front, s->al_ref);
		if (!r->right_edge)
			e += s->al_ref - 1 - mod(e - front, s->al_ref);
		while (e - a + 1 > max_fetch)
			a += s->al_ref;
	}
	r->fetch.a = a;
	r->fetch.e = e;
}

/* -----------------------------------------------------------------------------
 * Forwards: from the fetched pixels to the outputs
 */

static struct range scaled_range(const struct axis *d, const struct scale *s,
				 struct cursor *c, int i, struct range in)
{
	const struct scaler *sl = &s->luma[i], *sc = &s->chroma[i];
	int o = OUT_VID + i, al = s->al[o], width = s->min[o];
	int size = d->out_size[o], off = s->out_off[i];
	int a, e, first, last;
	struct range r = { 0, 0 };

	a = max(in.a, off) - off;
	a = max(scaler_fwd_first(a, sl), scaler_fwd_first(a, sc) * 2);
	e = min(in.e, off + s->out_b[i] - 1) - off;
	e = min(scaler_fwd_last(e, sl), scaler_fwd_last(e, sc) * 2 | 1);
	first = down(a + (a & 1) + al - 1, al);
	last = e + (e & 1) - 1;
	e = last < size - 1 ? down(last + 1, al) : size;
	a = max(c->left[o], first);
	last = e - 1;
	e = min(last, c->open[o]);
	c->rounded[o] = 0;

	if (a < e) {
		a = down(a + al - 1, al);
		c->rounded[o] = a;
		e = (e < size - 1 ? down(e + 1, al) : size) - 1;
		if (e + 1 - a < width) {
			int w = down(width + a - 1, al) + al - 1;
			bool fits = false;

			if (last < w) {
				w = (last < size - 1 ?
				     down(last + 1, al) : size) - 1;
				if (width <= w + 1 - a) {
					fits = true;
				} else {
					a = down(1 - width + w, al);
					if (a < first)
						a = down(first + al - 1, al);
				}
			}
			if (!fits)
				e = min(w, size - 1);
		}
	}
	if (e <= a) {
		c->rounded[o] = 0;
		return r;
	}
	r.a = a;
	r.e = e;
	return r;
}

/* Crops and result of the reduction by four */
static struct range ds4_fwd(struct range r, bool scale, bool left, bool right,
			    struct range *in)
{
	int ca = r.a >> 1, a, e, d, m;

	in->a = ca * 2 - r.a;
	in->e = (r.e | 1) - r.a;
	r.a = ca * 2;
	r.e |= 1;
	if (!scale)
		return r;

	r = filter_fwd(r, TAPS_DS4, left, right);
	a = r.a;
	e = r.e;
	d = a + 7 >= 0 ? 7 - (a + 7) % 8 : 7 + (-(a + 7)) % 8;
	in->a += d;
	a += d;
	m = right ? 2 : 8;
	d = e + 1 - down(e + 1, m);
	in->e -= d;
	e -= d;

	r.a = a / 4;
	r.e = right ? ((e + 4) / 4 - 1) | 1 : (e + 1) / 4 - 1;
	return r;
}

static struct range refinement_range(const struct axis *d,
				     const struct cursor *c,
				     const struct stripe *r)
{
	int size = d->out_size[OUT_TFI], a = r->behind_tf.a - d->off;
	int b = r->behind_tf.e - d->off;
	struct range o;

	if (d->zoom) {
		a = max(d->zoom_l, r->behind_tf.a) - d->zoom_l;
		b = min(r->behind_tf.e, d->zoom_l + d->zoom_b - 1) - d->zoom_l;
	}
	o = align_range(a, b, 2, c->open[OUT_TFI]);
	if (1 - o.a + o.e < 8) {
		int e = half(o.a + 7) * 2;

		if (e < b) {
			e |= 1;
		} else {
			int g = b < size - 1 ? half(b + 1) * 2 : size;

			e = g - 1;
			if (e + 1 - o.a > 7)
				return o;
			o.a = half(g - 8) * 2;
			if (o.a < a)
				o.a = half(a + 1) * 2;
		}
		o.e = min(e, size - 1);
	}
	return o;
}

static void forward(const struct axis *d, const struct scale *s,
		    struct cursor *c, struct stripe *r)
{
	int zoom_l = d->zoom ? d->zoom_l : 0;
	int zoom_e = zoom_l + (d->zoom ? d->zoom_b : d->in_size) - 1;
	bool left = r->left_edge, right = r->right_edge;
	struct range v = r->fetch, in;
	int o;

	c->rounded[OUT_VID] = 0;
	c->rounded[OUT_DSP] = 0;
	r->in_zoom = true;

	if (!s->split) {
		r->ref_a = v.a;
		r->anr = v;
		r->tf = v;
		r->ref.a = max(zoom_l, v.a);
		r->ref.e = min(v.e, zoom_e);
		r->behind_tf = v;
		r->chroma_in.a = half(v.a);
		r->chroma_in.e = half(v.e - 1);
		v.a = max(v.a, d->off);
		v.e = min(v.e, d->off + d->size - 1);
		r->chroma_cl.a = half(v.a);
		r->chroma_cl.e = half(v.e);
		r->luma_cl = v;
		r->has_luma_cl = true;
		if (d->fmt[OUT_LTM]) {
			r->ltm.a = scaler_fwd_first(v.a, &s->ltm);
			r->ltm.e = scaler_fwd_last(v.e, &s->ltm);
			r->ltm_last = r->ltm.e;
			r->out[OUT_LTM].e = d->out_size[OUT_LTM] - 1;
		}
		r->asf_a = v.a;
		r->nps.a = v.a - d->off;
		r->nps.e = v.e - d->off;
		r->has_nps = true;
		for (o = OUT_VID; o <= OUT_DSP; o++)
			if (d->fmt[o])
				r->out[o].e = d->out_size[o] - 1;
	} else {
		r->ref_a = left ? v.a : v.a + 4;
		v = filter_fwd(v, d->k_cyl, left, right);
		v = filter_fwd(v, d->k_f2, left, right);
		r->anr = v;
		v = filter_fwd(v, d->k_anr, left, right);
		r->tf = v;
		r->ref = v;
		if (d->zoom) {
			if (zoom_l > v.e || v.a > zoom_e) {
				r->in_zoom = false;
			} else {
				r->ref.a = max(v.a, zoom_l);
				r->ref.e = min(v.e, zoom_e);
			}
		}
		v = filter_fwd(v, d->k_tf, left, right);
		r->behind_tf = v;

		if (scaled_outputs(d) || d->fmt[OUT_LTM]) {
			v = filter_fwd(v, d->k_cup, left, right);
			r->chroma_in.a = half(v.a);
			r->chroma_in.e = half(v.e - 1);
			v.a = max(v.a, d->off);
			v.e = min(v.e, d->off + d->size - 1);
			r->chroma_cl.a = half(v.a);
			r->chroma_cl.e = half(v.e);
			if (d->chroma_up) {
				if (!left)
					v.a += d->cosited >= 1 && d->even >= 1 ?
						2 : 4;
				if (!right)
					v.e -= 4;
			}
			r->luma_cl = v;
			r->has_luma_cl = true;
			if (d->fmt[OUT_LTM]) {
				r->ltm.a = scaler_fwd_first(v.a, &s->ltm);
				r->ltm.e = scaler_fwd_last(v.e, &s->ltm);
				r->ltm_last = min(r->ltm.e, c->open[OUT_LTM]);
				r->out[OUT_LTM].a = r->ltm.a;
				r->out[OUT_LTM].e = r->ltm_last;
			} else {
				v = filter_fwd(v, d->k_mask, left, right);
				r->asf_a = v.a;
				v = filter_fwd(v, d->k_asf, left, right);
				v.a -= d->off;
				v.e -= d->off;
				r->nps = v;
				r->has_nps = true;
				for (o = 0; o < 2; o++)
					if (d->fmt[OUT_VID + o])
						r->out[OUT_VID + o] =
							scaled_range(d, s, c, o, v);
			}
		}
	}

	v.a = r->behind_tf.a - d->off;
	v.e = r->behind_tf.e - d->off;
	if (d->fmt[OUT_FULL]) {
		in = align_range(half(max(v.a, c->left[OUT_FULL]) + 1) * 2, v.e,
				 s->al[OUT_FULL], c->open[OUT_FULL]);
		c->rounded[OUT_FULL] = in.a;
		r->out[OUT_FULL] = widen(in, s->min[OUT_FULL], s->al[OUT_FULL],
					 d->out_size[OUT_FULL], v.e, v.a);
	}
	if (d->fmt[OUT_TFI])
		r->out[OUT_TFI] = refinement_range(d, c, r);
	if (d->fmt[OUT_PDI]) {
		int a = r->tf.a - d->off, e = r->tf.e - d->off;

		in = align_range(a, e, s->al[OUT_PDI], c->open[OUT_PDI]);
		r->out[OUT_PDI] = widen(in, s->min[OUT_PDI], s->al[OUT_PDI],
					d->out_size[OUT_PDI], e, a);
	}
	if (d->fmt[OUT_DS4]) {
		in.a = 0;
		in.e = 0;
		r->d4_out = v;
		if (d->ds4_scale)
			r->d4_out = ds4_fwd(v, true, left, right, &in);
		r->d4_in.a = v.a + in.a;
		r->d4_in.e = v.a + in.e;
		in = align_range(max(r->d4_out.a, c->left[OUT_DS4]),
				 r->d4_out.e, s->al[OUT_DS4], c->open[OUT_DS4]);
		in = widen(in, s->min[OUT_DS4], s->al[OUT_DS4],
			   d->out_size[OUT_DS4], r->behind_tf.e,
			   r->behind_tf.a);
		if (in.e > in.a)
			r->out[OUT_DS4] = in;
	}
}

static void one_stripe(const struct axis *d, const struct scale *s, int i,
		       struct cursor *c, struct stripe *r)
{
	int o;

	memset(r, 0, sizeof(*r));
	if (s->split) {
		fetch_range(d, s, i, c, r);
	} else {
		r->left_edge = true;
		r->right_edge = true;
		r->fetch.a = d->off;
		r->fetch.e = d->off + d->size - 1;
	}
	forward(d, s, c, r);
	if (s->split && d->num_blocks) {
		find_blocks(d, c, r);
		if (r->num_blocks)
			c->block = r->first_block - 1;
	}

	if (d->stage == IPE_STAGE_FULL) {
		for (o = 0; o < 2; o++) {
			struct range v = r->out[OUT_VID + o];
			int off = s->out_off[o];

			if (v.a >= v.e)
				continue;
			r->out_l[o].a = scaler_back_first(v.a, &s->luma[o]) + off;
			r->out_l[o].e = scaler_back_last(v.e, &s->luma[o]) + off;
			r->out_c[o].a = scaler_back_first(half(v.a),
							  &s->chroma[o]) + off;
			r->out_c[o].e = scaler_back_last(half(v.e),
							 &s->chroma[o]) + off;
		}
	}

	for (o = 0; o < NUM_OUT; o++) {
		int a = r->out[o].a;

		if (a >= r->out[o].e)
			continue;
		if ((o == OUT_FULL || o == OUT_VID || o == OUT_DSP) &&
		    c->rounded[o])
			a = c->rounded[o];
		c->open[o] = a - 1;
	}
}

static bool all_done(const struct axis *d, const struct cursor *c)
{
	int o;

	for (o = 0; o < NUM_OUT; o++)
		if (d->fmt[o] && c->open[o] >= (o == OUT_LTM ? 0 : 1))
			return false;
	return true;
}

static void cursor_init(const struct axis *d, struct cursor *c)
{
	int o;

	memset(c, 0, sizeof(*c));
	for (o = 0; o < NUM_OUT; o++)
		c->open[o] = d->out_size[o] - 1;
	if (d->zoom)
		c->open[OUT_TFI] = d->zoom_b - 1;
	c->block = d->num_blocks - 1;
}

/* Returns the number of stripes */
static int layout_pass(struct ipe_stripe_work *w, const struct axis *x,
		       const struct axis *y, unsigned int num_cores)
{
	struct cursor *c = &w->cursor;
	int n, ret;

	ret = scale_setup(x, &w->sx, true);
	if (ret)
		return ret;
	ret = scale_setup(y, &w->sy, false);
	if (ret)
		return ret;

	cursor_init(y, c);
	one_stripe(y, &w->sy, 0, c, &w->sv);

	n = num_stripes(x, &w->sx);
	if (n < 0)
		return n;
	if (num_cores == 2 && x->stage == IPE_STAGE_FULL)
		n = half(n + 1) * 2;

	cursor_init(x, c);
	c->n = n;
	for (n = 0; !all_done(x, c); n++) {
		if (n == MAX_PER_PASS)
			return -E2BIG;
		one_stripe(x, &w->sx, n, c, &w->sh[n]);
	}
	return n;
}

/* -----------------------------------------------------------------------------
 * Values for the hardware
 */

/* Results of one direction that the other one needs, too */
struct result {
	bool crop[IPE_NUM_CROPS];
	bool input_crop;
	bool ref_crop;
	struct range pdi_pack;
	struct range tfi_erode;
	struct range tfi_dilate;
	struct range tfi_out;
	int tfi_out_size;
	struct range tfi_in;
	int tfi_in_size;
	struct range tfi_up;
	int tfi_up_size;
	bool tfi_left;
	bool tfi_right;
	u32 tf_lnr;
	int asf_offset;
	int asf_center;
};

static void put_range(struct ipe_fw_range *r, int a, int e)
{
	r->first = cpu_to_le16(a);
	r->last = cpu_to_le16(e);
}

static void put_crop(struct ipe_fw_1d *f, struct result *res, enum ipe_crop i,
		     int a, int e, bool enable)
{
	put_range(&f->crop[i], a, e);
	res->crop[i] = enable;
}

static void put_scaler(struct ipe_fw_scaler *f, const struct scaler *s,
		       struct range in, int a, int e)
{
	int r1 = s->r1, r2 = s->r2;

	/* The checkerboard patterns change their role on odd pixels */
	if (a & 1) {
		if (r1 == 1 || r1 == 2)
			r1 = 3 - r1;
		if (r2 == 1 || r2 == 2)
			r2 = 3 - r2;
	}
	f->phase_init = cpu_to_le32((s->step * a) & (ONE - 1));
	f->phase_step = cpu_to_le32(s->step);
	f->enable = cpu_to_le16(s->step != ONE);
	f->input = cpu_to_le16(in.e - in.a + 1);
	f->output = cpu_to_le16(e - a + 1);
	f->interp_reso = cpu_to_le16(s->reso);
	f->rounding_v = cpu_to_le16(r2);
	f->rounding_h = cpu_to_le16(r1);
}

static void put_ltm_apply(struct ipe_fw_1d *f, int a, int size, bool horizontal)
{
	int n = horizontal ? LTM_COLS : LTM_ROWS;
	int cell = (max(horizontal ? 320 : 240, size) + n - 1) / n;
	int inv = 0x10000 / cell;

	f->ltm_apply.cell_size = cpu_to_le16(cell);
	f->ltm_apply.inv_cell_size = cpu_to_le16(inv);
	f->ltm_apply.first_cell = cpu_to_le16(a / cell);
	f->ltm_apply.first_offset = cpu_to_le16(a % cell);
	f->ltm_apply.first_weight = cpu_to_le16(a % cell * inv);
}

static void put_ltm_collect(struct ipe_fw_1d *f, const struct axis *d,
			    const struct scale *s, const struct stripe *r)
{
	int cell = LTM_CELL >> d->ltm_shift, h = cell >> 1;
	int a = r->ltm.a, e = r->ltm_last >= 0 ? min(r->ltm.e, r->ltm_last) :
						 r->ltm_last;
	int first = 0, off = a, n = 0, conv_a, conv_e, skip;
	int y0 = r->luma_cl.a, y1 = r->luma_cl.e;

	if (a >= h) {
		first = (a - h) / cell + 1;
		off = (a - h) % cell;
	}
	if (e + 1 >= h)
		n = (e + 1 - h) / cell + 1;
	conv_a = first ? first - 1 : 0;
	if (e >= cell * LTM_COLS - 1)
		conv_e = LTM_COLS;
	else
		conv_e = conv_a + 2 < n ? n - 2 : conv_a;
	skip = scaler_back_first(a, &s->ltm) - y0;

	f->ltm_collect.enable = cpu_to_le16(r->ltm_last >= 0);
	f->ltm_collect.ds_enable = cpu_to_le16(1);
	f->ltm_collect.ds_skip = cpu_to_le16(skip);
	f->ltm_collect.ds_phase_init = cpu_to_le32((s->ltm.step * a) & (ONE - 1));
	f->ltm_collect.ds_phase_step = cpu_to_le32(s->ltm.step);
	f->ltm_collect.ds_q2 = cpu_to_le16(s->ltm.reso);
	f->ltm_collect.ds_input = cpu_to_le16(y1 - y0 - skip);
	f->ltm_collect.first_cell = cpu_to_le16(first);
	f->ltm_collect.first_offset = cpu_to_le16(off);
	f->ltm_collect.clear = cpu_to_le16(r->left_edge);
	f->ltm_collect.conv_first_cell = cpu_to_le16(conv_a);
	f->ltm_collect.conv_last_cell = cpu_to_le16(conv_e);
	f->ltm_collect.x_end = cpu_to_le16(e - a);
}

static void put_pdi_in(struct ipe_fw_1d *f, struct ipe_fw_range *clients,
		       const struct axis *d, const struct scale *s,
		       const struct stripe *r)
{
	int a0 = r->fetch.a, e0 = r->fetch.e, al = s->al_pdi_in;
	int q = max(((half(a0) - 2) / 4) << 1, 0);
	int t = min((half(e0) - 2) / 4 * 2 + 3, d->pdi_in_size - 1);
	int a = down(q, al), e = down(t, al) + al - 1;

	put_range(&clients[IPE_CLIENT_PDI_IN], a, e);
	if (a >= e)
		return;
	put_range(&f->anr.pdi_in, q - a, t - a);
	if (q * 4 <= a0 && r->anr.e <= (t * 4 | 3) && q * 4 <= r->anr.a &&
	    e0 <= (t * 4 | 3))
		put_range(&f->anr.pdi_out, a0 - q * 4, e0 - q * 4);
}

static void put_refinement_in(struct ipe_fw_range *clients, struct result *res,
			      const struct axis *d, const struct scale *s,
			      const struct stripe *r, bool horizontal)
{
	int ke = d->k_erode, kd = d->k_dilate, al = s->al_tfi_in;
	int m = (kd - 1) / 2 + (ke - 1) / 2, last = d->tfi_in_size - 1;
	int a = r->tf.a, e = r->tf.e, u, lo, hi, first, end, odd, x, z;
	struct range v, er, di;

	if (d->zoom) {
		e = min(e, d->zoom_l + d->zoom_b - 1);
		a = max(a, d->zoom_l);
	}
	a -= d->off;
	e -= d->off;
	u = a - 2;
	lo = u / 4 - m;
	hi = (e + 2) / 4;
	res->tfi_left = lo < 1;
	if (lo < 1)
		lo = u >= 0 ? max(u / 4, 0) : 0;
	res->tfi_right = m + hi >= last;
	hi = res->tfi_right ? min(last, hi) : m + hi;

	first = lo < 1 ? 0 : down(lo, al);
	end = min(down(hi, al) + al - 1, last);
	put_range(&clients[IPE_CLIENT_TFI_IN], first, end);
	if (first >= end)
		return;

	v.a = kd ? lo : first;
	v.e = kd ? hi : end;
	res->tfi_in.a = v.a - first;
	res->tfi_in.e = v.e - first;
	res->tfi_in_size = end + 1 - first;
	odd = horizontal ? (v.e + 1 - v.a) % 2 : 0;
	u = v.a;
	v.e += odd;
	er = filter_fwd(v, kd, res->tfi_left, res->tfi_right);
	di = filter_fwd(er, ke, res->tfi_left, res->tfi_right);
	res->tfi_erode.a = er.a - u;
	res->tfi_erode.e = di.e - u;
	res->tfi_dilate.a = di.a - er.a;
	res->tfi_dilate.e = di.e - er.a;

	x = di.a;
	z = di.e - odd;
	if (!kd) {
		x += lo - first;
		z += hi - end;
	}
	res->tfi_up.a = x - di.a;
	res->tfi_up.e = z - di.a;
	res->tfi_up_size = di.e + 1 - di.a;
	if (x * 4 <= a && e <= (z * 4 | 3)) {
		res->tfi_out.a = a - x * 4;
		res->tfi_out.e = e - x * 4;
		res->tfi_out_size = (z * 4 | 3) + 1 - x * 4;
	}
}

static void put_ref_in(struct ipe_fw_1d *f, struct ipe_fw_range *clients,
		       struct result *res, const struct axis *d,
		       const struct scale *s, const struct stripe *r)
{
	int al = s->al_ref, a = max(r->tf.a, 0), e = r->tf.e;
	int q = down(a, al), t = down(e + al, al) - 1, x, y;

	if (t + 1 - q < MIN_FETCH) {
		q = 1 - MIN_FETCH + t;
		q = q > 0 ? down(q, al) : 0;
		if (t + 1 - q < MIN_FETCH)
			t = down(al + MIN_FETCH + q - 1, al) - 1;
	}
	if (d->max_fetch && d->max_fetch <= t - q)
		q = t + 1 - d->max_fetch;
	q = max(q, 0);
	t = min(t, d->in_size - 1);
	put_range(&clients[IPE_CLIENT_REF], q, t);

	x = a - q;
	y = e - q;
	if (d->zoom && r->tf.a < d->zoom_l + d->zoom_b && d->zoom_l <= r->tf.e) {
		x = max(a, d->zoom_l) - q;
		y = min(e, d->zoom_l + d->zoom_b - 1) - q;
	}
	put_range(&f->tf.ref, x, y);
	res->ref_crop = x || y + 1 != t + 1 - q;
}

static void put_scaled(struct ipe_fw_1d *f, struct result *res,
		       const struct axis *d, const struct scale *s,
		       const struct stripe *r)
{
	int first = r->nps.a, len = r->nps.e - r->nps.a + 1, i;

	put_crop(f, res, IPE_CROP_UPSCALER, 0, r->nps.e - r->nps.a, false);
	for (i = 0; i < 2; i++) {
		int pre = i ? IPE_CROP_PRE_DISPLAY_L : IPE_CROP_PRE_VIDEO_L;
		int post = i ? IPE_CROP_DISPLAY_L : IPE_CROP_VIDEO_L;
		struct range v = r->out[OUT_VID + i];

		if (v.a < v.e) {
			struct range l = r->out_l[i], c = r->out_c[i];
			int n = v.e - v.a + 1;

			put_crop(f, res, pre, l.a - first, l.e - first, true);
			put_crop(f, res, pre + 1, c.a - first, c.e - first,
				 true);
			put_scaler(&f->scaler[i][0], &s->luma[i], l, v.a, v.e);
			put_scaler(&f->scaler[i][1], &s->chroma[i], c,
				   half(v.a), half(v.e));
			put_crop(f, res, post, 0, n - 1, true);
			put_crop(f, res, post + 1, 0, half(n) - 1, true);
		} else {
			int j;

			/* Nothing to write in this stripe, let all pass */
			put_crop(f, res, pre, 0, len - 1, true);
			put_crop(f, res, pre + 1, 0, len - 1, true);
			for (j = 0; j < 2; j++) {
				f->scaler[i][j].phase_step = cpu_to_le32(ONE);
				f->scaler[i][j].input = cpu_to_le16(len);
				f->scaler[i][j].output = cpu_to_le16(len);
				f->scaler[i][j].interp_reso = cpu_to_le16(3);
			}
			put_crop(f, res, post, 0, half(len) * 2 - 1, true);
			put_crop(f, res, post + 1, 0, half(len) - 1, true);
		}
	}
}

static void put_direction(struct ipe_fw_1d *f, struct ipe_fw_range *clients,
			  struct result *res, const struct axis *d,
			  const struct scale *s, const struct stripe *r,
			  const struct pass_info *info, bool horizontal)
{
	int zoom_l = d->zoom ? d->zoom_l : 0, zoom_b = d->zoom ? d->zoom_b : 0;
	/* The chroma ranges of the vertical direction count lines of chroma */
	int sub = horizontal ? 1 : 2;
	bool overlap = !d->zoom || (r->tf.a < zoom_l + zoom_b &&
				    zoom_l <= r->tf.e);
	int nt = r->behind_tf.a, a, e;
	const u32 *lnr = info->lnr + (horizontal ? 0 : 2);
	const u32 *tf_lnr = info->tf_lnr + (horizontal ? 0 : 2);
	bool en;

	memset(res, 0, sizeof(*res));

	put_range(&clients[IPE_CLIENT_FETCH], r->fetch.a, r->fetch.e);
	put_range(&clients[IPE_CLIENT_DISPLAY], r->out[OUT_DSP].a,
		  r->out[OUT_DSP].e);
	put_range(&clients[IPE_CLIENT_VIDEO], r->out[OUT_VID].a,
		  r->out[OUT_VID].e);
	put_range(&clients[IPE_CLIENT_DS4], r->out[OUT_DS4].a,
		  r->out[OUT_DS4].e);
	put_range(&clients[IPE_CLIENT_REF_OUT], r->out[OUT_FULL].a,
		  r->out[OUT_FULL].e);
	put_range(&clients[IPE_CLIENT_TFI_OUT], r->out[OUT_TFI].a,
		  r->out[OUT_TFI].e);
	put_range(&clients[IPE_CLIENT_PDI_OUT], r->out[OUT_PDI].a,
		  r->out[OUT_PDI].e);

	/* Noise reduction */
	f->anr.cnr_offset = cpu_to_le16(r->ref_a);
	f->anr.lnr_start = cpu_to_le16(r->fetch.a);
	a = r->fetch.a + (horizontal && !r->left_edge ? 6 : 0);
	f->anr.cylpf_lg_start =
		cpu_to_le32(lnr[0] + (u32)(((s64)a * (s32)lnr[1]) >> 1));
	if (d->pdi_in)
		put_pdi_in(f, clients, d, s, r);
	if (r->out[OUT_PDI].a < r->out[OUT_PDI].e) {
		res->pdi_pack.a = r->out[OUT_PDI].a - r->tf.a + d->off;
		res->pdi_pack.e = r->out[OUT_PDI].e - r->tf.a + d->off;
	}

	/* Temporal filter */
	if (r->out[OUT_TFI].a < r->out[OUT_TFI].e)
		put_range(&f->tf.indications,
			  r->out[OUT_TFI].a - (r->ref.a - zoom_l),
			  r->out[OUT_TFI].e - (r->ref.a - zoom_l));
	if (d->tfi_in && overlap && d->stage < IPE_STAGE_DS64)
		put_refinement_in(clients, res, d, s, r, horizontal);
	if (d->ref_fmt)
		put_ref_in(f, clients, res, d, s, r);
	a = r->tf.a;
	e = r->tf.e;
	if (r->in_zoom && d->zoom) {
		a = max(zoom_l, a);
		e = min(e, zoom_l + zoom_b - 1);
		res->input_crop = a != r->tf.a || e != r->tf.e;
	}
	put_range(&f->tf.input, a - r->tf.a, e - r->tf.a);
	res->tf_lnr = tf_lnr[1] * r->ref.a + tf_lnr[0];

	if (d->fmt[OUT_FULL] && r->out[OUT_FULL].a < r->out[OUT_FULL].e) {
		a = r->out[OUT_FULL].a - nt + d->off;
		e = r->out[OUT_FULL].e - nt + d->off;
		en = e > 0 && d->stage == IPE_STAGE_FULL;
		put_crop(f, res, IPE_CROP_REF_L, a, e, en);
		put_crop(f, res, IPE_CROP_REF_C, a / sub, e / sub, en);
	}
	if (d->fmt[OUT_DS4]) {
		a = r->d4_in.a - nt + d->off;
		e = r->d4_in.e - nt + d->off;
		en = e > 0;
		put_crop(f, res, IPE_CROP_PRE_DS4_L, a, e, en);
		put_crop(f, res, IPE_CROP_PRE_DS4_C, a / sub, e / sub,
			 en && horizontal);
		if (r->out[OUT_DS4].a < r->out[OUT_DS4].e) {
			a = r->out[OUT_DS4].a - r->d4_out.a;
			e = r->out[OUT_DS4].e - r->d4_out.a;
			en = e > 0;
			put_crop(f, res, IPE_CROP_DS4_L, a, e, en);
			put_crop(f, res, IPE_CROP_DS4_C, a / sub, e / sub, en);
		}
	}

	if (!scaled_outputs(d) && !d->fmt[OUT_LTM])
		return;

	/* Chroma in full size and all behind it */
	en = nt < r->behind_tf.e;
	put_crop(f, res, IPE_CROP_CHROMA_UP_L, r->luma_cl.a - nt,
		 r->luma_cl.e - nt, en);
	a = r->chroma_cl.a - r->chroma_in.a;
	e = r->chroma_cl.e - r->chroma_in.a;
	if (horizontal) {
		a = a * 2;
		e = e * 2 | 1;
	}
	put_crop(f, res, IPE_CROP_CHROMA_UP_C, a, e, en);
	f->chroma_up.enable = cpu_to_le16(1);
	f->chroma_up.output = cpu_to_le16(r->luma_cl.e - r->luma_cl.a);
	f->chroma_up.rounding = cpu_to_le16(horizontal ? 1 : 2);
	if (d->cosited) {
		a = d->even ? 0 : -1;
		e = d->even ? 0 : ONE / 2;
	} else {
		a = -1;
		e = ONE / 4 * 3;
	}
	f->chroma_up.index_offset = cpu_to_le16(r->left_edge ? a : 1);
	f->chroma_up.phase = cpu_to_le32(e);

	if (d->fmt[OUT_LTM]) {
		put_ltm_collect(f, d, s, r);
		return;
	}
	res->asf_offset = r->asf_a;
	res->asf_center = r->asf_a - (d->in_size >> 1);
	put_scaled(f, res, d, s, r);
}

/* Value of a random generator n steps after the seed */
static u32 prng_skip(u32 seed, u32 step, unsigned int n)
{
	for (; n; n >>= 1) {
		if (n & 1)
			seed *= step;
		step *= step;
	}
	return seed;
}

static u32 noise_seed(u32 seed, int x, int y)
{
	return prng_skip(prng_skip(seed, PRNG_LINE, y >> 1), PRNG_STEP, x >> 1) &
		((1U << 30) - 1);
}

static void put_radius(struct ipe_fw_stripe *f, int w, int h)
{
	u32 v = (u32)(w >> 1) * (w >> 1) + (u32)(h >> 1) * (h >> 1);
	int shift = 0;
	u32 u;

	if (v <= 0xfffffff && v >> 13)
		shift = min(fls(v) - 13, 15);
	u = v >> shift;
	f->asf_radius_shift = cpu_to_le16(shift);
	f->asf_radius_scale = cpu_to_le16(u < 0x810 ? 0x7f : 0x3ffc0 / u);
}

static u32 put_stripe(struct ipe_fw_stripe *f, const struct axis *x,
		      const struct axis *y, const struct pass_info *info,
		      const struct scale *s, const struct stripe *r,
		      const struct stripe *sv, const struct ipe_fw_pass *pass,
		      const struct result *v, bool last)
{
	struct result h;
	u32 px;
	int i;

	memset(f, 0, sizeof(*f));
	put_direction(&f->h, f->range, &h, x, s, r, info, true);
	put_ltm_apply(&f->h, r->has_luma_cl ? r->luma_cl.a : 0, x->in_size,
		      true);

	f->left_edge = r->left_edge;
	f->right_edge = r->right_edge;
	f->tfi_left_edge = h.tfi_left;
	f->tfi_right_edge = h.tfi_right;

	f->anr_x = f->h.anr;
	f->anr_y = pass->v.anr;
	f->anr_dither_seed =
		cpu_to_le32(noise_seed(info->anr_seed,
				       r->fetch.a + (last ? 0 : 6), y->off));
	f->anr_lg_y_ext_start =
		cpu_to_le32(info->lnr[4] +
			    (u32)(((s64)sv->fetch.a * (s32)info->lnr[5]) >> 1));
	f->pdi_pack_phase = cpu_to_le16(half(r->out[OUT_PDI].a) % 5);
	put_range(&f->pdi_pack, h.pdi_pack.a, h.pdi_pack.e);
	f->pdi_fetch = cpu_to_le32(!!x->pdi_in);

	f->tfi_fetch = cpu_to_le32(!!x->tfi_in);
	f->use_indications = cpu_to_le32(x->tfi_in && r->in_zoom);
	f->tr_enable = cpu_to_le16(!!r->num_blocks);
	f->tr_first = cpu_to_le16(1);
	f->tr_num = cpu_to_le16(1);
	f->tr_block = cpu_to_le16(-1);
	if (r->num_blocks) {
		f->tr_first = cpu_to_le16(x->zoom_l + x->block_off +
					   r->first_block * x->block_size -
					   r->ref.a);
		f->tr_num = cpu_to_le16(r->num_blocks);
		f->tr_block = cpu_to_le16(r->first_block);
	}
	f->tf_seed = cpu_to_le32(info->tf_dither ?
				 noise_seed(info->tf_seed, r->tf.a, y->off) : 1);
	f->tf_lnr_h = cpu_to_le32(h.tf_lnr);
	f->tf_lnr_v = cpu_to_le32(v->tf_lnr);
	f->tf_input_crop = cpu_to_le32(h.input_crop || v->input_crop);
	f->tf_ref_crop = cpu_to_le32(h.ref_crop || v->ref_crop);
	f->tf_indications_crop = cpu_to_le32(!!f->h.tf.indications.last);
	f->erode_crop_left = cpu_to_le32(h.tfi_in.a > 0);
	f->erode_crop_right = cpu_to_le32(h.tfi_in_size - h.tfi_in.e > 1);
	f->ind_up_left = cpu_to_le16(h.tfi_out.a);
	f->ind_up_right = cpu_to_le16(h.tfi_out_size - 1 - h.tfi_out.e);
	f->ind_up_top = cpu_to_le16(v->tfi_out.a);
	f->ind_up_bottom = cpu_to_le16(v->tfi_out_size - 1 - v->tfi_out.e);
	f->ind_up_crop_left = cpu_to_le32(h.tfi_up.a > 0);
	f->ind_up_crop_right = cpu_to_le32(h.tfi_up.e < h.tfi_up_size - 1);
	put_range(&f->erode_v, v->tfi_erode.a, v->tfi_erode.e);
	put_range(&f->dilate_v, v->tfi_dilate.a, v->tfi_dilate.e);
	f->tf_ref_in_roi = cpu_to_le32(r->in_zoom);

	if (info->grain)
		f->grain_seed =
			cpu_to_le32(prng_skip(info->grain_seed, info->grain_mult,
					      r->nps.a) &
				    ((1U << 28) - 1));

	f->asf_offset_h = cpu_to_le16(h.asf_offset);
	f->asf_offset_v = cpu_to_le16(v->asf_offset);
	put_radius(f, x->in_size, y->in_size);
	f->asf_radius_init = cpu_to_le32(h.asf_center * h.asf_center +
					 v->asf_center * v->asf_center);
	f->asf_center_h = cpu_to_le16(h.asf_center);
	f->asf_center_v = cpu_to_le16(v->asf_center);

	px = (sv->fetch.e + 1 - sv->fetch.a) * (r->fetch.e + 1 - r->fetch.a);
	px = max(px, (u32)((sv->has_nps ? sv->nps.e + 1 - sv->nps.a : 1) *
			   (r->has_nps ? r->nps.e + 1 - r->nps.a : 1)));
	f->qos_pixels = cpu_to_le32(px);
	f->ltm_collect_shift = cpu_to_le32(x->ltm_shift);
	f->tf_window_start = cpu_to_le16(r->ref.a);

	for (i = 0; i < IPE_CROP_UPSCALER; i++)
		f->crop_enable[i] = i >= IPE_CROP_PRE_VIDEO_L ?
			h.crop[i] && v->crop[i] : h.crop[i] || v->crop[i];
	return px;
}

static void put_pass(struct ipe_fw_pass *f, const struct axis *x,
		     const struct axis *y, const struct pass_info *info,
		     const struct scale *s, const struct stripe *sv,
		     struct result *v, int num)
{
	int i;

	put_direction(&f->v, f->lines, v, y, s, sv, info, false);
	put_ltm_apply(&f->v, sv->luma_cl.a, y->in_size, false);

	f->zoom[0].x = cpu_to_le16(x->off);
	f->zoom[0].y = cpu_to_le16(y->off);
	f->zoom[0].width = cpu_to_le16(x->size);
	f->zoom[0].height = cpu_to_le16(y->size);
	for (i = 1; i < 3; i++) {
		if (i == 1 || x->zoom) {
			f->zoom[i].x = cpu_to_le16(x->win_l);
			f->zoom[i].y = cpu_to_le16(y->win_l);
			f->zoom[i].width = cpu_to_le16(x->win_b);
			f->zoom[i].height = cpu_to_le16(y->win_b);
		} else if (x->stage == IPE_STAGE_DS4) {
			f->zoom[i].width = cpu_to_le16(2);
			f->zoom[i].height = cpu_to_le16(2);
		} else if (x->stage != IPE_STAGE_FULL) {
			f->zoom[i].width = cpu_to_le16(x->in_size);
			f->zoom[i].height = cpu_to_le16(y->in_size);
		}
	}
	for (i = 0; i < 3; i++)
		f->zoom[i].enable = cpu_to_le16(x->zoom);

	f->ltm_collect = cpu_to_le16(!!x->fmt[OUT_LTM]);
	f->ltm_apply = cpu_to_le16(info->ltm_apply);
	f->tf_window_start = cpu_to_le16(sv->ref.a);
	f->num_stripes = cpu_to_le16(num);
}

/* -----------------------------------------------------------------------------
 * Setup of the passes
 */

static int image_format(const struct ipe_fw_config_io *io, enum ipe_image i)
{
	return le32_to_cpu(io->images[i].format);
}

static int image_width(const struct ipe_fw_config_io *io, enum ipe_image i)
{
	return image_format(io, i) ? le32_to_cpu(io->images[i].width) : 0;
}

/*
 * With a reduced image as the input and only the next two sizes as the output,
 * the second pass reduces the result of the first one.
 */
static bool is_reduction(const struct ipe_fw_config_io *io)
{
	int i;

	for (i = 0; i < IPE_NUM_IMAGES; i++) {
		bool used = i == IPE_IN_FULL || i == IPE_OUT_REF_DS4 ||
			    i == IPE_OUT_REF_DS16;

		if (image_format(io, i) != (used ? IPE_FMT_PD10 : 0))
			return false;
	}
	return true;
}

/* Largest part of the input with the aspect ratio of each output */
static int crop_outputs(int w, int h, const int size[2][2], int crop[2][4],
			int zoom[4])
{
	int l = w, t = h, cw = 0, ch = 0, i;

	for (i = 0; i < 2; i++) {
		int ow = size[i][0], oh = size[i][1];
		s64 need_h, need_w;
		int *c = crop[i];

		memset(c, 0, sizeof(crop[i]));
		if (!ow)
			continue;
		need_h = div64_s64(((s64)w << 16) * oh, ow);
		need_w = div64_s64(((s64)h << 16) * ow, oh);
		c[2] = w;
		c[3] = h;
		if ((s64)h << 16 >= need_h)
			c[3] = (need_h + 0xffff) >> 16;
		else
			c[2] = (need_w + 0xffff) >> 16;
		c[0] = (w - c[2]) >> 1;
		c[1] = (h - c[3]) >> 1;
		if (ow > c[2] || oh > c[3])
			return -EINVAL;
		l = min(l, c[0]);
		t = min(t, c[1]);
		cw = max(cw, c[2]);
		ch = max(ch, c[3]);
	}
	if (!cw || (cw >= w && ch >= h))
		return 0;

	zoom[0] = l & ~7;
	zoom[1] = t & ~7;
	zoom[2] = min((l + cw + 7) & ~7, w) - zoom[0];
	zoom[3] = min((t + ch + 7) & ~7, h) - zoom[1];
	return 1;
}

static int asf_taps(const struct ipe_fw_asf *asf)
{
	int taps = 1;

	if (!asf->enable)
		return 0;
	if (asf->contrast)
		taps = TAPS_ASF_CON;
	else if (asf->layer2)
		taps = TAPS_ASF_2;
	else if (asf->layer1)
		taps = TAPS_ASF_1;
	if (asf->edge_align)
		return taps + TAPS_ASF_ALIGN;
	return taps == 1 ? 0 : taps;
}

static void setup_info(struct pass_info *info, const struct ipe_fw_settings *iq,
		       int i)
{
	const struct ipe_fw_anr *anr = &iq->anr[i];
	const struct ipe_fw_tf *tf = &iq->tf[i];

	memset(info, 0, sizeof(*info));
	info->ltm_apply = i == IPE_STAGE_FULL && iq->ltm.enable;
	if (anr->enable) {
		info->anr_seed = le32_to_cpu(anr->dither_seed);
		info->lnr[0] = le32_to_cpu(anr->lnr_x_start);
		info->lnr[1] = le32_to_cpu(anr->lnr_x_inc);
		info->lnr[2] = le32_to_cpu(anr->lnr_y_start);
		info->lnr[3] = le32_to_cpu(anr->lnr_y_inc);
		info->lnr[4] = le32_to_cpu(anr->lnr_y_ext_start);
		info->lnr[5] = le32_to_cpu(anr->lnr_y_ext_inc);
	}
	if (tf->enable) {
		info->tf_lnr[0] = le32_to_cpu(tf->lnr_start_h);
		info->tf_lnr[1] = le32_to_cpu(tf->lnr_scale_h);
		info->tf_lnr[2] = le32_to_cpu(tf->lnr_start_v);
		info->tf_lnr[3] = le32_to_cpu(tf->lnr_scale_v);
		info->tf_seed = le32_to_cpu(tf->seed);
		info->tf_dither = tf->dither_y || tf->dither_cb || tf->dither_cr;
	}
	if (iq->grain.enable) {
		info->grain = true;
		info->grain_seed = le32_to_cpu(iq->grain.seed);
		info->grain_mult = le32_to_cpu(iq->grain.multiplier);
	}
}

struct frame {
	const struct ipe_fw_config_io *io;
	const struct ipe_fw_settings *iq;
	/* Size of the stages, width and height */
	int size[2][IPE_NUM_STAGES];
	int fetch_fmt[IPE_NUM_STAGES];
	bool active[IPE_NUM_STAGES];
	int out_size[2][2];
	int crop[2][4];
	int zoom[4];
	bool zoomed;
	bool large;
	/* Reduce the image twice, and nothing else */
	bool reduce;
};

/* The first block unpacks these formats, all others read them as they are */
static int unpacked(const struct frame *f, int fmt)
{
	int in = image_format(f->io, IPE_IN_FULL);

	if (!fmt)
		return 0;
	if (!f->zoomed && in != IPE_FMT_UBWC_TP10 && in != IPE_FMT_UBWC_NV12_4R &&
	    in != IPE_FMT_UBWC_P010 && fmt >= IPE_FMT_TP10 && fmt <= IPE_FMT_NV12)
		return fmt;
	return IPE_FMT_INTERNAL;
}

/*
 * Divide a stage into blocks whose motion is checked. The settings give the
 * numbers of blocks, the sizes follow from them.
 */
static void divide(int width, int height, int num_x, int num_y,
		   struct ipe_blocks *b)
{
	int w = width - 2, h = height - 4;

	memset(b, 0, sizeof(*b));
	if (w < BLOCK_MIN_W || h < BLOCK_MIN_H)
		return;

	b->num_x = max(min(num_x, w / BLOCK_MIN_W), w / BLOCK_MAX_W);
	b->num_y = max(min(num_y, h / BLOCK_MIN_H), h / BLOCK_MAX_H);
	if (b->num_x == 2)
		b->num_y = min(b->num_y, 4);
	b->width = min(w / b->num_x, BLOCK_MAX_W);
	b->height = min(h / b->num_y & ~1, BLOCK_MAX_H);
	b->x = (width - b->num_x * b->width) >> 1;
	b->y = ((height - b->num_y * b->height) >> 1) & ~1;
}

static void setup_blocks(const struct frame *f, struct axis *d, int i, int dir)
{
	const struct ipe_fw_refinement *tr = &f->iq->refinement[i - 1];
	bool zoomed = f->zoomed && i == IPE_STAGE_DS4;
	int width = zoomed ? f->zoom[2] : f->size[0][0];
	int height = zoomed ? f->zoom[3] : f->size[1][0];
	int round = BIT(2 * i - 1);
	struct ipe_blocks b;

	if (!tr->enable)
		return;
	divide((width + round) >> 2 * i, (height + round) >> 2 * i,
	       le32_to_cpu(tr->num_x), le32_to_cpu(tr->num_y), &b);
	d->block_off = dir ? b.y : b.x;
	d->num_blocks = dir ? b.num_y : b.num_x;
	d->block_size = dir ? b.height : b.width;
}

static void put_refinement(struct ipe_fw_stripes *out, int i,
			   const struct ipe_fw_refinement *tr,
			   const struct axis *x, const struct axis *y)
{
	struct ipe_fw_refinement r = {
		.enable = cpu_to_le32(1),
		.threshold = tr->threshold,
		.dead_zone = tr->dead_zone,
		.x = cpu_to_le32(x->block_off),
		.num_x = cpu_to_le32(x->num_blocks),
		.size_x = cpu_to_le32(x->block_size),
		.y = cpu_to_le32(y->block_off),
		.num_y = cpu_to_le32(y->num_blocks),
		.size_y = cpu_to_le32(y->block_size),
	};

	if (!x->num_blocks)
		return;
	out->refinement_enable = 1;
	out->refinement[i] = r;
}

static void setup_axis(const struct frame *f, struct axis *d, int i, int dir)
{
	const struct ipe_fw_settings *iq = f->iq;
	const struct ipe_fw_config_io *io = f->io;
	const struct ipe_fw_anr *anr = &iq->anr[i];
	const struct ipe_fw_tf *tf = &iq->tf[i];
	const int *size = f->size[dir];
	bool below = i < IPE_STAGE_DS64 && f->active[i + 1];
	bool tfi = tf->enable && !(le32_to_cpu(tf->disable_ind_out) &
				   le32_to_cpu(tf->disable_ind_use) & 1);
	bool ltm = iq->ltm.enable;
	int cac = iq->cac_enable && (iq->cac_second || iq->cac_noise) ?
		TAPS_CAC : 0;
	int j;

	memset(d, 0, sizeof(*d));
	d->stage = i;
	d->max_fetch = dir ? MAX_HEIGHT : MAX_WIDTH;
	d->in_fmt = unpacked(f, f->fetch_fmt[i]);
	d->in_size = size[i];
	d->size = size[i];
	d->zoom_b = size[i];
	d->win_b = size[i];
	if (f->zoomed && i <= IPE_STAGE_DS4) {
		int l = f->zoom[dir], b = f->zoom[2 + dir];

		if (i == IPE_STAGE_DS4) {
			b = min(((l + b - 1) | 7) >> 2, size[i] - 1);
			l >>= 2;
			b = b + 1 - l;
		} else {
			d->off = l;
			d->size = b;
		}
		d->zoom = true;
		d->zoom_l = l;
		d->zoom_b = b;
		d->win_l = l;
		d->win_b = b;
	}

	if (tf->enable)
		d->ref_fmt = unpacked(f, image_format(io, IPE_IN_REF_FULL + i));
	if (below) {
		d->pdi_in = IPE_FMT_PDI10;
		d->pdi_in_size = size[i + 1];
		if (tfi) {
			d->tfi_in = IPE_FMT_INDICATIONS;
			d->tfi_in_size = i ? size[i + 1] : next_stage(d->size);
		}
	}
	if (i) {
		d->fmt[OUT_PDI] = IPE_FMT_PDI10;
		if (tfi)
			d->fmt[OUT_TFI] = IPE_FMT_INDICATIONS;
	}
	if (tf->enable) {
		d->k_tf = TAPS_TF;
		d->k_erode = tf->dilate ? TAPS_MORPH : 0;
		d->k_dilate = tf->erode ? TAPS_MORPH : 0;
		if (i)
			setup_blocks(f, d, i, dir);
	}
	if (anr->enable) {
		if (!anr->bypass_luma || !anr->bypass_chroma)
			d->k_anr = TAPS_ANR;
		if (!anr->bypass_cylpf)
			d->k_cyl = TAPS_ANR_CYLPF;
		if (!anr->bypass_filter2)
			d->k_f2 = TAPS_ANR_F2;
	}

	if (i == IPE_STAGE_FULL) {
		if (tf->enable)
			d->fmt[OUT_FULL] = image_format(io, IPE_OUT_REF_FULL);
		d->fmt[OUT_DS4] = image_format(io, IPE_OUT_REF_DS4);
		d->fmt[OUT_VID] = image_format(io, IPE_OUT_VIDEO);
		d->fmt[OUT_DSP] = image_format(io, IPE_OUT_DISPLAY);
		for (j = 0; j < 2; j++) {
			if (!d->fmt[OUT_VID + j])
				continue;
			d->out_size[OUT_VID + j] = f->out_size[j][dir];
			d->crop_l[j] = f->crop[j][dir];
			d->crop_b[j] = f->crop[j][2 + dir];
		}
		d->round1[0] = le32_to_cpu(iq->video_scaler.h);
		d->round2[0] = le32_to_cpu(iq->video_scaler.v);
		d->round1[1] = le32_to_cpu(iq->display_scaler.h);
		d->round2[1] = le32_to_cpu(iq->display_scaler.v);
		if (scaled_outputs(d)) {
			d->k_cup = cac;
			d->k_asf = asf_taps(&iq->asf);
			if (ltm && iq->ltm.mask_enable && iq->ltm.apply)
				d->k_mask = TAPS_LTM_MASK;
			d->chroma_up = true;
			d->cosited = !!iq->chroma_cosited;
			d->even = !!iq->chroma_even;
		}
	} else {
		bool collect = ltm && iq->ltm.collect;

		if (f->large && f->active[IPE_STAGE_DS16])
			collect &= i == IPE_STAGE_DS16;
		else
			collect &= i == IPE_STAGE_DS4;

		if (tf->enable && i < IPE_STAGE_DS64)
			d->fmt[OUT_DS4] = image_format(io, IPE_OUT_REF_DS4 + i);
		if (collect) {
			int w = f->size[0][i], h = f->size[1][i];

			d->ltm_shift = w >= LTM_COLS * LTM_CELL &&
				h >= LTM_ROWS * LTM_CELL ? 0 :
				w >= LTM_COLS * LTM_CELL / 2 &&
				h >= LTM_ROWS * LTM_CELL / 2 ? 1 : 2;
			d->fmt[OUT_LTM] = 1;
			d->out_size[OUT_LTM] = ((dir ? LTM_ROWS : LTM_COLS) *
						LTM_CELL) >> d->ltm_shift;
			d->k_cup = cac;
			d->chroma_up = true;
		}
	}
	d->ds4_scale = d->fmt[OUT_DS4];
	/* The full stage can write its result without a reduction as well */
	if (i == IPE_STAGE_FULL &&
	    io->images[IPE_OUT_REF_DS4].height == io->images[IPE_IN_FULL].height)
		d->ds4_scale = false;
	d->out_size[OUT_DS4] = d->ds4_scale ? next_stage(d->size) : d->size;
	d->out_size[OUT_FULL] = d->size;
	d->out_size[OUT_PDI] = d->size;
	d->out_size[OUT_TFI] = d->size;
}

/* Sizes of the stages and of the part of the input that is used */
static int setup_size(struct frame *f, const struct ipe_fw_config_io *io)
{
	int w = le32_to_cpu(io->images[IPE_IN_FULL].width);
	int h = le32_to_cpu(io->images[IPE_IN_FULL].height);
	int i, ret;

	memset(f, 0, sizeof(*f));
	f->io = io;
	f->large = w >= LTM_DS16_W && h >= LTM_DS16_H;
	f->reduce = is_reduction(io);
	w -= le32_to_cpu(io->margin_width);
	h -= le32_to_cpu(io->margin_height);
	if (w < MIN_STAGE_W || h < MIN_STAGE_H || w > MAX_HEIGHT ||
	    h > MAX_HEIGHT)
		return -EINVAL;

	for (i = 0; i < 2; i++) {
		enum ipe_image img = i ? IPE_OUT_DISPLAY : IPE_OUT_VIDEO;

		if (!image_format(io, img))
			continue;
		f->out_size[i][0] = le32_to_cpu(io->images[img].width);
		f->out_size[i][1] = le32_to_cpu(io->images[img].height);
		if (f->out_size[i][0] < 2 || f->out_size[i][1] < 2 ||
		    f->out_size[i][0] > w || f->out_size[i][1] > h)
			return -EINVAL;
	}
	ret = crop_outputs(w, h, f->out_size, f->crop, f->zoom);
	if (ret < 0)
		return ret;
	f->zoomed = ret;

	for (i = 0; i < IPE_NUM_STAGES; i++) {
		f->size[0][i] = w;
		f->size[1][i] = h;
		w = next_stage(w);
		h = next_stage(h);
	}
	return 0;
}

static int setup_frame(struct frame *f, const struct ipe_fw_config_io *io,
		       const struct ipe_fw_settings *iq)
{
	bool collect = iq->ltm.enable && iq->ltm.collect;
	bool used[IPE_NUM_STAGES];
	int i, ret;

	ret = setup_size(f, io);
	if (ret)
		return ret;
	f->iq = iq;

	for (i = 0; i < IPE_NUM_STAGES; i++)
		used[i] = iq->anr[i].enable || iq->tf[i].enable;
	used[IPE_STAGE_FULL] |= f->out_size[0][0] || f->out_size[1][0] ||
		image_format(io, IPE_OUT_REF_FULL) ||
		image_format(io, IPE_OUT_REF_DS4);
	used[IPE_STAGE_DS4] |= (!f->large && collect) ||
		image_format(io, IPE_OUT_REF_DS16);
	used[IPE_STAGE_DS16] |= (f->large && collect) ||
		image_format(io, IPE_OUT_REF_DS64);

	for (i = 0; i < IPE_NUM_STAGES; i++) {
		f->fetch_fmt[i] = used[i] ? image_format(io, IPE_IN_FULL + i) : 0;
		f->active[i] = f->fetch_fmt[i] &&
			(!i || (f->size[0][i] >= MIN_STAGE_W &&
				f->size[1][i] >= MIN_STAGE_H));
	}
	return f->active[IPE_STAGE_FULL] ? 0 : -EINVAL;
}

/* -----------------------------------------------------------------------------
 * Interface
 */

/**
 * ipe_stripe_blocks() - Divide a stage into blocks whose motion is checked
 * @io: Images
 * @stage: Stage, not the full size
 * @num_x: Number of blocks in a line
 * @num_y: Number of blocks in a column
 * @b: Blocks that the hardware can process
 *
 * Return: False if the stage is too small
 */
bool ipe_stripe_blocks(const struct ipe_fw_config_io *io, enum ipe_stage stage,
		       int num_x, int num_y,
		       struct ipe_blocks *b)
{
	int width, height;
	struct frame f;

	if (setup_size(&f, io))
		return false;
	width = f.size[0][stage];
	height = f.size[1][stage];
	if (stage == IPE_STAGE_DS4) {
		if (f.zoomed) {
			width = next_stage(f.zoom[2]);
			height = next_stage(f.zoom[3]);
		}
		num_x = max(num_x, DIV_ROUND_UP(width, BLOCK_MAX_W_DS4));
	}
	divide(width, height, num_x, num_y, b);
	return b->num_x;
}

/* Number of stripes that the buffers must have room for */
unsigned int ipe_stripe_max(const struct ipe_fw_config_io *io)
{
	int w = image_width(io, IPE_IN_FULL);
	unsigned int n = 8;
	int i;

	if (is_reduction(io))
		return n + DIV_ROUND_UP(w, MAX_WIDTH) +
		       DIV_ROUND_UP(next_stage(w), MAX_WIDTH);

	w = max3(w, image_width(io, IPE_OUT_DISPLAY),
		 image_width(io, IPE_OUT_VIDEO));
	n += DIV_ROUND_UP(w, 200);
	for (i = 1; i < IPE_NUM_STAGES; i++)
		n += DIV_ROUND_UP(image_width(io, IPE_IN_FULL + i), 200);
	return n;
}

/*
 * Size of the buffer for the register programs of the firmware. For each frame
 * of a batch there is one program per pass and per stripe, plus one that all
 * frames share. Single frames are a batch of one.
 */
size_t ipe_stripe_programs_size(const struct ipe_fw_config_io *io)
{
	unsigned int programs = le32_to_cpu(io->max_batch) + 1, num = 0;
	int i;

	for (i = 0; i < IPE_NUM_STAGES; i++)
		num += !!image_format(io, IPE_IN_FULL + i);
	return ALIGN(ipe_stripe_max(io) * programs * 6000 +
		     num * (programs * 5000 + 200), 32);
}

static int add_pass(struct ipe_stripe_work *w, const struct frame *f, int i,
		    unsigned int num_cores, struct ipe_fw_stripes *out,
		    unsigned int max_stripes)
{
	unsigned int num = le32_to_cpu(out->num_passes);
	unsigned int total = le16_to_cpu(out->num_stripes);
	struct axis *x = &w->passes[i].x, *y = &w->passes[i].y;
	struct pass_info *info = &w->passes[i].info;
	struct ipe_fw_pass *pass = &out->passes[num];
	struct result v;
	u32 pixels = 0;
	int j, ret;

	setup_axis(f, x, i, 0);
	setup_axis(f, y, i, 1);
	setup_info(info, f->iq, i);
	if (i)
		put_refinement(out, i, &f->iq->refinement[i - 1], x, y);

	ret = layout_pass(w, x, y, num_cores);
	if (ret < 0)
		return ret;
	if (total + ret > max_stripes)
		return -E2BIG;

	put_pass(pass, x, y, info, &w->sy, &w->sv, &v, ret);
	pass->formats = cpu_to_le32((u8 *)pass - (u8 *)out->formats);
	pass->stripes = cpu_to_le32((u8 *)&out->stripes[total] - (u8 *)pass);
	for (j = 0; j < ret; j++) {
		u32 px = put_stripe(&out->stripes[total + j], x, y, info,
				    &w->sx, &w->sh[j], &w->sv, pass, &v,
				    j == ret - 1);

		/* Both cores work at once, but not while LTM collects */
		if (x->fmt[OUT_LTM] || j % num_cores == 0)
			pixels += px;
	}
	out->num_passes = cpu_to_le32(num + 1);
	out->num_stripes = cpu_to_le16(total + ret);
	out->pixels = cpu_to_le32(le32_to_cpu(out->pixels) + pixels);
	return 0;
}

/**
 * ipe_stripe_frame() - Calculate the stripes of a frame
 * @w: Working memory of ipe_stripe_work_size() bytes
 * @io: Images
 * @iq: Settings of the blocks
 * @num_cores: Number of cores that share the frame, 1 or 2
 * @out: Result
 * @max_stripes: Number of stripes that @out has room for
 *
 * Return: 0, or a negative error code if the hardware can't process the frame
 */
int ipe_stripe_frame(struct ipe_stripe_work *w,
		     const struct ipe_fw_config_io *io,
		     const struct ipe_fw_settings *iq, unsigned int num_cores,
		     struct ipe_fw_stripes *out, unsigned int max_stripes)
{
	static const enum ipe_image formats[] = {
		IPE_OUT_VIDEO, IPE_OUT_DISPLAY, IPE_OUT_REF_FULL,
		IPE_OUT_REF_DS4, IPE_OUT_REF_DS16, IPE_OUT_REF_DS64,
		IPE_IN_REF_FULL
	};
	struct frame frame;
	int i, ret;

	ret = setup_frame(&frame, io, iq);
	if (ret)
		return ret;

	memset(out, 0, sizeof(*out));
	for (i = 0; i < IPE_FW_NUM_FORMATS; i++)
		out->formats[i] = cpu_to_le16(image_format(io, formats[i]));
	out->max_stripes = cpu_to_le16(max_stripes);

	for (i = IPE_NUM_STAGES - 1; i >= 0; i--) {
		if (!frame.active[i])
			continue;
		ret = add_pass(w, &frame, i, num_cores, out, max_stripes);
		if (ret)
			return ret;
	}
	if (!frame.reduce)
		return 0;

	for (i = 0; i < 2; i++)
		frame.size[i][IPE_STAGE_FULL] = frame.size[i][IPE_STAGE_DS4];
	return add_pass(w, &frame, IPE_STAGE_FULL, num_cores, out, max_stripes);
}
