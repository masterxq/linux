// SPDX-License-Identifier: GPL-2.0-only
/*
 * CVSD voice codec as specified for Bluetooth (Core specification, Vol 2, Part B, CVSD CODEC):
 * 64 kHz delta modulation with syllabic companding, h = 1 - 1/32, beta = 1 - 1/1024, J = 4,
 * delta_min = 10, delta_max = 1280, accumulator limited to the 16 bit range.
 *
 * The encoder takes 16 bit linear samples at 8 kHz, interpolates them to 64 kHz and produces one
 * byte (eight bits, the first in the LSB) per input sample. The decoder runs the accumulator over
 * the bits and decimates the result back to 8 kHz. Both rate conversions use the same 128 tap
 * low pass (Kaiser window, cut-off 3.7 kHz at 64 kHz), as an 8 phase interpolator and as a
 * decimator.
 */

#include <linux/bits.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/types.h>

#include "btmtkstp.h"

#define CVSD_Q		10			/* fraction bits of accumulator and step */
#define CVSD_DMIN	(10 << CVSD_Q)
#define CVSD_DMAX	(1280 << CVSD_Q)
#define CVSD_YMAX	(32767 << CVSD_Q)
#define CVSD_YMIN	(-32768 * (1 << CVSD_Q))
#define CVSD_RUN_MASK	0xf			/* J = 4 equal bits raise the step */

/* low pass, sum 8 * 32768: each of the 8 interpolator phases has unity gain */
static const s16 btmtkstp_cvsd_lp[BTMTKSTP_CVSD_TAPS] = {
	    -7,     -7,     -5,      0,     10,     22,     37,     50,
	    59,     59,     47,     22,    -17,    -66,   -121,   -171,
	  -207,   -218,   -195,   -133,    -32,    101,    251,    397,
	   514,    576,    561,    454,    253,    -30,   -366,   -715,
	 -1023,  -1235,  -1300,  -1180,   -859,   -349,    307,   1036,
	  1742,   2315,   2647,   2644,   2246,   1441,    273,  -1156,
	 -2689,  -4123,  -5233,  -5794,  -5607,  -4528,  -2485,    500,
	  4308,   8729,  13475,  18204,  22554,  26177,  28777,  30134,
	 30134,  28777,  26177,  22554,  18204,  13475,   8729,   4308,
	   500,  -2485,  -4528,  -5607,  -5794,  -5233,  -4123,  -2689,
	 -1156,    273,   1441,   2246,   2644,   2647,   2315,   1742,
	  1036,    307,   -349,   -859,  -1180,  -1300,  -1235,  -1023,
	  -715,   -366,    -30,    253,    454,    561,    576,    514,
	   397,    251,    101,    -32,   -133,   -195,   -218,   -207,
	  -171,   -121,    -66,    -17,     22,     47,     59,     59,
	    50,     37,     22,     10,      0,     -5,     -7,     -7,
};

/* one bit through the step adaptation and the leaky accumulator; returns the new estimate */
static s32 btmtkstp_cvsd_bit(struct btmtkstp_cvsd_state *s, unsigned int bit)
{
	s32 y;

	s->run = ((s->run << 1) | bit) & CVSD_RUN_MASK;
	if (s->run == 0 || s->run == CVSD_RUN_MASK)
		s->step = min(s->step + CVSD_DMIN, CVSD_DMAX);
	else
		s->step = max(s->step - (s->step >> 10), CVSD_DMIN);

	y = bit ? s->acc + s->step : s->acc - s->step;
	y = clamp(y, CVSD_YMIN, CVSD_YMAX);
	s->acc = y - (y >> 5);
	return s->acc;
}

static void btmtkstp_cvsd_state_init(struct btmtkstp_cvsd_state *s)
{
	s->acc = 0;
	s->step = CVSD_DMIN;
	s->run = 0;
}

void btmtkstp_cvsd_enc_init(struct btmtkstp_cvsd_enc *e)
{
	btmtkstp_cvsd_state_init(&e->st);
	memset(e->x, 0, sizeof(e->x));
	e->pos = 0;
}

void btmtkstp_cvsd_dec_init(struct btmtkstp_cvsd_dec *d)
{
	btmtkstp_cvsd_state_init(&d->st);
	memset(d->y, 0, sizeof(d->y));
	d->pos = 0;
}

/* n samples (8 kHz) -> n bytes of CVSD bits */
void btmtkstp_cvsd_encode(struct btmtkstp_cvsd_enc *e, const s16 *in, unsigned int n, u8 *out)
{
	unsigned int i, p, k;

	for (i = 0; i < n; i++) {
		u8 byte = 0;

		e->x[e->pos] = in[i];
		for (p = 0; p < 8; p++) {
			s64 acc = 0;
			s32 v;

			for (k = 0; k < BTMTKSTP_CVSD_TAPS / 8; k++)
				acc += (s32)btmtkstp_cvsd_lp[p + 8 * k] *
				       e->x[(e->pos - k) & (BTMTKSTP_CVSD_TAPS / 8 - 1)];
			v = clamp_t(s64, acc >> 15, -65536, 65535);
			if (v * (1 << CVSD_Q) >= e->st.acc) {
				byte |= BIT(p);
				btmtkstp_cvsd_bit(&e->st, 1);
			} else {
				btmtkstp_cvsd_bit(&e->st, 0);
			}
		}
		out[i] = byte;
		e->pos = (e->pos + 1) & (BTMTKSTP_CVSD_TAPS / 8 - 1);
	}
}

/* n bytes of CVSD bits -> n samples (8 kHz) */
void btmtkstp_cvsd_decode(struct btmtkstp_cvsd_dec *d, const u8 *in, unsigned int n, s16 *out)
{
	unsigned int i, p, j;

	for (i = 0; i < n; i++) {
		s64 acc = 0;

		for (p = 0; p < 8; p++) {
			d->y[d->pos] = btmtkstp_cvsd_bit(&d->st, (in[i] >> p) & 1) >> CVSD_Q;
			d->pos = (d->pos + 1) & (BTMTKSTP_CVSD_TAPS - 1);
		}
		/* d->pos now indexes the oldest sample: tap j weighs the j-th newest */
		for (j = 0; j < BTMTKSTP_CVSD_TAPS; j++)
			acc += (s32)btmtkstp_cvsd_lp[j] *
			       d->y[(d->pos - 1 - j) & (BTMTKSTP_CVSD_TAPS - 1)];
		out[i] = clamp_t(s64, acc >> 18, S16_MIN, S16_MAX);
	}
}
