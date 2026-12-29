// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 BPS - blocks that the VFE has as well
 *
 * They take the values of the VFE parameters, but the registers are laid out
 * differently. The tables have no second bank, each image brings its own. The
 * values have to be checked before.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/kernel.h>
#include <linux/media-bus-format.h>
#include <linux/minmax.h>
#include <linux/string.h>

#include "../titan-lsc.h"
#include "bps-params-vfe.h"

/* The hardware lists colours as G, B, R */
static const u8 bps_color_order[3] = { 1, 2, 0 };

/* Two values in a register */
#define BPS_LO				GENMASK(15, 0)
#define BPS_HI				GENMASK(31, 16)

static u32 bps_pair(u32 lo, u32 hi)
{
	return FIELD_PREP(BPS_LO, lo) | FIELD_PREP(BPS_HI, hi);
}

#define LIN_LUT_BASE			GENMASK(13, 0)
#define LIN_LUT_SLOPE			GENMASK(27, 14)

/*
 * The slope of the table has one more fractional bit than the one of the
 * parameters, but only 14 bits in total.
 */
void bps_linearization(const struct vfe170_params_linearization *cfg,
		       u32 *regs, u32 *lut)
{
	/* Order of the registers, the table lists the channels as R, Gr, Gb, B */
	static const u8 order[VFE170_NUM_CH] = {
		VFE170_CH_R, VFE170_CH_GR, VFE170_CH_B, VFE170_CH_GB,
	};
	unsigned int c, i;

	for (c = 0; c < VFE170_NUM_CH; c++) {
		const __u16 *knee = cfg->knee[order[c]];

		for (i = 0; i < VFE170_LIN_KNEES; i += 2)
			*regs++ = bps_pair(knee[i], knee[i + 1]);
	}

	for (i = 0; i < VFE170_LIN_SEGMENTS; i++)
		for (c = 0; c < VFE170_NUM_CH; c++)
			*lut++ = FIELD_PREP(LIN_LUT_BASE, cfg->base[c][i]) |
				 FIELD_PREP(LIN_LUT_SLOPE,
					    min(cfg->slope[c][i] * 2,
						FIELD_MAX(LIN_LUT_SLOPE)));
}

#define DEMUX_CFG_PERIOD		GENMASK(2, 0)

void bps_channel_gain(const struct vfe170_params_channel_gain *cfg,
		      u32 mbus_code, u32 *regs)
{
	const __u16 *gain = cfg->gain;
	u32 green_even = gain[VFE170_CH_GR];
	u32 green_odd = gain[VFE170_CH_GB];
	u32 even, odd;

	/* Channel of each pixel of a line, 9: R, a: B, c: G */
	switch (mbus_code) {
	case MEDIA_BUS_FMT_SRGGB8_1X8:
	case MEDIA_BUS_FMT_SRGGB10_1X10:
	case MEDIA_BUS_FMT_SRGGB12_1X12:
		even = 0xc9;
		odd = 0xac;
		break;
	case MEDIA_BUS_FMT_SGRBG8_1X8:
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SGRBG12_1X12:
		even = 0x9c;
		odd = 0xca;
		break;
	case MEDIA_BUS_FMT_SGBRG8_1X8:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	case MEDIA_BUS_FMT_SGBRG12_1X12:
		even = 0xac;
		odd = 0xc9;
		swap(green_even, green_odd);
		break;
	default:
		even = 0xca;
		odd = 0x9c;
		swap(green_even, green_odd);
		break;
	}

	regs[0] = FIELD_PREP(DEMUX_CFG_PERIOD, 1);
	regs[1] = bps_pair(green_even, green_odd);
	regs[2] = bps_pair(gain[VFE170_CH_B], gain[VFE170_CH_R]);
	/* Right half of the image */
	regs[3] = regs[1];
	regs[4] = regs[2];
	regs[5] = even;
	regs[6] = odd;
}

#define LSC_CFG_LAST_COLUMN		GENMASK(3, 0)
#define LSC_CFG_LAST_ROW		GENMASK(7, 4)
#define LSC_SUB_SIZE			GENMASK(10, 0)
#define LSC_SUB_DELTA			GENMASK(28, 12)
#define LSC_LUT_LO			GENMASK(12, 0)
#define LSC_LUT_HI			GENMASK(25, 13)

/* Returns false if the table was made for another image size */
bool bps_lens_shading(const struct vfe170_params_lens_shading *cfg,
		      u32 width, u32 height, u32 *regs, u32 *lut_gr_r,
		      u32 *lut_gb_b, struct bps_lens_shading_setup *setup)
{
	struct titan_lsc_mesh m;
	unsigned int row, col;

	if (!titan_lsc_mesh_init(width, height, &m) ||
	    cfg->cell_width != m.cell_w || cfg->cell_height != m.cell_h)
		return false;

	regs[0] = FIELD_PREP(LSC_CFG_LAST_COLUMN, TITAN_LSC_CELLS_X - 1) |
		  FIELD_PREP(LSC_CFG_LAST_ROW, TITAN_LSC_CELLS_Y - 1);
	regs[1] = bps_pair(m.cell_w - 1, m.cell_h - 1);
	regs[2] = FIELD_PREP(LSC_SUB_SIZE, m.sub_w - 1) |
		  FIELD_PREP(LSC_SUB_DELTA, m.delta_x);
	regs[3] = FIELD_PREP(LSC_SUB_SIZE, m.sub_h - 1) |
		  FIELD_PREP(LSC_SUB_DELTA, m.delta_y);
	regs[4] = bps_pair(m.x, m.y);
	regs[5] = 0;
	regs[6] = m.delta_y * m.y;

	for (row = 0; row < VFE170_LSC_ROWS; row++) {
		for (col = 0; col < VFE170_LSC_COLUMNS; col++) {
			*lut_gr_r++ =
				FIELD_PREP(LSC_LUT_LO,
					   cfg->gain[VFE170_CH_R][row][col]) |
				FIELD_PREP(LSC_LUT_HI,
					   cfg->gain[VFE170_CH_GR][row][col]);
			*lut_gb_b++ =
				FIELD_PREP(LSC_LUT_LO,
					   cfg->gain[VFE170_CH_B][row][col]) |
				FIELD_PREP(LSC_LUT_HI,
					   cfg->gain[VFE170_CH_GB][row][col]);
		}
	}

	setup->num_subblocks = m.subdiv;
	setup->subgrid_width = m.sub_w - 1;
	setup->mesh_grid_bwidth = m.cell_w - 1;
	setup->start_block_index = m.column;
	setup->start_subgrid_index = m.sub_column;
	setup->top_left_coordinate = m.x;
	setup->num_horizontal_mesh_gains = TITAN_LSC_CELLS_X - 1;
	setup->init_block_y = m.row;
	setup->init_subblock_y = m.sub_row;
	setup->init_pixel_y = m.y;

	return true;
}

/* The gains of the BPS have three more fractional bits */
void bps_white_balance(const struct vfe170_params_white_balance *cfg, u32 *regs)
{
	regs[0] = bps_pair(cfg->gain[bps_color_order[0]] << 3,
			   cfg->gain[bps_color_order[1]] << 3);
	regs[1] = cfg->gain[bps_color_order[2]] << 3;
	/* Offsets */
	regs[2] = 0;
	regs[3] = 0;
}

#define DEMOSAIC_CLASSIFIER_LOW		GENMASK(7, 0)
#define DEMOSAIC_INTERP_LOW		GENMASK(9, 0)
#define DEMOSAIC_INTERP_HIGH		GENMASK(27, 16)

/* The same as the VFE uses */
void bps_demosaic(u32 *regs, struct bps_demosaic_setup *setup)
{
	regs[0] = FIELD_PREP(DEMOSAIC_CLASSIFIER_LOW, 0x80);
	regs[1] = FIELD_PREP(DEMOSAIC_INTERP_LOW, 0x66) |
		  FIELD_PREP(DEMOSAIC_INTERP_HIGH, 0x80);

	*setup = (struct bps_demosaic_setup) { .dyn_g_clamp_en = 1 };
}

#define CC_COEFF			GENMASK(11, 0)
#define CC_OFFSET			GENMASK(12, 0)

void bps_color_correction(const struct vfe170_params_color_correction *cfg,
			  u32 *regs)
{
	u32 offset[3];
	unsigned int row, col;

	/* A pair of registers has the same input for all three outputs */
	for (col = 0; col < 3; col++) {
		u32 coeff[3];

		for (row = 0; row < 3; row++)
			coeff[row] = cfg->coeff[bps_color_order[row]]
					       [bps_color_order[col]] & CC_COEFF;
		*regs++ = bps_pair(coeff[0], coeff[1]);
		*regs++ = coeff[2];
	}

	for (row = 0; row < 3; row++)
		offset[row] = cfg->offset[bps_color_order[row]] & CC_OFFSET;
	*regs++ = bps_pair(offset[0], offset[1]);
	*regs++ = offset[2];
	*regs = cfg->shift;
}

#define TONE_LUT_BASE			GENMASK_ULL(17, 0)
#define TONE_LUT_SLOPE			GENMASK_ULL(43, 18)

void bps_tone_mapping(const struct vfe170_params_tone_mapping *cfg, u32 *lut)
{
	unsigned int i;

	for (i = 0; i < VFE170_TONE_SEGMENTS; i++) {
		u64 val = FIELD_PREP(TONE_LUT_BASE, cfg->base[i]) |
			  FIELD_PREP(TONE_LUT_SLOPE,
				     cfg->slope[i] & GENMASK(25, 0));

		*lut++ = lower_32_bits(val);
		*lut++ = upper_32_bits(val);
	}
}

#define GAMMA_LUT_BASE			GENMASK(9, 0)
#define GAMMA_LUT_DELTA			GENMASK(20, 10)

void bps_gamma(const struct vfe170_params_gamma *cfg, u32 *lut[3])
{
	unsigned int c, i;

	for (c = 0; c < 3; c++) {
		const __u16 *in = cfg->lut[bps_color_order[c]];

		for (i = 0; i < BPS_GAMMA_WORDS; i++)
			lut[c][i] = FIELD_PREP(GAMMA_LUT_BASE, in[i]) |
				    FIELD_PREP(GAMMA_LUT_DELTA,
					       (in[i + 1] - in[i]) &
					       FIELD_MAX(GAMMA_LUT_DELTA));
	}
}

#define CST_COEFF			GENMASK(12, 0)

void bps_color_conversion(const struct vfe170_params_color_conversion *cfg,
			  u32 *regs)
{
	unsigned int row;

	for (row = 0; row < 3; row++) {
		const __s16 *coeff = cfg->coeff[row];

		*regs++ = bps_pair(coeff[bps_color_order[0]] & CST_COEFF,
				   coeff[bps_color_order[1]] & CST_COEFF);
		*regs++ = coeff[bps_color_order[2]] & CST_COEFF;
		*regs++ = bps_pair(0, cfg->offset[row]);
		*regs++ = bps_pair(cfg->min[row], cfg->max[row]);
	}
}
