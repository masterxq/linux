// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-170.c
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module v170
 *
 * Copyright (C) 2020-2021 Linaro Ltd.
 */

#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>

#include "camss.h"
#include "camss-vfe.h"

#define VFE_GLOBAL_RESET_CMD			(0x018)
#define		GLOBAL_RESET_CMD_CORE		BIT(0)
#define		GLOBAL_RESET_CMD_CAMIF		BIT(1)
#define		GLOBAL_RESET_CMD_BUS		BIT(2)
#define		GLOBAL_RESET_CMD_BUS_BDG	BIT(3)
#define		GLOBAL_RESET_CMD_REGISTER	BIT(4)
#define		GLOBAL_RESET_CMD_PM		BIT(5)
#define		GLOBAL_RESET_CMD_BUS_MISR	BIT(6)
#define		GLOBAL_RESET_CMD_TESTGEN	BIT(7)
#define		GLOBAL_RESET_CMD_DSP		BIT(8)
#define		GLOBAL_RESET_CMD_IDLE_CGC	BIT(9)
#define		GLOBAL_RESET_CMD_RDI0		BIT(10)
#define		GLOBAL_RESET_CMD_RDI1		BIT(11)
#define		GLOBAL_RESET_CMD_RDI2		BIT(12)
#define		GLOBAL_RESET_CMD_RDI3		BIT(13)
#define		GLOBAL_RESET_CMD_VFE_DOMAIN	BIT(30)
#define		GLOBAL_RESET_CMD_RESET_BYPASS	BIT(31)

#define VFE_MODULE_LENS_CGC_OVERRIDE		(0x02c)
#define VFE_MODULE_STATS_CGC_OVERRIDE		(0x030)
#define VFE_MODULE_COLOR_CGC_OVERRIDE		(0x034)
#define VFE_MODULE_ZOOM_CGC_OVERRIDE		(0x038)
#define VFE_MODULE_BUS_CGC_OVERRIDE		(0x03c)

#define VFE_MODULE_LENS_EN			(0x040)
#define		LENS_EN_BLACK			BIT(1)
#define		LENS_EN_DEMUX			BIT(2)
#define		LENS_EN_ROLLOFF			BIT(8)
#define		LENS_EN_DEMOSAIC		BIT(10)
#define		LENS_EN_BLACK_LEVEL		BIT(11)
#define		LENS_EN_BASE			(LENS_EN_BLACK | LENS_EN_DEMUX | \
						 LENS_EN_DEMOSAIC | LENS_EN_BLACK_LEVEL)
#define VFE_MODULE_STATS_EN			(0x044)
#define VFE_MODULE_COLOR_EN			(0x048)
#define		COLOR_EN_COLOR_CORRECT		BIT(1)
#define		COLOR_EN_RGB_LUT		BIT(3)
#define VFE_MODULE_ZOOM_EN			(0x04c)
#define		ZOOM_EN_CST			BIT(0)
#define		ZOOM_EN_SCALE_VID		BIT(3)
#define		ZOOM_EN_CROP_VID		BIT(4)

#define VFE_CORE_CFG				(0x050)
#define		CFG_PIXEL_PATTERN_RGRGRG	(0x0)
#define		CFG_PIXEL_PATTERN_GRGRGR	(0x1)
#define		CFG_PIXEL_PATTERN_BGBGBG	(0x2)
#define		CFG_PIXEL_PATTERN_GBGBGB	(0x3)
#define		CFG_PIXEL_PATTERN_YCBYCR	(0x4)
#define		CFG_PIXEL_PATTERN_YCRYCB	(0x5)
#define		CFG_PIXEL_PATTERN_CBYCRY	(0x6)
#define		CFG_PIXEL_PATTERN_CRYCBY	(0x7)
#define		CFG_COMPOSITE_REG_UPDATE_EN	BIT(4)

#define VFE_IRQ_CMD				(0x058)
#define		CMD_GLOBAL_CLEAR		BIT(0)

#define VFE_IRQ_MASK_0					(0x05c)
#define		MASK_0_CAMIF_SOF			BIT(0)
#define		MASK_0_CAMIF_EOF			BIT(1)
#define		MASK_0_CAMIF_REG_UPDATE			BIT(4)
#define		MASK_0_RDI_REG_UPDATE(n)		BIT((n) + 5)
#define		MASK_0_IMAGE_MASTER_n_PING_PONG(n)	BIT((n) + 8)
#define		MASK_0_IMAGE_COMPOSITE_DONE_n(n)	BIT((n) + 25)
#define		MASK_0_RESET_ACK			BIT(31)

#define VFE_IRQ_MASK_1					(0x060)
#define		MASK_1_CAMIF_ERROR			BIT(0)
#define		MASK_1_VIOLATION			BIT(7)
#define		MASK_1_BUS_BDG_HALT_ACK			BIT(8)
#define		MASK_1_IMAGE_MASTER_n_BUS_OVERFLOW(n)	BIT((n) + 9)
#define		MASK_1_RDI_SOF(n)			BIT((n) + 29)

#define VFE_IRQ_CLEAR_0					(0x064)
#define VFE_IRQ_CLEAR_1					(0x068)

#define VFE_IRQ_STATUS_0				(0x06c)
#define		STATUS_0_CAMIF_SOF			BIT(0)
#define		STATUS_0_CAMIF_REG_UPDATE		BIT(4)
#define		STATUS_0_RDI_REG_UPDATE(n)		BIT((n) + 5)
#define		STATUS_0_IMAGE_MASTER_PING_PONG(n)	BIT((n) + 8)
#define		STATUS_0_IMAGE_COMPOSITE_DONE(n)	BIT((n) + 25)
#define		STATUS_0_RESET_ACK			BIT(31)

#define VFE_IRQ_STATUS_1				(0x070)
#define		STATUS_1_VIOLATION			BIT(7)
#define		STATUS_1_BUS_BDG_HALT_ACK		BIT(8)
#define		STATUS_1_RDI_SOF(n)			BIT((n) + 27)

#define VFE_VIOLATION_STATUS			(0x07c)

#define VFE_CAMIF_CMD				(0x478)
#define		CMD_CLEAR_CAMIF_STATUS		BIT(2)

#define VFE_CAMIF_CFG				(0x47c)
#define		CFG_VSYNC_SYNC_EDGE		(0)
#define			VSYNC_ACTIVE_HIGH	(0)
#define			VSYNC_ACTIVE_LOW	(1)
#define		CFG_HSYNC_SYNC_EDGE		(1)
#define			HSYNC_ACTIVE_HIGH	(0)
#define			HSYNC_ACTIVE_LOW	(1)
#define		CFG_VFE_SUBSAMPLE_ENABLE	BIT(4)
#define		CFG_BUS_SUBSAMPLE_ENABLE	BIT(5)
#define		CFG_VFE_OUTPUT_EN		BIT(6)
#define		CFG_BUS_OUTPUT_EN		BIT(7)
#define		CFG_BINNING_EN			BIT(9)
#define		CFG_FRAME_BASED_EN		BIT(10)
#define		CFG_RAW_CROP_EN			BIT(22)

#define VFE_CAMIF_LINE_SKIP_PATTERN		(0x488)
#define VFE_CAMIF_PIXEL_SKIP_PATTERN		(0x48c)
#define VFE_CAMIF_SKIP_PERIOD			(0x490)
#define VFE_CAMIF_IRQ_SUBSAMPLE_PATTERN		(0x49c)
#define VFE_CAMIF_EPOCH_IRQ			(0x4a0)

#define VFE_REG_UPDATE_CMD			(0x4ac)
#define		REG_UPDATE_CAMIF		BIT(0)
#define		REG_UPDATE_RDI(n)		BIT(1 + (n))

#define VFE_BLACK_CFG				(0x4dc)
#define VFE_BLACK_INTERP_R(n)			(0x4e0 + (n) * 4)
#define VFE_BLACK_INTERP_GB(n)			(0x4f0 + (n) * 4)
#define VFE_BLACK_INTERP_B(n)			(0x500 + (n) * 4)
#define VFE_BLACK_INTERP_GR(n)			(0x510 + (n) * 4)

#define VFE_DEMUX_CFG				(0x560)
#define VFE_DEMUX_GAIN_0			(0x564)
#define VFE_DEMUX_GAIN_1			(0x568)
#define VFE_DEMUX_RIGHT_GAIN_0			(0x56c)
#define VFE_DEMUX_RIGHT_GAIN_1			(0x570)
#define VFE_DEMUX_EVEN_CFG			(0x574)
#define VFE_DEMUX_ODD_CFG			(0x578)

#define VFE_BLACK_LEVEL_CFG			(0x6b0)
#define VFE_BLACK_LEVEL_THR_0			(0x6b4)
#define VFE_BLACK_LEVEL_THR_1			(0x6b8)

#define VFE_ROLLOFF_CFG				(0x6bc)
#define VFE_ROLLOFF_GRID_CFG_0			(0x6c0)
#define VFE_ROLLOFF_GRID_CFG_1			(0x6c4)
#define VFE_ROLLOFF_GRID_CFG_2			(0x6c8)
#define VFE_ROLLOFF_STRIPE_CFG_0		(0x6d8)
#define VFE_ROLLOFF_STRIPE_CFG_1		(0x6dc)

#define VFE_DEMOSAIC_CFG			(0x6f8)
#define VFE_WB_GAIN_0				(0x6fc)
#define VFE_WB_GAIN_1				(0x700)
#define VFE_WB_OFFSET_0				(0x704)
#define VFE_WB_OFFSET_1				(0x708)
#define VFE_DEMOSAIC_CLASSIFIER_CFG		(0x71c)
#define VFE_DEMOSAIC_INTERP_CFG			(0x720)
#define VFE_COLOR_CORRECT_C(n)			(0x760 + (n) * 4)
#define VFE_RGBLUT_CFG				(0x798)

#define VFE_SCALE_VID_Y_CFG			(0xa3c)
#define VFE_SCALE_VID_Y_H_IMAGE_SIZE_CFG	(0xa40)
#define VFE_SCALE_VID_Y_H_PHASE_CFG		(0xa44)
#define VFE_SCALE_VID_Y_H_STRIPE_CFG_0		(0xa48)
#define VFE_SCALE_VID_Y_H_STRIPE_CFG_1		(0xa4c)
#define VFE_SCALE_VID_Y_H_PAD_CFG		(0xa50)
#define VFE_SCALE_VID_Y_V_IMAGE_SIZE_CFG	(0xa54)
#define VFE_SCALE_VID_Y_V_PHASE_CFG		(0xa58)
#define VFE_SCALE_VID_Y_V_STRIPE_CFG_0		(0xa5c)
#define VFE_SCALE_VID_Y_V_STRIPE_CFG_1		(0xa60)
#define VFE_SCALE_VID_Y_V_PAD_CFG		(0xa64)

#define VFE_SCALE_VID_C_CFG			(0xa68)
#define VFE_SCALE_VID_C_H_IMAGE_SIZE_CFG	(0xa6c)
#define VFE_SCALE_VID_C_H_PHASE_CFG		(0xa70)
#define VFE_SCALE_VID_C_H_STRIPE_CFG_0		(0xa74)
#define VFE_SCALE_VID_C_H_STRIPE_CFG_1		(0xa78)
#define VFE_SCALE_VID_C_H_PAD_CFG		(0xa7c)
#define VFE_SCALE_VID_C_V_IMAGE_SIZE_CFG	(0xa80)
#define VFE_SCALE_VID_C_V_PHASE_CFG		(0xa84)
#define VFE_SCALE_VID_C_V_STRIPE_CFG_0		(0xa88)
#define VFE_SCALE_VID_C_V_STRIPE_CFG_1		(0xa8c)
#define VFE_SCALE_VID_C_V_PAD_CFG		(0xa90)

#define VFE_DMI_CFG				(0xc24)
#define		VFE_DMI_CFG_AUTO_INC		BIT(8)
#define VFE_DMI_ADDR				(0xc28)
#define VFE_DMI_DATA_HI				(0xc2c)
#define VFE_DMI_DATA_LO				(0xc30)

#define		DMI_BANK_BLACK_LUT		9
#define		DMI_BANK_ROLLOFF_GRR		14
#define		DMI_BANK_ROLLOFF_GBB		15
#define		DMI_BANK_RGBLUT_G		26
#define		DMI_BANK_RGBLUT_B		28
#define		DMI_BANK_RGBLUT_R		30

#define VFE_CAMIF_RAW_CROP_WIDTH_CFG		(0xce4)
#define VFE_CAMIF_RAW_CROP_HEIGHT_CFG		(0xce8)

#define VFE_FULL_OUT_Y_CROP_RND_CLAMP_CFG	(0xe0c)
#define VFE_FULL_OUT_Y_CROP_LINE_CFG		(0xe10)
#define VFE_FULL_OUT_Y_CROP_PIXEL_CFG		(0xe14)
#define VFE_FULL_OUT_Y_CH0_CLAMP_CFG		(0xe18)
#define VFE_FULL_OUT_Y_CH0_ROUND_CFG		(0xe1c)

#define VFE_FULL_OUT_C_CROP_RND_CLAMP_CFG	(0xe2c)
#define VFE_FULL_OUT_C_CROP_LINE_CFG		(0xe30)
#define VFE_FULL_OUT_C_CROP_PIXEL_CFG		(0xe34)
#define VFE_FULL_OUT_C_CH0_CLAMP_CFG		(0xe38)
#define VFE_FULL_OUT_C_CH0_ROUND_CFG		(0xe3c)

#define VFE_DSP_TO_SEL				(0xf00)
#define VFE_COLOR_XFORM_CH(n)			(0xf30 + (n) * 4)

#define VFE_BUS_WM_CGC_OVERRIDE			(0x200c)
#define		WM_CGC_OVERRIDE_ALL		(0xFFFFF)

#define VFE_BUS_COMP_GRP_MASK(n)		(0x2010 + (n) * 4)
#define		COMP_GRP_0_PIX_FULL_MASK	(BIT(VFE_WM_FULL_Y) | BIT(VFE_WM_FULL_C))

#define VFE_BUS_IRQ_REG_NUM		3
#define VFE_BUS_IRQ_MASK(n)		(0x2044 + (n) * 4)
#define VFE_BUS_IRQ_CLEAR(n)		(0x2050 + (n) * 4)
#define VFE_BUS_IRQ_STATUS(n)		(0x205c + (n) * 4)
#define		STATUS0_COMP_RESET_DONE		BIT(0)
#define		STATUS0_COMP_REG_UPDATE0_DONE	BIT(1)
#define		STATUS0_COMP_REG_UPDATE1_DONE	BIT(2)
#define		STATUS0_COMP_REG_UPDATE2_DONE	BIT(3)
#define		STATUS0_COMP_REG_UPDATE3_DONE	BIT(4)
#define		STATUS0_COMP_REG_UPDATE_DONE(n)	BIT((n) + 1)
#define		STATUS0_COMP0_BUF_DONE		BIT(5)
#define		STATUS0_COMP1_BUF_DONE		BIT(6)
#define		STATUS0_COMP2_BUF_DONE		BIT(7)
#define		STATUS0_COMP3_BUF_DONE		BIT(8)
#define		STATUS0_COMP4_BUF_DONE		BIT(9)
#define		STATUS0_COMP5_BUF_DONE		BIT(10)
#define		STATUS0_COMP_BUF_DONE(n)	BIT((n) + 5)
#define		STATUS0_COMP_ERROR		BIT(11)
#define		STATUS0_COMP_OVERWRITE		BIT(12)
#define		STATUS0_OVERFLOW		BIT(13)
#define		STATUS0_VIOLATION		BIT(14)
/* WM_CLIENT_BUF_DONE defined for buffers 0:19 */
#define		STATUS1_WM_CLIENT_BUF_DONE(n)		BIT(n)
#define		STATUS1_EARLY_DONE			BIT(24)
#define		STATUS2_DUAL_COMP0_BUF_DONE		BIT(0)
#define		STATUS2_DUAL_COMP1_BUF_DONE		BIT(1)
#define		STATUS2_DUAL_COMP2_BUF_DONE		BIT(2)
#define		STATUS2_DUAL_COMP3_BUF_DONE		BIT(3)
#define		STATUS2_DUAL_COMP4_BUF_DONE		BIT(4)
#define		STATUS2_DUAL_COMP5_BUF_DONE		BIT(5)
#define		STATUS2_DUAL_COMP_BUF_DONE(n)		BIT(n)
#define		STATUS2_DUAL_COMP_ERROR			BIT(6)
#define		STATUS2_DUAL_COMP_OVERWRITE		BIT(7)

#define VFE_BUS_IRQ_CLEAR_GLOBAL		(0x2068)

#define VFE_BUS_WM_DEBUG_STATUS_CFG		(0x226c)
#define		DEBUG_STATUS_CFG_STATUS0(n)	BIT(n)
#define		DEBUG_STATUS_CFG_STATUS1(n)	BIT(8 + (n))

#define VFE_BUS_WM_ADDR_SYNC_FRAME_HEADER	(0x2080)

#define VFE_BUS_WM_ADDR_SYNC_NO_SYNC		(0x2084)
#define		BUS_VER2_MAX_CLIENTS (24)
#define		WM_ADDR_NO_SYNC_DEFAULT_VAL \
				((1 << BUS_VER2_MAX_CLIENTS) - 1)

#define VFE_BUS_WM_TEST_BUS_CTRL		(0x211c)

#define VFE_BUS_WM_STATUS0(n)			(0x2200 + (n) * 0x100)
#define VFE_BUS_WM_STATUS1(n)			(0x2204 + (n) * 0x100)
#define VFE_BUS_WM_CFG(n)			(0x2208 + (n) * 0x100)
#define		WM_CFG_EN			(0)
#define		WM_CFG_MODE			(1)
#define			MODE_QCOM_PLAIN	(0)
#define			MODE_MIPI_RAW	(1)
#define		WM_CFG_VIRTUALFRAME		(2)
#define VFE_BUS_WM_HEADER_ADDR(n)		(0x220c + (n) * 0x100)
#define VFE_BUS_WM_HEADER_CFG(n)		(0x2210 + (n) * 0x100)
#define VFE_BUS_WM_IMAGE_ADDR(n)		(0x2214 + (n) * 0x100)
#define VFE_BUS_WM_IMAGE_ADDR_OFFSET(n)		(0x2218 + (n) * 0x100)
#define VFE_BUS_WM_BUFFER_WIDTH_CFG(n)		(0x221c + (n) * 0x100)
#define		WM_BUFFER_DEFAULT_WIDTH		(0xFF01)

#define VFE_BUS_WM_BUFFER_HEIGHT_CFG(n)		(0x2220 + (n) * 0x100)
#define VFE_BUS_WM_PACKER_CFG(n)		(0x2224 + (n) * 0x100)
#define		PACKER_FMT_PLAIN_8_LSB_MSB_10	(0xe)
#define		PACKER_FMT_PLAIN_8_SWAP_EVEN_ODD (0xf)

#define VFE_BUS_WM_STRIDE(n)			(0x2228 + (n) * 0x100)
#define		WM_STRIDE_DEFAULT_STRIDE	(0xFF01)

#define VFE_BUS_WM_UBWC_MODE_CFG_0(n)		(0x2244 + (n) * 0x100)
#define VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(n)	(0x2248 + (n) * 0x100)
#define VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(n)	(0x224c + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PERIOD(n)		(0x2250 + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PATTERN(n)		(0x2254 + (n) * 0x100)
#define VFE_BUS_WM_FRAME_INC(n)			(0x2258 + (n) * 0x100)
#define VFE_BUS_WM_BURST_LIMIT(n)		(0x225c + (n) * 0x100)

#define VFE170_LIN_LUT_LEN			36
#define VFE170_GAMMA_LUT_LEN			64
#define VFE170_UNITY_DEMUX_GAIN			0x04000400U

/* BT.601 limited-range RGB->YCbCr CST 1.2 coefficients (10-bit pipeline) */
static const u32 vfe170_cst_bt601[12] = {
	0x00680208, 0x00000108, 0x00400000, 0x03ff0000,
	0x01c01ed8, 0x00001f68, 0x02000000, 0x03ff0000,
	0x1fb81e88, 0x000001c0, 0x02000000, 0x03ff0000,
};

/* Identity ramp, 9 segments of 4 channels: slope (uQ11) << 14 | base */
static const u32 vfe170_lin_lut_linear[VFE170_LIN_LUT_LEN] = {
	0x02000000, 0x02000000, 0x02000000, 0x02000000,
	0x020007ff, 0x020007ff, 0x020007ff, 0x020007ff,
	0x02000bff, 0x02000bff, 0x02000bff, 0x02000bff,
	0x020017ff, 0x020017ff, 0x020017ff, 0x020017ff,
	0x02001bff, 0x02001bff, 0x02001bff, 0x02001bff,
	0x020023ff, 0x020023ff, 0x020023ff, 0x020023ff,
	0x00003fff, 0x00003fff, 0x00003fff, 0x00003fff,
	0x00003fff, 0x00003fff, 0x00003fff, 0x00003fff,
	0x00003fff, 0x00003fff, 0x00003fff, 0x00003fff,
};

static inline void vfe_reg_set(struct vfe_device *vfe, u32 reg, u32 set_bits)
{
	u32 bits = readl_relaxed(vfe->base + reg);

	writel_relaxed(bits | set_bits, vfe->base + reg);
}

static inline u32 vfe_reg_update_bit(struct vfe_device *vfe,
				     enum vfe_line_id line_id)
{
	if (vfe_has_isp(vfe) && line_id == VFE_LINE_PIX)
		return REG_UPDATE_CAMIF;

	return REG_UPDATE_RDI(line_id);
}

static void vfe170_write_dmi_32(struct vfe_device *vfe, u8 bank_sel,
				const u32 *data, u32 fill_val, size_t count)
{
	size_t i;

	writel(VFE_DMI_CFG_AUTO_INC | bank_sel, vfe->base + VFE_DMI_CFG);
	writel(0, vfe->base + VFE_DMI_ADDR);
	for (i = 0; i < count; i++)
		writel(data ? data[i] : fill_val, vfe->base + VFE_DMI_DATA_LO);
	writel(0, vfe->base + VFE_DMI_CFG);
	writel(0, vfe->base + VFE_DMI_ADDR);
}

static void vfe170_write_dmi_64_lo(struct vfe_device *vfe, u8 bank_sel,
				   const u32 *data, size_t count)
{
	size_t i;

	writel(VFE_DMI_CFG_AUTO_INC | bank_sel, vfe->base + VFE_DMI_CFG);
	writel(0, vfe->base + VFE_DMI_ADDR);
	for (i = 0; i < count; i++) {
		/*
		 * Titan 170 64-bit DMI bank latches DATA_HI first, then commits
		 * {HI, LO} and auto-increments DMI_ADDR on DATA_LO write.
		 */
		writel(0, vfe->base + VFE_DMI_DATA_HI);
		writel(data[i], vfe->base + VFE_DMI_DATA_LO);
	}
	writel(0, vfe->base + VFE_DMI_CFG);
	writel(0, vfe->base + VFE_DMI_ADDR);
}

static u32 vfe170_mnds_phase_cfg(u32 in_dim, u32 out_dim)
{
	u32 reso;
	u64 step;

	if (!out_dim)
		out_dim = 1;

	/* Titan 170 MNDS 1.6 SWI resolution selection */
	if (in_dim < 4 * out_dim)
		reso = 3;
	else if (in_dim < 8 * out_dim)
		reso = 2;
	else if (in_dim < 16 * out_dim)
		reso = 1;
	else
		reso = 0;

	/* MNDS 1.6 interpolation shift = 14 */
	step = div_u64((u64)in_dim << (reso + 14), out_dim);
	return (reso << 28) | ((u32)step & 0x0fffffff);
}

static void vfe170_decode_bayer(u32 mbus_code, u32 *pattern, u32 *demux_even,
				u32 *demux_odd)
{
	switch (mbus_code) {
	case MEDIA_BUS_FMT_SRGGB8_1X8:
	case MEDIA_BUS_FMT_SRGGB10_1X10:
	case MEDIA_BUS_FMT_SRGGB12_1X12:
		*pattern = CFG_PIXEL_PATTERN_RGRGRG;
		*demux_even = 0x000000c9;
		*demux_odd = 0x000000ac;
		break;
	case MEDIA_BUS_FMT_SGRBG8_1X8:
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SGRBG12_1X12:
		*pattern = CFG_PIXEL_PATTERN_GRGRGR;
		*demux_even = 0x0000009c;
		*demux_odd = 0x000000ca;
		break;
	case MEDIA_BUS_FMT_SGBRG8_1X8:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	case MEDIA_BUS_FMT_SGBRG12_1X12:
		*pattern = CFG_PIXEL_PATTERN_GBGBGB;
		*demux_even = 0x000000ac;
		*demux_odd = 0x000000c9;
		break;
	case MEDIA_BUS_FMT_SBGGR8_1X8:
	case MEDIA_BUS_FMT_SBGGR10_1X10:
	case MEDIA_BUS_FMT_SBGGR12_1X12:
	default:
		*pattern = CFG_PIXEL_PATTERN_BGBGBG;
		*demux_even = 0x000000ca;
		*demux_odd = 0x0000009c;
		break;
	}
}

static void vfe170_pix_configure(struct vfe_device *vfe, struct vfe_line *line)
{
	static const u32 lin_pts[] = { 0x07ff0bff, 0x17ff1bff, 0x23ff3fff, 0x3fff3fff };
	const struct v4l2_mbus_framefmt *sink = &line->fmt[MSM_VFE_PAD_SINK];
	const struct v4l2_rect *compose = &line->compose;
	const struct v4l2_rect *crop = &line->crop;
	u32 in_w = sink->width;
	u32 in_h = sink->height;
	u32 out_w = compose->width ? compose->width : in_w;
	u32 out_h = compose->height ? compose->height : in_h;
	u32 crop_w = crop->width ? crop->width : out_w;
	u32 crop_h = crop->height ? crop->height : out_h;
	u32 bayer_pat, demux_even, demux_odd;
	u32 gamma[VFE170_GAMMA_LUT_LEN];
	unsigned int i;

	vfe170_decode_bayer(sink->code, &bayer_pat, &demux_even, &demux_odd);

	/* Un-gate all internal PIX module & DMI SRAM clocks before LUT programming */
	writel_relaxed(0xffffffff, vfe->base + VFE_MODULE_LENS_CGC_OVERRIDE);
	writel_relaxed(0xffffffff, vfe->base + VFE_MODULE_STATS_CGC_OVERRIDE);
	writel_relaxed(0xffffffff, vfe->base + VFE_MODULE_COLOR_CGC_OVERRIDE);
	writel_relaxed(0xffffffff, vfe->base + VFE_MODULE_ZOOM_CGC_OVERRIDE);
	writel_relaxed(0xffffffff, vfe->base + VFE_MODULE_BUS_CGC_OVERRIDE);
	wmb();

	/* Identity contents for all LUTs (bank 0) */
	for (i = 0; i < ARRAY_SIZE(gamma); i++)
		gamma[i] = i << 4 | 16 << 10;

	vfe170_write_dmi_64_lo(vfe, DMI_BANK_BLACK_LUT, vfe170_lin_lut_linear,
			       VFE170_LIN_LUT_LEN);
	vfe170_write_dmi_32(vfe, DMI_BANK_RGBLUT_G, gamma, 0,
			    VFE170_GAMMA_LUT_LEN);
	vfe170_write_dmi_32(vfe, DMI_BANK_RGBLUT_B, gamma, 0,
			    VFE170_GAMMA_LUT_LEN);
	vfe170_write_dmi_32(vfe, DMI_BANK_RGBLUT_R, gamma, 0,
			    VFE170_GAMMA_LUT_LEN);

	/* Top module enables and Bayer pixel pattern */
	writel_relaxed(LENS_EN_BASE, vfe->base + VFE_MODULE_LENS_EN);
	writel_relaxed(0x00000000, vfe->base + VFE_MODULE_STATS_EN);
	writel_relaxed(COLOR_EN_COLOR_CORRECT | COLOR_EN_RGB_LUT,
		       vfe->base + VFE_MODULE_COLOR_EN);
	writel_relaxed(ZOOM_EN_CST | ZOOM_EN_SCALE_VID | ZOOM_EN_CROP_VID,
		       vfe->base + VFE_MODULE_ZOOM_EN);
	writel_relaxed(bayer_pat & 0x7, vfe->base + VFE_CORE_CFG);
	writel_relaxed(0x00000000, vfe->base + VFE_DSP_TO_SEL);

	/* CAMIF configuration */
	writel_relaxed(CMD_CLEAR_CAMIF_STATUS, vfe->base + VFE_CAMIF_CMD);
	writel_relaxed(CFG_VFE_OUTPUT_EN | CFG_BUS_OUTPUT_EN | CFG_RAW_CROP_EN,
		       vfe->base + VFE_CAMIF_CFG);
	writel_relaxed(0x00000000, vfe->base + VFE_CAMIF_LINE_SKIP_PATTERN);
	writel_relaxed(0x00000000, vfe->base + VFE_CAMIF_PIXEL_SKIP_PATTERN);
	writel_relaxed(0x00000f0f, vfe->base + VFE_CAMIF_SKIP_PERIOD);
	writel_relaxed(0x00000001, vfe->base + VFE_CAMIF_IRQ_SUBSAMPLE_PATTERN);
	writel_relaxed(((in_h / 2) << 16) | 0x14, vfe->base + VFE_CAMIF_EPOCH_IRQ);
	writel_relaxed(0x00000000, vfe->base + VFE_CAMIF_RAW_CROP_WIDTH_CFG);
	writel_relaxed(0x00000000, vfe->base + VFE_CAMIF_RAW_CROP_HEIGHT_CFG);

	/* Linearization 3.3 knee points (Bank 0) */
	writel_relaxed(0x00000000, vfe->base + VFE_BLACK_CFG);
	for (i = 0; i < 4; i++) {
		writel_relaxed(lin_pts[i], vfe->base + VFE_BLACK_INTERP_R(i));
		writel_relaxed(lin_pts[i], vfe->base + VFE_BLACK_INTERP_GB(i));
		writel_relaxed(lin_pts[i], vfe->base + VFE_BLACK_INTERP_B(i));
		writel_relaxed(lin_pts[i], vfe->base + VFE_BLACK_INTERP_GR(i));
	}

	/* Demux 1.3 (Bayer-matched even/odd phase configuration) */
	writel_relaxed(0x00000001, vfe->base + VFE_DEMUX_CFG);
	writel_relaxed(VFE170_UNITY_DEMUX_GAIN, vfe->base + VFE_DEMUX_GAIN_0);
	writel_relaxed(VFE170_UNITY_DEMUX_GAIN, vfe->base + VFE_DEMUX_GAIN_1);
	writel_relaxed(VFE170_UNITY_DEMUX_GAIN, vfe->base + VFE_DEMUX_RIGHT_GAIN_0);
	writel_relaxed(VFE170_UNITY_DEMUX_GAIN, vfe->base + VFE_DEMUX_RIGHT_GAIN_1);
	writel_relaxed(demux_even, vfe->base + VFE_DEMUX_EVEN_CFG);
	writel_relaxed(demux_odd, vfe->base + VFE_DEMUX_ODD_CFG);

	/* Black Level Subtraction 1.2 (14-bit pipeline domain) */
	writel_relaxed((1U << 11) << 15, vfe->base + VFE_BLACK_LEVEL_CFG);
	writel_relaxed(0x00000000, vfe->base + VFE_BLACK_LEVEL_THR_0);
	writel_relaxed(0x00000000, vfe->base + VFE_BLACK_LEVEL_THR_1);

	/* Demosaic 3.6 + White Balance 1.2 */
	writel_relaxed(0x00000100, vfe->base + VFE_DEMOSAIC_CFG);
	writel_relaxed(0x00800080, vfe->base + VFE_WB_GAIN_0);
	writel_relaxed(0x00000080, vfe->base + VFE_WB_GAIN_1);
	writel_relaxed(0x00000000, vfe->base + VFE_WB_OFFSET_0);
	writel_relaxed(0x00000000, vfe->base + VFE_WB_OFFSET_1);
	writel_relaxed(0x00008000, vfe->base + VFE_DEMOSAIC_CLASSIFIER_CFG);
	writel_relaxed(0x08000066, vfe->base + VFE_DEMOSAIC_INTERP_CFG);

	/* Color Correction 1.2 (3x3 signed 12-bit Q7 matrix) */
	for (i = 0; i < 9; i++)
		writel_relaxed(i % 4 ? 0 : 0x80, vfe->base + VFE_COLOR_CORRECT_C(i));

	/* Gamma 1.6 RGB LUT bank select = 0 */
	writel_relaxed(0x00000000, vfe->base + VFE_RGBLUT_CFG);

	/* MNDS 1.6 Downscaler (Y luma: out_w x out_h, CbCr 4:2:0: out_w/2 x out_h/2) */
	writel_relaxed(0x00000003, vfe->base + VFE_SCALE_VID_Y_CFG);
	writel_relaxed(((out_w - 1) << 16) | (in_w - 1),
		       vfe->base + VFE_SCALE_VID_Y_H_IMAGE_SIZE_CFG);
	writel_relaxed(vfe170_mnds_phase_cfg(in_w, out_w),
		       vfe->base + VFE_SCALE_VID_Y_H_PHASE_CFG);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_VID_Y_H_STRIPE_CFG_0);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_VID_Y_H_STRIPE_CFG_1);
	writel_relaxed(in_w - 1, vfe->base + VFE_SCALE_VID_Y_H_PAD_CFG);
	writel_relaxed(((out_h - 1) << 16) | (in_h - 1),
		       vfe->base + VFE_SCALE_VID_Y_V_IMAGE_SIZE_CFG);
	writel_relaxed(vfe170_mnds_phase_cfg(in_h, out_h),
		       vfe->base + VFE_SCALE_VID_Y_V_PHASE_CFG);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_VID_Y_V_STRIPE_CFG_0);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_VID_Y_V_STRIPE_CFG_1);
	writel_relaxed(in_h - 1, vfe->base + VFE_SCALE_VID_Y_V_PAD_CFG);

	writel_relaxed(0x00000003, vfe->base + VFE_SCALE_VID_C_CFG);
	writel_relaxed((((out_w / 2) - 1) << 16) | (in_w - 1),
		       vfe->base + VFE_SCALE_VID_C_H_IMAGE_SIZE_CFG);
	writel_relaxed(vfe170_mnds_phase_cfg(in_w, out_w / 2),
		       vfe->base + VFE_SCALE_VID_C_H_PHASE_CFG);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_VID_C_H_STRIPE_CFG_0);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_VID_C_H_STRIPE_CFG_1);
	writel_relaxed(in_w - 1, vfe->base + VFE_SCALE_VID_C_H_PAD_CFG);
	writel_relaxed((((out_h / 2) - 1) << 16) | (in_h - 1),
		       vfe->base + VFE_SCALE_VID_C_V_IMAGE_SIZE_CFG);
	writel_relaxed(vfe170_mnds_phase_cfg(in_h, out_h / 2),
		       vfe->base + VFE_SCALE_VID_C_V_PHASE_CFG);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_VID_C_V_STRIPE_CFG_0);
	writel_relaxed(0x00000000, vfe->base + VFE_SCALE_VID_C_V_STRIPE_CFG_1);
	writel_relaxed(in_h - 1, vfe->base + VFE_SCALE_VID_C_V_PAD_CFG);

	/* Full-path Crop 1.0 + Round & Clamp 1.1 (10b->8b linear) */
	writel_relaxed(0x00000e00, vfe->base + VFE_FULL_OUT_Y_CROP_RND_CLAMP_CFG);
	writel_relaxed((crop->top << 16) | (crop->top + crop_h - 1),
		       vfe->base + VFE_FULL_OUT_Y_CROP_LINE_CFG);
	writel_relaxed((crop->left << 16) | (crop->left + crop_w - 1),
		       vfe->base + VFE_FULL_OUT_Y_CROP_PIXEL_CFG);
	writel_relaxed(0x0ff00000, vfe->base + VFE_FULL_OUT_Y_CH0_CLAMP_CFG);
	writel_relaxed(0x00000016, vfe->base + VFE_FULL_OUT_Y_CH0_ROUND_CFG);

	writel_relaxed(0x00000e00, vfe->base + VFE_FULL_OUT_C_CROP_RND_CLAMP_CFG);
	writel_relaxed(((crop->top / 2) << 16) |
		       (((crop->top + crop_h) / 2) - 1),
		       vfe->base + VFE_FULL_OUT_C_CROP_LINE_CFG);
	writel_relaxed((crop->left << 16) | (crop->left + crop_w - 1),
		       vfe->base + VFE_FULL_OUT_C_CROP_PIXEL_CFG);
	writel_relaxed(0x0ff00000, vfe->base + VFE_FULL_OUT_C_CH0_CLAMP_CFG);
	writel_relaxed(0x00000017, vfe->base + VFE_FULL_OUT_C_CH0_ROUND_CFG);

	/* CST 1.2 RGB->YCbCr BT.601 matrix */
	for (i = 0; i < ARRAY_SIZE(vfe170_cst_bt601); i++)
		writel_relaxed(vfe170_cst_bt601[i],
			       vfe->base + VFE_COLOR_XFORM_CH(i));

	wmb();
}

static void vfe_global_reset(struct vfe_device *vfe)
{
	u32 reset_bits = GLOBAL_RESET_CMD_CORE		|
			 GLOBAL_RESET_CMD_CAMIF		|
			 GLOBAL_RESET_CMD_BUS		|
			 GLOBAL_RESET_CMD_BUS_BDG	|
			 GLOBAL_RESET_CMD_REGISTER	|
			 GLOBAL_RESET_CMD_TESTGEN	|
			 GLOBAL_RESET_CMD_DSP		|
			 GLOBAL_RESET_CMD_IDLE_CGC	|
			 GLOBAL_RESET_CMD_RDI0		|
			 GLOBAL_RESET_CMD_RDI1		|
			 GLOBAL_RESET_CMD_RDI2		|
			 GLOBAL_RESET_CMD_RDI3;

	writel_relaxed(BIT(31), vfe->base + VFE_IRQ_MASK_0);

	/* Make sure IRQ mask has been written before resetting */
	wmb();

	writel_relaxed(reset_bits, vfe->base + VFE_GLOBAL_RESET_CMD);
}

static void vfe_wm_start(struct vfe_device *vfe, u8 wm, struct vfe_line *line)
{
	struct v4l2_pix_format_mplane *pix =
		&line->video_out.active_fmt.fmt.pix_mp;
	u32 val;

	/*
	 * Global VFE bus registers only need programming when the first line on
	 * this VFE starts; avoid touching them while a concurrent PIX/RDI line
	 * is already actively streaming.
	 */
	if (vfe->stream_count <= 1) {
		/* Set Debug Registers */
		val = DEBUG_STATUS_CFG_STATUS0(1) |
		      DEBUG_STATUS_CFG_STATUS0(7);
		writel_relaxed(val, vfe->base + VFE_BUS_WM_DEBUG_STATUS_CFG);

		/* BUS_WM_INPUT_IF_ADDR_SYNC_FRAME_HEADER */
		writel_relaxed(0, vfe->base + VFE_BUS_WM_ADDR_SYNC_FRAME_HEADER);

		/* no clock gating at bus input */
		val = WM_CGC_OVERRIDE_ALL;
		writel_relaxed(val, vfe->base + VFE_BUS_WM_CGC_OVERRIDE);

		writel_relaxed(0x0, vfe->base + VFE_BUS_WM_TEST_BUS_CTRL);

		/* if addr_no_sync has default value then config the addr no sync reg */
		val = WM_ADDR_NO_SYNC_DEFAULT_VAL;
		writel_relaxed(val, vfe->base + VFE_BUS_WM_ADDR_SYNC_NO_SYNC);
	}

	writel_relaxed(0xf, vfe->base + VFE_BUS_WM_BURST_LIMIT(wm));

	if (vfe_line_has_isp(line)) {
		bool is_chroma = wm == VFE_WM_FULL_C;
		bool swap_uv = pix->pixelformat == V4L2_PIX_FMT_NV21;
		u32 packer_cfg;

		/* Group WM 3 (Y) and WM 4 (UV) into composite group 0 */
		writel_relaxed(COMP_GRP_0_PIX_FULL_MASK,
			       vfe->base + VFE_BUS_COMP_GRP_MASK(0));

		writel_relaxed(0, vfe->base + VFE_BUS_WM_HEADER_ADDR(wm));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_HEADER_CFG(wm));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_IMAGE_ADDR_OFFSET(wm));

		writel_relaxed(pix->width,
			       vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
		writel_relaxed(is_chroma ? (pix->height / 2) : pix->height,
			       vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));

		packer_cfg = (is_chroma && swap_uv) ?
			     PACKER_FMT_PLAIN_8_SWAP_EVEN_ODD :
			     PACKER_FMT_PLAIN_8_LSB_MSB_10;
		writel_relaxed(packer_cfg, vfe->base + VFE_BUS_WM_PACKER_CFG(wm));

		writel_relaxed(pix->plane_fmt[0].bytesperline,
			       vfe->base + VFE_BUS_WM_STRIDE(wm));

		/* Explicitly disable UBWC for plain linear NV12/NV21 */
		writel_relaxed(0, vfe->base + VFE_BUS_WM_UBWC_MODE_CFG_0(wm));

		writel_relaxed(0, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(wm));
		writel_relaxed(1, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(wm));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_FRAMEDROP_PERIOD(wm));
		writel_relaxed(1, vfe->base + VFE_BUS_WM_FRAMEDROP_PATTERN(wm));

		/* Enable WM in plain linear mode */
		val = (1 << WM_CFG_EN) | (MODE_QCOM_PLAIN << WM_CFG_MODE);
		writel_relaxed(val, vfe->base + VFE_BUS_WM_CFG(wm));
		return;
	}

	writel_relaxed(0, vfe->base + VFE_BUS_WM_HEADER_ADDR(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_HEADER_CFG(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_IMAGE_ADDR_OFFSET(wm));

	val = WM_BUFFER_DEFAULT_WIDTH;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));

	val = 0;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));

	val = 0;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_PACKER_CFG(wm));

	/* Configure stride for RDIs */
	val = WM_STRIDE_DEFAULT_STRIDE;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_STRIDE(wm));

	writel_relaxed(0, vfe->base + VFE_BUS_WM_UBWC_MODE_CFG_0(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(wm));
	writel_relaxed(1, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_FRAMEDROP_PERIOD(wm));
	writel_relaxed(1, vfe->base + VFE_BUS_WM_FRAMEDROP_PATTERN(wm));

	/* Enable WM */
	val = 1 << WM_CFG_EN |
	      MODE_MIPI_RAW << WM_CFG_MODE;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_wm_stop(struct vfe_device *vfe, u8 wm)
{
	/* Disable WM */
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(wm));

	if (vfe_has_isp(vfe) && (wm == VFE_WM_FULL_Y || wm == VFE_WM_FULL_C)) {
		writel_relaxed(0, vfe->base + VFE_BUS_COMP_GRP_MASK(0));
		if (wm == VFE_WM_FULL_Y) {
			writel_relaxed(0, vfe->base + VFE_CAMIF_CFG);
			writel_relaxed(0, vfe->base + VFE_MODULE_LENS_EN);
			writel_relaxed(0, vfe->base + VFE_MODULE_COLOR_EN);
			writel_relaxed(0, vfe->base + VFE_MODULE_ZOOM_EN);
		}
	}
}

static void vfe_wm_update(struct vfe_device *vfe, u8 wm, u32 addr,
			  struct vfe_line *line)
{
	struct v4l2_pix_format_mplane *pix =
		&line->video_out.active_fmt.fmt.pix_mp;
	u32 frame_inc = pix->plane_fmt[0].bytesperline * pix->height;

	/* The chroma plane has half the lines */
	if (vfe_line_has_isp(line) && wm == VFE_WM_FULL_C)
		frame_inc /= 2;

	writel_relaxed(addr, vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm));
	writel_relaxed(frame_inc, vfe->base + VFE_BUS_WM_FRAME_INC(wm));
}

static void vfe_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	vfe->reg_update |= vfe_reg_update_bit(vfe, line_id);

	/* Enforce ordering between previous reg writes and reg update */
	wmb();

	writel_relaxed(vfe->reg_update, vfe->base + VFE_REG_UPDATE_CMD);

	/* Enforce ordering between reg update and subsequent reg writes */
	wmb();
}

static inline void vfe_reg_update_clear(struct vfe_device *vfe,
					enum vfe_line_id line_id)
{
	vfe->reg_update &= ~vfe_reg_update_bit(vfe, line_id);
}

static void vfe_enable_irq_common(struct vfe_device *vfe)
{
	vfe_reg_set(vfe, VFE_IRQ_MASK_0, ~0u);
	vfe_reg_set(vfe, VFE_IRQ_MASK_1, ~0u);

	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(0));
	/*
	 * With an ISP, WM 3 (Y) and WM 4 (UV) report frame completion
	 * via COMP_GRP_0 (STATUS0_COMP0_BUF_DONE); mask their individual WM
	 * interrupts in BUS_IRQ_MASK(1) so frames are not completed 3x.
	 */
	writel_relaxed(vfe_has_isp(vfe) ? ~(u32)COMP_GRP_0_PIX_FULL_MASK : ~0u,
		       vfe->base + VFE_BUS_IRQ_MASK(1));
	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(2));
}

static void vfe_isr_halt_ack(struct vfe_device *vfe)
{
	complete(&vfe->halt_complete);
}

static void vfe_isr_read(struct vfe_device *vfe, u32 *status0, u32 *status1)
{
	*status0 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
	*status1 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_1);

	writel_relaxed(*status0, vfe->base + VFE_IRQ_CLEAR_0);
	writel_relaxed(*status1, vfe->base + VFE_IRQ_CLEAR_1);

	/* Enforce ordering between IRQ Clear and Global IRQ Clear */
	wmb();
	writel_relaxed(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
}

static void vfe_violation_read(struct vfe_device *vfe)
{
	u32 violation = readl_relaxed(vfe->base + VFE_VIOLATION_STATUS);

	pr_err_ratelimited("VFE%u: violation = 0x%08x\n", vfe->id, violation);
}

/*
 * vfe_isr - VFE module interrupt handler
 * @irq: Interrupt line
 * @dev: VFE device
 *
 * Return IRQ_HANDLED on success
 */
static irqreturn_t vfe_isr(int irq, void *dev)
{
	struct vfe_device *vfe = dev;
	u32 status0, status1, vfe_bus_status[VFE_BUS_IRQ_REG_NUM];
	int num_rdi = vfe->res->line_num;
	int i, wm;

	status0 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
	status1 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_1);

	writel_relaxed(status0, vfe->base + VFE_IRQ_CLEAR_0);
	writel_relaxed(status1, vfe->base + VFE_IRQ_CLEAR_1);

	for (i = 0; i < VFE_BUS_IRQ_REG_NUM; i++) {
		vfe_bus_status[i] = readl_relaxed(vfe->base + VFE_BUS_IRQ_STATUS(i));
		writel_relaxed(vfe_bus_status[i], vfe->base + VFE_BUS_IRQ_CLEAR(i));
	}

	/* Enforce ordering between IRQ reading and interpretation */
	wmb();

	writel_relaxed(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
	writel_relaxed(1, vfe->base + VFE_BUS_IRQ_CLEAR_GLOBAL);

	if (status0 & STATUS_0_RESET_ACK)
		vfe->isr_ops.reset_ack(vfe);

	if (status1 & STATUS_1_VIOLATION)
		vfe_violation_read(vfe);

	if (vfe_bus_status[0] & (STATUS0_COMP_ERROR | STATUS0_COMP_OVERWRITE |
				 STATUS0_OVERFLOW | STATUS0_VIOLATION))
		dev_err_ratelimited(vfe->camss->dev,
				    "VFE%u: bus error status0=0x%08x\n",
				    vfe->id, vfe_bus_status[0]);

	if (vfe_has_isp(vfe)) {
		num_rdi = VFE_LINE_PIX;

		if (status0 & STATUS_0_CAMIF_REG_UPDATE)
			vfe->isr_ops.reg_update(vfe, VFE_LINE_PIX);

		if (status0 & STATUS_0_CAMIF_SOF)
			vfe->isr_ops.sof(vfe, VFE_LINE_PIX);
	}

	for (i = VFE_LINE_RDI0; i < num_rdi; i++) {
		if (status0 & STATUS_0_RDI_REG_UPDATE(i))
			vfe->isr_ops.reg_update(vfe, i);
		if (status1 & STATUS_1_RDI_SOF(i))
			vfe->isr_ops.sof(vfe, i);
	}

	for (i = 0; i < MSM_VFE_COMPOSITE_IRQ_NUM; i++)
		if (vfe_bus_status[0] & STATUS0_COMP_BUF_DONE(i))
			vfe->isr_ops.comp_done(vfe, i);

	for (wm = 0; wm < MSM_VFE_IMAGE_MASTERS_NUM; wm++) {
		if (vfe_has_isp(vfe) && (wm == VFE_WM_FULL_Y || wm == VFE_WM_FULL_C))
			continue;
		if (vfe_bus_status[1] & STATUS1_WM_CLIENT_BUF_DONE(wm))
			vfe->isr_ops.wm_done(vfe, wm);
	}

	return IRQ_HANDLED;
}

/*
 * vfe_halt - Trigger halt on VFE module and wait to complete
 * @vfe: VFE device
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe_halt(struct vfe_device *vfe)
{
	/* rely on vfe_disable_output() to stop the VFE */
	return 0;
}

/*
 * vfe_enable - Enable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe_enable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	int ret;

	mutex_lock(&vfe->stream_lock);

	if (!vfe->stream_count)
		vfe_enable_irq_common(vfe);

	vfe->stream_count++;

	mutex_unlock(&vfe->stream_lock);

	if (vfe_line_has_isp(line))
		vfe170_pix_configure(vfe, line);

	ret = vfe_get_output_v2(line);
	if (ret < 0)
		goto error_get_output;

	ret = vfe_enable_output_v2(line);
	if (ret < 0)
		goto error_enable_output;

	vfe->was_streaming = 1;

	return 0;

error_enable_output:
	vfe_put_output(line);

error_get_output:
	mutex_lock(&vfe->stream_lock);

	vfe->stream_count--;

	mutex_unlock(&vfe->stream_lock);

	return ret;
}

/*
 * vfe_isr_sof - Process start of frame interrupt
 * @vfe: VFE Device
 * @line_id: VFE line
 */
static void vfe_isr_sof(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	/* nop */
}

/*
 * vfe_isr_reg_update - Process reg update interrupt
 * @vfe: VFE Device
 * @line_id: VFE line
 */
static void vfe_isr_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	struct vfe_output *output;
	unsigned long flags;

	spin_lock_irqsave(&vfe->output_lock, flags);
	vfe->res->hw_ops->reg_update_clear(vfe, line_id);

	output = &vfe->line[line_id].output;

	if (output->wait_reg_update) {
		output->wait_reg_update = 0;
		complete(&output->reg_update);
	}

	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

/*
 * vfe_isr_wm_done - Process write master done interrupt
 * @vfe: VFE Device
 * @wm: Write master id
 */
static void vfe_isr_wm_done(struct vfe_device *vfe, u8 wm)
{
	struct vfe_line *line;
	struct camss_buffer *ready_buf;
	struct vfe_output *output;
	unsigned long flags;
	unsigned int w;
	u32 index;
	u64 ts = ktime_get_ns();

	spin_lock_irqsave(&vfe->output_lock, flags);

	if (vfe->wm_output_map[wm] == VFE_LINE_NONE) {
		dev_err_ratelimited(vfe->camss->dev,
				    "Received wm done for unmapped index\n");
		goto out_unlock;
	}
	line = &vfe->line[vfe->wm_output_map[wm]];
	output = &line->output;

	ready_buf = output->buf[0];
	if (!ready_buf) {
		dev_err_ratelimited(vfe->camss->dev,
				    "Missing ready buf %d!\n", output->state);
		goto out_unlock;
	}

	ready_buf->vb.vb2_buf.timestamp = ts;
	ready_buf->vb.sequence = output->sequence++;

	index = 0;
	output->buf[0] = output->buf[1];
	output->buf[1] = NULL;
	if (output->buf[0])
		index = 1;

	if (output->state == VFE_OUTPUT_ON) {
		output->buf[index] = vfe_buf_get_pending(output);

		if (output->buf[index]) {
			for (w = 0; w < output->wm_num; w++)
				vfe_wm_update(vfe, output->wm_idx[w],
					      output->buf[index]->addr[w], line);
			vfe_reg_update(vfe, line->id);
		} else {
			output->gen2.active_num--;
		}
	} else {
		if (output->gen2.active_num)
			output->gen2.active_num--;
		if (output->state == VFE_OUTPUT_STOPPING &&
		    !output->gen2.active_num)
			vfe_stop_output(line);
	}

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	vb2_buffer_done(&ready_buf->vb.vb2_buf, VB2_BUF_STATE_DONE);

	return;

out_unlock:
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

static const struct vfe_isr_ops vfe_isr_ops_170 = {
	.reset_ack = vfe_isr_reset_ack,
	.halt_ack = vfe_isr_halt_ack,
	.reg_update = vfe_isr_reg_update,
	.sof = vfe_isr_sof,
	.comp_done = vfe_isr_comp_done,
	.wm_done = vfe_isr_wm_done,
};

static const struct camss_video_ops vfe_video_ops_170 = {
	.queue_buffer = vfe_queue_buffer_v2,
	.flush_buffers = vfe_flush_buffers,
};

static void vfe_subdev_init(struct device *dev, struct vfe_device *vfe)
{
	vfe->isr_ops = vfe_isr_ops_170;
	vfe->video_ops = vfe_video_ops_170;
}

const struct vfe_hw_ops vfe_ops_170 = {
	.global_reset = vfe_global_reset,
	.hw_version = vfe_hw_version,
	.isr_read = vfe_isr_read,
	.isr = vfe_isr,
	.pm_domain_off = vfe_pm_domain_off,
	.pm_domain_on = vfe_pm_domain_on,
	.reg_update_clear = vfe_reg_update_clear,
	.reg_update = vfe_reg_update,
	.subdev_init = vfe_subdev_init,
	.vfe_disable = vfe_disable,
	.vfe_enable = vfe_enable,
	.vfe_halt = vfe_halt,
	.violation_read = vfe_violation_read,
	.vfe_wm_start = vfe_wm_start,
	.vfe_wm_stop = vfe_wm_stop,
	.vfe_wm_update = vfe_wm_update,
};
