/* SPDX-License-Identifier: GPL-2.0 */
/*
 * camss-vfe-17x.h
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module v170
 *
 * Copyright (C) 2020-2021 Linaro Ltd.
 */
#ifndef QC_MSM_CAMSS_VFE_17X_H
#define QC_MSM_CAMSS_VFE_17X_H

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
#define		LENS_EN_BPC			BIT(6)
#define		LENS_EN_ABF			BIT(7)
#define		LENS_EN_ROLLOFF			BIT(8)
#define		LENS_EN_DEMOSAIC		BIT(10)
#define		LENS_EN_BLACK_LEVEL		BIT(11)
#define		LENS_EN_PDPC			BIT(13)
#define VFE_MODULE_STATS_EN			(0x044)
#define		STATS_EN_HDR_BE			BIT(0)
#define		STATS_EN_HDR_BHIST		BIT(1)
#define		STATS_EN_BF			BIT(2)
#define		STATS_EN_AWB_BG			BIT(3)
#define		STATS_EN_BHIST			BIT(4)
#define		STATS_EN_RS			BIT(5)
#define		STATS_EN_CS			BIT(6)
#define		STATS_EN_IHIST			BIT(7)
#define		STATS_EN_TINTLESS_BG		BIT(8)
#define VFE_MODULE_COLOR_EN			(0x048)
#define		COLOR_EN_COLOR_CORRECT		BIT(1)
#define		COLOR_EN_TONE_MAPPING		BIT(2)
#define		COLOR_EN_RGB_LUT		BIT(3)
#define VFE_MODULE_ZOOM_EN			(0x04c)
#define		ZOOM_EN_CST			BIT(0)
/* Scalers of luma and chroma */
#define		ZOOM_EN_SCALE_VIEW		(BIT(1) | BIT(2))
#define		ZOOM_EN_SCALE_FULL		(BIT(3) | BIT(4))
/*
 * The reduced images branch off in front of the crop of the full image and have
 * a crop of their own there. The ones in front of 1/16 and behind both serve
 * two VFEs that share an image.
 */
#define		ZOOM_EN_DS_IN_CROP		BIT(8)
#define		ZOOM_EN_DS16_IN_CROP		BIT(6)
#define		ZOOM_EN_DS_OUT_CROP(n)		BIT(7 - 2 * (n))
/* Scaler and packer of the reduced images, 0 = 1/4, 1 = 1/16 */
#define		ZOOM_EN_DS(n)			((BIT(10) | BIT(12) | BIT(14)) << (n))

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
#define		STATUS_0_CAMIF_EOF			BIT(1)
#define		STATUS_0_CAMIF_EPOCH0			BIT(2)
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

/* Defect pixel correction */
#define VFE_BPC_CFG				(0x5c4)
#define		BPC_CFG_FLAGS			GENMASK(2, 0)
#define		BPC_CFG_BLACK_LEVEL		GENMASK(14, 3)
#define VFE_BPC_RATIO_R_G			(0x5c8)
#define VFE_BPC_RATIO_B_G			(0x5cc)
#define VFE_BPC_RATIO_G_R			(0x5d0)
#define VFE_BPC_RATIO_G_B			(0x5d4)
#define VFE_BPC_OFFSET				(0x5d8)
#define		BPC_OFFSET_CROSS		GENMASK(14, 0)
#define		BPC_OFFSET_SAME			GENMASK(30, 16)
#define VFE_BPC_LIMIT				(0x5dc)
#define		BPC_LIMIT_MAX			GENMASK(6, 0)
#define		BPC_LIMIT_MIN			GENMASK(14, 8)
#define		BPC_LIMIT_THRESHOLD		GENMASK(28, 16)
/* Written along with the others, always 0 */
#define VFE_BPC_RESERVED			(0x5e0)

/* Adaptive Bayer filter */
#define VFE_ABF_CFG				(0x5e8)
#define		ABF_CFG_EN			BIT(0)
#define		ABF_CFG_BANK			BIT(1)
#define		ABF_CFG_CROSS_PLANE		BIT(2)
#define		ABF_CFG_DISTANCE_NEAR(p)	(GENMASK(14, 12) << ((p) * 8))
#define		ABF_CFG_DISTANCE_MID(p)		(GENMASK(17, 16) << ((p) * 8))
#define		ABF_CFG_DISTANCE_FAR(p)		(GENMASK(19, 18) << ((p) * 8))
#define VFE_ABF_PRESERVE(n)			(0x5f4 + (n) * 4)
/* Strength by the distance from the centre of the lens, in four parts */
#define VFE_ABF_RADIAL_CENTER			(0x604)
#define VFE_ABF_RADIAL_R2_INIT			(0x608)
#define VFE_ABF_RADIAL_ANCHOR(n)		(0x60c + (n) * 4)
#define VFE_ABF_RADIAL_SEGMENT(p, n)		(0x614 + (p) * 0x10 + (n) * 4)
#define		ABF_RADIAL_BASE			GENMASK(7, 0)
#define VFE_ABF_RADIAL_R2_SHIFT			(0x634)
#define VFE_ABF_EDGE_0				(0x638)
#define VFE_ABF_EDGE_1				(0x63c)
#define		ABF_EDGE_1_BLACK_LEVEL		GENMASK(19, 8)
#define VFE_ABF_ACTIVITY			(0x640)
#define		ABF_ACTIVITY_START		GENMASK(9, 0)
#define		ABF_ACTIVITY_RANGE		GENMASK(25, 16)
#define VFE_ABF_STRENGTH(p)			(0x644 + (p) * 4)
#define		ABF_STRENGTH_LOW		GENMASK(8, 0)
#define		ABF_STRENGTH_SLOPE		GENMASK(21, 12)
#define		ABF_STRENGTH_SHIFT		GENMASK(27, 24)

#define VFE_BLACK_LEVEL_CFG			(0x6b0)
#define		BLACK_LEVEL_CFG_OFFSET		GENMASK(13, 0)
#define		BLACK_LEVEL_CFG_GAIN		GENMASK(31, 15)
#define VFE_BLACK_LEVEL_THR_0			(0x6b4)
#define VFE_BLACK_LEVEL_THR_1			(0x6b8)

#define VFE_ROLLOFF_CFG				(0x6bc)
#define		ROLLOFF_CFG_BANK		BIT(16)
#define		ROLLOFF_CFG_LAST_COLUMN		GENMASK(23, 18)
#define		ROLLOFF_CFG_LAST_ROW		GENMASK(29, 24)
/* Mesh cells, in pixels of one Bayer channel */
#define VFE_ROLLOFF_GRID_CFG_0			(0x6c0)
#define		ROLLOFF_GRID_0_CELL_W		GENMASK(10, 0)
#define		ROLLOFF_GRID_0_CELL_H		GENMASK(25, 16)
/* Subdivision of the cells for the bicubic interpolation */
#define VFE_ROLLOFF_GRID_CFG_1			(0x6c4)
#define		ROLLOFF_GRID_1_SUB_H		GENMASK(9, 0)
#define		ROLLOFF_GRID_1_DELTA_Y		GENMASK(28, 12)
#define		ROLLOFF_GRID_1_SUBDIV		GENMASK(31, 30)
#define VFE_ROLLOFF_GRID_CFG_2			(0x6c8)
#define		ROLLOFF_GRID_2_SUB_W		GENMASK(10, 0)
#define		ROLLOFF_GRID_2_DELTA_X		GENMASK(28, 12)
/* The same three for the right half of a frame split between two VFEs */
#define VFE_ROLLOFF_RIGHT_GRID_CFG_0		(0x6cc)
#define VFE_ROLLOFF_RIGHT_GRID_CFG_1		(0x6d0)
#define VFE_ROLLOFF_RIGHT_GRID_CFG_2		(0x6d4)
/* Position of the first pixel in the mesh */
#define VFE_ROLLOFF_STRIPE_CFG_0		(0x6d8)
#define		ROLLOFF_STRIPE_0_COLUMN		GENMASK(5, 0)
#define		ROLLOFF_STRIPE_0_ROW		GENMASK(11, 6)
#define		ROLLOFF_STRIPE_0_Y_DELTA	GENMASK(31, 12)
#define VFE_ROLLOFF_STRIPE_CFG_1		(0x6dc)
#define		ROLLOFF_STRIPE_1_X		GENMASK(10, 0)
#define		ROLLOFF_STRIPE_1_Y		GENMASK(21, 12)
#define		ROLLOFF_STRIPE_1_SUB_X		GENMASK(26, 24)
#define		ROLLOFF_STRIPE_1_SUB_Y		GENMASK(30, 28)
#define VFE_ROLLOFF_RIGHT_STRIPE_CFG_0		(0x6e0)
#define VFE_ROLLOFF_RIGHT_STRIPE_CFG_1		(0x6e4)

#define VFE_DEMOSAIC_CFG			(0x6f8)
#define VFE_WB_GAIN_0				(0x6fc)
#define VFE_WB_GAIN_1				(0x700)
#define VFE_WB_OFFSET_0				(0x704)
#define VFE_WB_OFFSET_1				(0x708)
#define VFE_DEMOSAIC_CLASSIFIER_CFG		(0x71c)
#define VFE_DEMOSAIC_INTERP_CFG			(0x720)
/* Rows and columns in the order G, B, R */
#define VFE_COLOR_CORRECT_C(n)			(0x760 + (n) * 4)
#define VFE_COLOR_CORRECT_OFFSET(n)		(0x784 + (n) * 4)
#define VFE_COLOR_CORRECT_SHIFT			(0x790)
#define VFE_TONE_MAPPING_CFG			(0x794)
#define VFE_RGBLUT_CFG				(0x798)

/* Scalers of the outputs, chroma follows luma */
#define VFE_VIEW_SCALE				(0x9ac)
#define VFE_FULL_SCALE				(0xa3c)
#define		SCALE_CHROMA			(0x2c)
/* Registers relative to these */
#define SCALE_CFG				(0x00)
#define		SCALE_CFG_H_EN			BIT(0)
#define		SCALE_CFG_V_EN			BIT(1)
#define SCALE_H					(0x04)
#define SCALE_V					(0x18)
/* Registers relative to SCALE_H and SCALE_V */
#define SCALE_SIZE				(0x00)
#define		SCALE_SIZE_IN			GENMASK(13, 0)
#define		SCALE_SIZE_OUT			GENMASK(29, 16)
#define SCALE_PHASE				(0x04)
#define SCALE_STRIPE_0				(0x08)
#define SCALE_STRIPE_1				(0x0c)
#define SCALE_PAD				(0x10)

/*
 * Inputs of the statistics. AWB_BG has none here, it is always behind the lens
 * shading correction. What STATS_INPUT_FIXED does is not known. The fields of
 * CS and IHIST are not tested, these blocks are not in use. Those of RS and
 * HDR_BHIST have not been checked on the device.
 */
#define VFE_STATS_INPUT_CFG			(0xaac)
#define		STATS_INPUT_HDR_BE_FIELD	GENMASK(1, 0)	/* not tested */
#define		STATS_INPUT_HDR_BE_CORRECTED	BIT(3)
#define		STATS_INPUT_BHIST_UNIFORM	BIT(4)	/* bins of the same size */
#define		STATS_INPUT_FIXED		BIT(6)
#define		STATS_INPUT_RS_CHANNEL		BIT(8)
#define		STATS_INPUT_RS_SHIFT		GENMASK(12, 9)
#define		STATS_INPUT_CS_SHIFT		GENMASK(17, 14)
#define		STATS_INPUT_HDR_BHIST_FIELD	GENMASK(19, 18)
#define		STATS_INPUT_HDR_BHIST_CHANNEL	BIT(20)
#define		STATS_INPUT_BHIST_CHANNEL	GENMASK(23, 21)
#define		STATS_INPUT_IHIST_CHANNEL	GENMASK(25, 24)
#define		STATS_INPUT_IHIST_SHIFT		GENMASK(31, 28)

/* Grid statistics */
#define VFE_STATS_HDR_BE			(0xab8)
#define VFE_STATS_HDR_BE_Y_CFG			(0xc0c)
#define VFE_STATS_HDR_BE_CFG			(0xc98)
#define VFE_STATS_TINTLESS_BG			(0xbac)
#define VFE_STATS_TINTLESS_BG_Y_CFG		(0xc10)
#define VFE_STATS_TINTLESS_BG_CFG		(0xcac)
#define VFE_STATS_AWB_BG			(0xbc8)
#define VFE_STATS_AWB_BG_Y_CFG			(0xc14)
#define VFE_STATS_AWB_BG_CFG			(0xcb0)
/* Registers relative to those of the three grids above */
#define GRID_STATS_OFFSET			(0x00)
#define		GRID_STATS_OFFSET_X		GENMASK(12, 0)
#define		GRID_STATS_OFFSET_Y		GENMASK(29, 16)
#define GRID_STATS_COUNT			(0x04)
#define		GRID_STATS_COUNT_X		GENMASK(7, 0)
#define		GRID_STATS_COUNT_Y		GENMASK(22, 16)
#define GRID_STATS_SIZE				(0x08)
#define		GRID_STATS_SIZE_W		GENMASK(8, 0)
#define		GRID_STATS_SIZE_H		GENMASK(25, 16)
#define GRID_STATS_MAX(n)			(0x0c + (n) * 4)
#define GRID_STATS_MIN(n)			(0x14 + (n) * 4)
#define		GRID_STATS_LEVEL_LO		GENMASK(13, 0)
#define		GRID_STATS_LEVEL_HI		GENMASK(29, 16)
#define		GRID_STATS_CFG_FIXED		(0xffff00)

/* Focus statistics */
#define VFE_STATS_BF_CFG			(0xae4)
#define		BF_CFG_LUMA_INPUT		BIT(3)
#define		BF_CFG_H_FIR			BIT(8)
#define		BF_CFG_H_IIR			BIT(9)
#define		BF_CFG_V_IIR			BIT(13)
#define		BF_CFG_ROI_BANK			BIT(16)
#define VFE_STATS_BF_LUMA_0			(0xae8)
#define VFE_STATS_BF_LUMA_1			(0xaec)
#define VFE_STATS_BF_H_FIR(n)			(0xaf0 + (n) * 4)
#define VFE_STATS_BF_H_IIR(n)			(0xb00 + (n) * 4)
#define VFE_STATS_BF_V_IIR_0(n)			(0xb40 + (n) * 4)
#define VFE_STATS_BF_SHIFT			(0xb4c)
#define VFE_STATS_BF_H_CORING(n)		(0xb50 + (n) * 4)
#define VFE_STATS_BF_V_CORING(n)		(0xb78 + (n) * 4)
#define VFE_STATS_BF_H_GAIN			(0xb8c)
#define VFE_STATS_BF_V_GAIN			(0xb90)
#define VFE_STATS_BF_SCALE(n)			(0xb94 + (n) * 4)
#define VFE_STATS_BF_V_IIR_1(n)			(0xc9c + (n) * 4)
#define VFE_STATS_BF_WINDOW_0			(0xca4)
#define VFE_STATS_BF_WINDOW_1			(0xca8)

/* Histogram */
#define VFE_STATS_BHIST_OFFSET			(0xbe4)
#define VFE_STATS_BHIST_COUNT			(0xbe8)

/* Colour histogram */
#define VFE_STATS_HDR_BHIST_OFFSET		(0xad4)
#define		HDR_BHIST_OFFSET_X		GENMASK(12, 0)
#define		HDR_BHIST_OFFSET_Y		GENMASK(29, 16)
#define VFE_STATS_HDR_BHIST_COUNT		(0xad8)
#define		HDR_BHIST_COUNT_X		GENMASK(11, 0)
#define		HDR_BHIST_COUNT_Y		GENMASK(28, 16)

/* Row sums, the horizontal values are in pixels of one Bayer channel */
#define VFE_STATS_RS_OFFSET			(0xbec)
#define		RS_OFFSET_X			GENMASK(12, 0)
#define		RS_OFFSET_Y			GENMASK(29, 16)
#define VFE_STATS_RS_COUNT			(0xbf0)
#define		RS_COUNT_X			GENMASK(3, 0)
#define		RS_COUNT_Y			GENMASK(25, 16)
#define VFE_STATS_RS_SIZE			(0xbf4)
#define		RS_SIZE_W			GENMASK(12, 0)
#define		RS_SIZE_H			GENMASK(19, 16)
#define RS_SAMPLE_BITS				12
#define RS_SUM_BITS				16

#define VFE_DMI_CFG				(0xc24)
#define		VFE_DMI_CFG_AUTO_INC		BIT(8)
#define VFE_DMI_ADDR				(0xc28)
#define VFE_DMI_DATA_HI				(0xc2c)
#define VFE_DMI_DATA_LO				(0xc30)

/* Correction of phase detection pixels */
#define VFE_PDPC_CFG				(0xcb4)
#define		PDPC_CFG_EN			BIT(0)
#define		PDPC_CFG_BLACK_LEVEL		GENMASK(19, 8)
/* Ratio of the exposures for sensors with interleaved ones: Q10, inverse Q8 */
#define VFE_PDPC_EXPOSURE_RATIO			(0xcb8)
#define		PDPC_EXPOSURE_RATIO_ONE		(0x400 << 16 | 0x100)
#define VFE_PDPC_LIMIT				(0xcbc)
#define		PDPC_LIMIT_MAX			GENMASK(7, 0)
#define		PDPC_LIMIT_MIN			GENMASK(15, 8)
#define VFE_PDPC_PHASE_OFFSET			(0xcc0)
#define VFE_PDPC_NOISE_OFFSET			(0xcc4)
#define VFE_PDPC_RATIO_R_G			(0xcc8)
#define VFE_PDPC_RATIO_B_G			(0xccc)
#define VFE_PDPC_RATIO_G_R			(0xcd0)
#define VFE_PDPC_RATIO_G_B			(0xcd4)
#define VFE_PDPC_START				(0xcd8)
#define VFE_PDPC_END				(0xcdc)

/* LUTs exist twice, the second bank is selected in the block using it */
#define		DMI_BLACK_LUT(bank)		(9 + (bank))
#define		DMI_PDPC_MAP			(11)
#define		DMI_ABF_CURVE(bank)		(12 + (bank))
#define		DMI_ROLLOFF_GR_R(bank)		(14 + (bank) * 4)
#define		DMI_ROLLOFF_GB_B(bank)		(15 + (bank) * 4)
#define		DMI_TONE_MAPPING(bank)		(24 + (bank))
#define		DMI_RGBLUT_G(bank)		(26 + (bank))
#define		DMI_RGBLUT_B(bank)		(28 + (bank))
#define		DMI_RGBLUT_R(bank)		(30 + (bank))
#define		DMI_BF_ROI(bank)		(64 + (bank))

#define VFE_CAMIF_RAW_CROP_WIDTH_CFG		(0xce4)
#define VFE_CAMIF_RAW_CROP_HEIGHT_CFG		(0xce8)

/* Reduced images, 0 = 1/4 of the output, 1 = 1/16 */
#define VFE_DS_Y_CFG(n)				(0xd60 + (n) * 0x10)
#define		DS_CFG_FIXED(n)			((n) ? 0xf00 : 0x300)
#define		DS_CFG_HEIGHT			GENMASK(29, 16)
#define VFE_DS_COEFF(n)				(0xd64 + (n) * 0x10)
#define		DS_COEFF_VAL			(144 << 20 | 91 << 10 | 125)
#define VFE_DS_C_CFG(n)				(0xd68 + (n) * 0x10)
#define VFE_DS_PACKER_CFG(n)			(0xd6c + (n) * 0x10)
/* Crop of the scaled image for them, chroma follows luma as below */
#define VFE_DS_IN_CROP				(0xd84)

/* Crop, rounding and clamping of the outputs, chroma follows luma */
#define VFE_DS_OUT(n)				(0xd8c + (n) * 0x40)
#define VFE_FULL_OUT				(0xe0c)
#define VFE_VIEW_OUT				(0xe4c)
#define		OUT_CHROMA			(0x20)
/* Registers relative to these */
#define OUT_CFG					(0x00)
#define		OUT_CFG_VAL			(0xe00)
#define OUT_CROP				(0x04)
#define OUT_CLAMP				(0x0c)
#define		OUT_CLAMP_MAX			GENMASK(29, 20)
#define OUT_ROUND				(0x10)
#define		OUT_ROUND_CHROMA		BIT(0)
#define		OUT_ROUND_FIXED			GENMASK(2, 1)
#define		OUT_ROUND_DROP_BITS		GENMASK(5, 3)
/* Registers relative to a crop */
#define CROP_LINE				(0x00)
#define CROP_PIXEL				(0x04)
#define		CROP_FIRST			GENMASK(31, 16)
#define		CROP_LAST			GENMASK(15, 0)

#define VFE_DSP_TO_SEL				(0xf00)
/* Rows Y, Cb, Cr, columns G, B, R */
#define VFE_COLOR_XFORM_CH(row, n)		(0xf30 + (row) * 0x10 + (n) * 4)

#define VFE_BUS_WM_CGC_OVERRIDE			(0x200c)
#define		WM_CGC_OVERRIDE_ALL		(0xFFFFF)

#define VFE_BUS_COMP_GRP_MASK(n)		(0x2010 + (n) * 4)
#define		COMP_GRP_0_PIX_MASK		GENMASK(VFE_WM_DS16, VFE_WM_FULL_Y)
#define		COMP_GRP_1_VIEW_MASK		GENMASK(VFE_WM_VIEW_C, VFE_WM_VIEW_Y)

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
#define		STATUS1_WM_STATS			GENMASK(19, 11)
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
/* Write masters of composite groups with STATUS0_COMP_ERROR and _OVERWRITE */
#define VFE_BUS_COMP_ERROR_STATUS		(0x206c)
#define VFE_BUS_COMP_OVERWRITE_STATUS		(0x2070)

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
#define		PACKER_FMT_PLAIN_128		(0x0)
#define		PACKER_FMT_PLAIN_16_10BPP	(0x2)
#define		PACKER_FMT_PLAIN_16_16BPP	(0x5)
#define		PACKER_FMT_PLAIN_8_LSB_MSB_10	(0xe)
#define		PACKER_FMT_PLAIN_8_SWAP_EVEN_ODD (0xf)

#define		PACKER_FMT_PLAIN_64		(0xa)

#define VFE_BUS_WM_STRIDE(n)			(0x2228 + (n) * 0x100)
#define		WM_STRIDE_DEFAULT_STRIDE	(0xFF01)

#define VFE_BUS_WM_UBWC_MODE_CFG_0(n)		(0x2244 + (n) * 0x100)
#define VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(n)	(0x2248 + (n) * 0x100)
#define VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(n)	(0x224c + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PERIOD(n)		(0x2250 + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PATTERN(n)		(0x2254 + (n) * 0x100)
#define VFE_BUS_WM_FRAME_INC(n)			(0x2258 + (n) * 0x100)
#define VFE_BUS_WM_BURST_LIMIT(n)		(0x225c + (n) * 0x100)

#endif /* QC_MSM_CAMSS_VFE_17X_H */
