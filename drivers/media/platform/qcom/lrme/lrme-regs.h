/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qualcomm Titan 170 LRME - registers
 *
 * Based on the camera driver of the msm-4.9 kernel,
 * Copyright (c) 2017-2018, The Linux Foundation. All rights reserved.
 */
#ifndef __LRME_REGS_H__
#define __LRME_REGS_H__

#include <linux/bits.h>

/* Core */
#define LRME_HW_VERSION				0x000
#define LRME_MODULE_CFG				0x060
#define   LRME_MODULE_CFG_EN			BIT(0)
#define   LRME_MODULE_CFG_DEFAULT		(BIT(13) | BIT(10))
/* What the search covers around the position of a block and between blocks */
#define LRME_RANGE_STEP				0x068
#define   LRME_RANGE_STEP_RANGE_X		GENMASK(3, 0)
#define   LRME_RANGE_STEP_RANGE_Y		GENMASK(7, 4)
#define   LRME_RANGE_STEP_STEP_X		GENMASK(11, 8)
#define   LRME_RANGE_STEP_STEP_Y		GENMASK(15, 12)
#define LRME_OFFSET				0x06c
/* A block with more difference (SAD) than this has no match */
#define LRME_MAX_ALLOWED_SAD			0x070
/* A block with less structure (mean absolute deviation) is not searched */
#define LRME_MIN_ALLOWED_TARGET_MAD		0x074
#define LRME_MEANINGFUL_SAD_DIFF		0x078
#define LRME_MIN_SAD_DIFF_DENOM			0x07c
/* Weight of the second best match by its distance to the best one */
#define LRME_ROBUSTNESS_DIST_MAP(n)		(0x080 + 4 * (n))
#define   LRME_ROBUSTNESS_DIST_MAP_NUM		8
#define LRME_DS_CROP_HORIZONTAL			0x0a0
#define LRME_DS_CROP_VERTICAL			0x0a4
#define LRME_MODULE_FORMAT			0x0a8
#define   LRME_MODULE_FORMAT_REFERENCE		GENMASK(1, 0)
#define   LRME_MODULE_FORMAT_TARGET		GENMASK(5, 4)
#define     LRME_MODULE_FORMAT_PD10		0
/* Position and difference of each block after its vector */
#define   LRME_MODULE_FORMAT_EXTENDED		BIT(8)
#define LRME_TARGET_UNPACKER			0x0ac
#define   LRME_TARGET_UNPACKER_WIDTH		GENMASK(14, 4)
#define LRME_REFERENCE_UNPACKER			0x0b0
#define   LRME_REFERENCE_UNPACKER_WIDTH		GENMASK(12, 4)
#define LRME_SW_OVERRIDE			0x0b4
#define LRME_TARGET_HEIGHT			0x0b8
#define LRME_REFERENCE_HEIGHT			0x0bc

/* Read clients */
#define LRME_RD_SW_RESET			0x208
#define LRME_RD_IRQ_MASK			0x210
#define LRME_RD_IRQ_CLEAR			0x214
#define LRME_RD_IRQ_CMD				0x218
#define LRME_RD_IRQ_STATUS			0x21c
#define LRME_RD_CMD				0x220
#define   LRME_RD_CMD_GO			BIT(0)
#define LRME_RD_CLIENT(n)			(0x250 + 0xa0 * (n))
#define   LRME_RD_CORE_CFG			0x00
#define     LRME_RD_CORE_CFG_EN			BIT(0)
#define   LRME_RD_ADDR_IMAGE			0x08
#define   LRME_RD_BUFFER_SIZE			0x0c
#define     LRME_RD_BUFFER_SIZE_WIDTH		GENMASK(15, 0)
#define     LRME_RD_BUFFER_SIZE_HEIGHT		GENMASK(31, 16)
#define   LRME_RD_STRIDE			0x10
#define   LRME_RD_UNPACK_CFG			0x14
#define     LRME_RD_UNPACK_CFG_PD10		0

/* Write clients */
#define LRME_WR_COMPOSITE_MASK			0x510
#define LRME_WR_IRQ_MASK_0			0x544
#define LRME_WR_IRQ_MASK_1			0x548
#define LRME_WR_IRQ_CLEAR_0			0x550
#define LRME_WR_IRQ_CLEAR_1			0x554
#define LRME_WR_IRQ_STATUS_0			0x55c
#define   LRME_WR_IRQ_REG_UPDATE		BIT(1)
#define LRME_WR_IRQ_STATUS_1			0x560
#define LRME_WR_IRQ_CMD				0x568
#define LRME_WR_CLIENT(n)			(0x700 + 0x100 * (n))
#define   LRME_WR_CFG				0x08
#define     LRME_WR_CFG_EN			BIT(0)
#define   LRME_WR_ADDR_IMAGE			0x14
#define   LRME_WR_BUFFER_WIDTH			0x1c
#define   LRME_WR_BUFFER_HEIGHT			0x20
#define   LRME_WR_PACKER_CFG			0x24
#define     LRME_WR_PACKER_CFG_PLAIN16		5
#define   LRME_WR_STRIDE			0x28

/* Top */
#define LRME_TOP_RESET				0x908
#define   LRME_TOP_RESET_HW			BIT(0)
#define LRME_TOP_IRQ_STATUS			0x90c
#define   LRME_TOP_IRQ_RESET_DONE		BIT(0)
#define   LRME_TOP_IRQ_ERROR			BIT(3)
#define   LRME_TOP_IRQ_IDLE			BIT(4)
#define LRME_TOP_IRQ_MASK			0x910
#define LRME_TOP_IRQ_CLEAR			0x914
#define LRME_TOP_IRQ_CMD			0x91c
#define   LRME_IRQ_CMD_CLEAR			BIT(0)
#define LRME_TOP_VIOLATION_STATUS		0x924

enum lrme_rd_client {
	LRME_RD_TARGET,
	LRME_RD_REFERENCE,
};

enum lrme_wr_client {
	/* The target reduced to half of its size */
	LRME_WR_REDUCED,
	LRME_WR_VECTORS,
};

/* Settings that do not depend on the image */
#define LRME_BLOCK_WIDTH			12
#define LRME_BLOCK_HEIGHT			8
#define LRME_RANGE_X				12
#define LRME_RANGE_Y				8
#define LRME_MAX_SAD				1200
#define LRME_MIN_TARGET_MAD			96
#define LRME_SAD_DIFF				5
#define LRME_SAD_DIFF_DENOM			384
#define LRME_DIST_WEIGHT_NEAREST		0
#define LRME_DIST_WEIGHT			128

#endif
