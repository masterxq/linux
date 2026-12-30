/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qualcomm JPEG encoder, version 4.2.0 - registers
 *
 * Based on the SM8250 JPEG encoder driver by Atanas Filipov,
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */
#ifndef __JPEG_ENC_REGS_H__
#define __JPEG_ENC_REGS_H__

#include <linux/bits.h>

#define JPEG_HW_VERSION				0x000
#define JPEG_RESET_CMD				0x008
#define   JPEG_RESET_CMD_FE			BIT(0)
#define   JPEG_RESET_CMD_WE			BIT(1)
#define   JPEG_RESET_CMD_ENCODER		BIT(4)
#define   JPEG_RESET_CMD_SCALE			BIT(7)
#define   JPEG_RESET_CMD_REGISTER		BIT(13)
#define   JPEG_RESET_CMD_MISR			BIT(16)
#define   JPEG_RESET_CMD_CORE			BIT(17)
#define JPEG_CORE_CFG				0x00c
#define   JPEG_CORE_CFG_FE_EN			BIT(0)
#define   JPEG_CORE_CFG_WE_EN			BIT(1)
#define   JPEG_CORE_CFG_ENC_EN			BIT(4)
#define   JPEG_CORE_CFG_TESTBUS_EN		BIT(19)
#define   JPEG_CORE_CFG_MODE			BIT(24)
#define JPEG_HW_CMD				0x010
#define   JPEG_HW_CMD_START			BIT(0)
#define   JPEG_HW_CMD_STOP			BIT(1)
#define   JPEG_HW_CMD_CLEAR_RD_QUEUES		GENMASK(6, 4)
#define   JPEG_HW_CMD_CLEAR_WR_QUEUES		GENMASK(10, 8)
#define JPEG_IRQ_MASK				0x018
#define JPEG_IRQ_CLEAR				0x01c
#define JPEG_IRQ_STATUS				0x020
#define   JPEG_IRQ_DONE				BIT(0)
#define   JPEG_IRQ_ERRORS			(BIT(29) | GENMASK(26, 19))
#define   JPEG_IRQ_RESET_ACK			BIT(28)

/* Fetch engine */
#define JPEG_FE_CFG				0x024
#define   JPEG_FE_CFG_BURST_LENGTH		GENMASK(7, 4)
#define   JPEG_FE_CFG_FORMAT			GENMASK(9, 8)
#define   JPEG_FE_CFG_FORMAT_SEMIPLANAR		1
/* The component Cr comes first */
#define   JPEG_FE_CFG_CRCB			BIT(12)
/* Repeat the last line up to the end of the last block */
#define   JPEG_FE_CFG_BOTTOM_PAD_EN		BIT(13)
#define   JPEG_FE_CFG_PLANE_EN(n)		BIT(16 + (n))
#define   JPEG_FE_CFG_SIXTEEN_MCU_EN		BIT(21)
#define   JPEG_FE_CFG_MAL_BOUNDARY		GENMASK(26, 24)
#define   JPEG_FE_CFG_MAL_EN			BIT(27)
#define JPEG_FE_ADDR(n)				(0x038 + 0xc * (n))
#define JPEG_FE_OFFSET(n)			(0x03c + 0xc * (n))
#define JPEG_FE_SIZE(n)				(0x060 + 0x8 * (n))
#define   JPEG_FE_SIZE_WIDTH			GENMASK(15, 0)
#define   JPEG_FE_SIZE_HEIGHT			GENMASK(31, 16)
#define JPEG_FE_STRIDE(n)			((n) == 2 ? 0x08c : \
						 0x064 + 0x8 * (n))
#define JPEG_FE_HINIT(n)			(0x074 + 0x4 * (n))
#define JPEG_FE_VINIT(n)			(0x080 + 0x4 * (n))
#define JPEG_FE_BOTTOM_PAD			0x2e8

/* Write engine */
#define JPEG_WE_CFG				0x0c0
#define   JPEG_WE_CFG_BURST_LENGTH		GENMASK(7, 4)
#define   JPEG_WE_CFG_CRCB			BIT(12)
#define   JPEG_WE_CFG_PLANE_EN(n)		BIT(16 + (n))
#define   JPEG_WE_CFG_MAL_BOUNDARY		GENMASK(26, 24)
#define   JPEG_WE_CFG_POP_BUFFER_ON_EOS		BIT(28)
#define JPEG_WE_ADDR(n)				(0x0cc + 0x4 * (n))
#define JPEG_WE_SIZE(n)				(0x0e8 + 0x4 * (n))
#define JPEG_WE_STRIDE(n)			(0x0f4 + 0x4 * (n))
#define JPEG_WE_HINIT(n)			(0x100 + 0x4 * (n))
#define JPEG_WE_VINIT(n)			(0x10c + 0x4 * (n))
#define JPEG_WE_HSTEP(n)			(0x118 + 0x4 * (n))
#define JPEG_WE_VSTEP(n)			(0x124 + 0x4 * (n))
#define JPEG_WE_BLOCKS(n)			(0x130 + 0x4 * (n))
#define   JPEG_WE_BLOCKS_PER_COLUMN		GENMASK(15, 0)
#define   JPEG_WE_BLOCKS_PER_ROW		GENMASK(31, 16)

/* Encoder */
#define JPEG_ENC_CFG				0x13c
#define   JPEG_ENC_CFG_FORMAT			GENMASK(2, 0)
#define   JPEG_ENC_CFG_FORMAT_420		3
/* Append the marker for the end of the image */
#define   JPEG_ENC_CFG_APPLY_EOI		BIT(7)
#define JPEG_ENC_IMAGE_SIZE			0x140
#define   JPEG_ENC_IMAGE_SIZE_COLUMNS		GENMASK(15, 0)
#define   JPEG_ENC_IMAGE_SIZE_ROWS		GENMASK(31, 16)
#define JPEG_ENC_OUT_SIZE			0x180
#define   JPEG_ENC_OUT_SIZE_BYTES		GENMASK(28, 0)

#define JPEG_SCALE_HSTEP(n)			(0x27c + 0x4 * (n))
#define JPEG_SCALE_VSTEP(n)			(0x28c + 0x4 * (n))
#define   JPEG_SCALE_STEP_ONE			BIT(21)

/* Access to the quantization tables */
#define JPEG_DMI_CFG				0x298
#define   JPEG_DMI_CFG_MEMORY			GENMASK(3, 0)
#define   JPEG_DMI_CFG_MEMORY_QUANTIZATION	1
#define   JPEG_DMI_CFG_AUTO_INCREMENT		BIT(4)
#define JPEG_DMI_ADDR				0x29c
#define JPEG_DMI_DATA				0x2a0

#endif /* __JPEG_ENC_REGS_H__ */
