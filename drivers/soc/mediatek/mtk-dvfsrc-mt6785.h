/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6785 DVFSRC registers and start configuration.
 *
 * Register names and initial values follow the MediaTek vendor kernel (GPL-2.0). Bits that are not
 * described there are written as a whole register value.
 */

#ifndef __SOC_MEDIATEK_MTK_DVFSRC_MT6785_H
#define __SOC_MEDIATEK_MTK_DVFSRC_MT6785_H

#include <linux/bits.h>
#include <linux/types.h>

/*
 * DVFSRC_BASIC_CONTROL: bit 0 enables the request collector, bit 8 the output to the SPM, bits 14
 * and 15 force the current and the target level from CURRENT_FORCE and TARGET_FORCE. The other
 * bits of the start values (0x75990000 and bits 1, 3, 6) are not described.
 */
#define MT6785_DVFSRC_BASIC_CONTROL		0x000
#define MT6785_DVFSRC_EN			BIT(0)
#define MT6785_DVFSRC_OUT_EN			BIT(8)
#define MT6785_DVFSRC_FORCE_EN_CUR		BIT(14)
#define MT6785_DVFSRC_FORCE_EN_TAR		BIT(15)

/*
 * Software request registers. SW_REQ1 belongs to the SPM, SW_REQ2 to the power model of the CPU
 * memory manager, SW_REQ3 to the kernel. Fields: EMI level 2:0, Vcore level 6:4, DRAM level 14:12;
 * level 0 is the lowest.
 */
#define MT6785_DVFSRC_SW_REQ1			0x004
#define MT6785_DVFSRC_SW_REQ2			0x008
#define MT6785_DVFSRC_SW_REQ3			0x00c
#define MT6785_DVFSRC_SW_REQ_EMI		GENMASK(2, 0)
#define MT6785_DVFSRC_SW_REQ_VCORE		GENMASK(6, 4)
#define MT6785_DVFSRC_SW_REQ_DRAM		GENMASK(14, 12)

/* DVFSRC_VCORE_REQUEST: Vcore level requested for the SCP in 14:12 */
#define MT6785_DVFSRC_VCORE_REQUEST		0x06c
#define MT6785_DVFSRC_VCORE_REQUEST_SCP		GENMASK(14, 12)
#define MT6785_DVFSRC_VCORE_REQUEST4		0x078

/* Interrupts: bit 1 request timeout, bit 2 level change */
#define MT6785_DVFSRC_INT			0x0c4
#define MT6785_DVFSRC_INT_EN			0x0c8
#define MT6785_DVFSRC_INT_CLR			0x0cc
#define MT6785_DVFSRC_INT_TIMEOUT		BIT(1)
#define MT6785_DVFSRC_INT_LEVEL			BIT(2)

#define MT6785_DVFSRC_TIMEOUT_NEXTREQ		0x0f8

/* (Vcore, DRAM) pair of each level, two levels per register */
#define MT6785_DVFSRC_LEVEL_LABEL_0_1		0x100
#define MT6785_DVFSRC_LEVEL_LABEL_2_3		0x104
#define MT6785_DVFSRC_LEVEL_LABEL_4_5		0x108
#define MT6785_DVFSRC_LEVEL_LABEL_6_7		0x10c
#define MT6785_DVFSRC_LEVEL_LABEL_8_9		0x110
#define MT6785_DVFSRC_LEVEL_LABEL_10_11		0x114
#define MT6785_DVFSRC_LEVEL_LABEL_12_13		0x118
#define MT6785_DVFSRC_LEVEL_LABEL_14_15		0x11c

/*
 * Software bandwidth requests in units of 100 MB/s, 8 bits each. The DVFSRC adds SW_BW_0..4 and
 * compares the sum with DDR_QOS0..6.
 */
#define MT6785_DVFSRC_SW_BW(n)			(0x260 + 4 * (n))
#define MT6785_DVFSRC_SW_BW_MAX			0xff
/* Enables of the bandwidth inputs (software, EMI monitor, ...), bits not described */
#define MT6785_DVFSRC_QOS_EN			0x280
/* Hard real-time bandwidth in units of 30 MB/s, 10 bits, compared with HRT_HIGH/HRT_LOW */
#define MT6785_DVFSRC_ISP_HRT			0x290
#define MT6785_DVFSRC_ISP_HRT_MAX		0x3ff
#define MT6785_DVFSRC_EMI_MON_DEBOUNCE_TIME	0x308

#define MT6785_DVFSRC_95MD_SCEN_BW0_T		0x534
#define MT6785_DVFSRC_95MD_SCEN_BW1_T		0x538
#define MT6785_DVFSRC_95MD_SCEN_BW2_T		0x53c
#define MT6785_DVFSRC_95MD_SCEN_BW3_T		0x540
#define MT6785_DVFSRC_95MD_SCEN_BW4		0x544

#define MT6785_DVFSRC_DDR_REQUEST		0xa00
#define MT6785_DVFSRC_DDR_REQUEST3		0xa08
#define MT6785_DVFSRC_DDR_REQUEST5		0xa10
#define MT6785_DVFSRC_DDR_REQUEST7		0xa18
#define MT6785_DVFSRC_DDR_QOS0			0xa34
#define MT6785_DVFSRC_DDR_QOS1			0xa38
#define MT6785_DVFSRC_DDR_QOS2			0xa3c
#define MT6785_DVFSRC_DDR_QOS3			0xa40
#define MT6785_DVFSRC_DDR_QOS4			0xa44

/* Modem hard real-time bandwidth tables */
#define MT6785_DVFSRC_HRT_REQ_UNIT		0xa60
#define MT6785_DVFSRC_HRT_REQ_MD_URG		0xa64
#define MT6785_DVFSRC_HRT_REQ_MD_BW(n)		(0xa68 + 4 * (n))	/* n = 0..7 */
#define MT6785_DVFSRC_HRT1_REQ_MD_BW(n)		(0xa88 + 4 * (n))	/* n = 0..7 */
#define MT6785_DVFSRC_HRT_REQ_MD_BW_8		0xaa8
#define MT6785_DVFSRC_HRT_REQ_MD_BW_9		0xaac
#define MT6785_DVFSRC_HRT_REQ_MD_BW_10		0xab0
#define MT6785_DVFSRC_HRT1_REQ_MD_BW_8		0xab4
#define MT6785_DVFSRC_HRT1_REQ_MD_BW_9		0xab8
#define MT6785_DVFSRC_HRT1_REQ_MD_BW_10		0xabc
#define MT6785_DVFSRC_HRT_REQUEST		0xac4
#define MT6785_DVFSRC_HRT_HIGH_2		0xac8
#define MT6785_DVFSRC_HRT_HIGH_1		0xacc
#define MT6785_DVFSRC_HRT_HIGH			0xad0
#define MT6785_DVFSRC_HRT_LOW_2			0xad4
#define MT6785_DVFSRC_HRT_LOW_1			0xad8
#define MT6785_DVFSRC_HRT_LOW			0xadc
#define MT6785_DVFSRC_DDR_ADD_REQUEST		0xae0
#define MT6785_DVFSRC_LAST			0xae4

#define MT6785_DVFSRC_DDR_REQUEST8		0xcf4
#define MT6785_DVFSRC_DDR_QOS5			0xd18
#define MT6785_DVFSRC_DDR_QOS6			0xd1c
#define MT6785_DVFSRC_HRT_HIGH_3		0xd38
#define MT6785_DVFSRC_HRT_LOW_3			0xd3c
/* One-hot current and target level, bit 0 is the highest level */
#define MT6785_DVFSRC_CURRENT_LEVEL		0xd44
#define MT6785_DVFSRC_TARGET_LEVEL		0xd48
#define MT6785_DVFSRC_CURRENT_FORCE		0xd6c
#define MT6785_DVFSRC_TARGET_FORCE		0xd70
#define MT6785_DVFSRC_EMI_ADD_REQUEST		0xd74

struct mt6785_dvfsrc_reg_val {
	u16 reg;
	u32 val;
};

/*
 * Start configuration: request timeout interrupt, Vcore levels of the HiFi scenarios, DRAM levels
 * of the requests with a lower bound of 1534 Mbps for the software requests, the thresholds of
 * the software bandwidth sum, the DRAM levels of the modem scenarios, the modem hard real-time
 * bandwidth tables and thresholds, the EMI monitor debounce, the (Vcore, DRAM) pair of each level,
 * then the collector is enabled with the current level forced to the highest level for the
 * transition.
 */
static const struct mt6785_dvfsrc_reg_val mt6785_dvfsrc_init[] = {
	{ MT6785_DVFSRC_TIMEOUT_NEXTREQ,	0x0000002b },
	{ MT6785_DVFSRC_INT_EN,			MT6785_DVFSRC_INT_TIMEOUT },
	{ MT6785_DVFSRC_QOS_EN,			0x0000407c },
	{ MT6785_DVFSRC_VCORE_REQUEST4,		0x21110000 },
	{ MT6785_DVFSRC_DDR_REQUEST,		0x00004322 },
	{ MT6785_DVFSRC_DDR_REQUEST3,		0x00000055 },
	{ MT6785_DVFSRC_DDR_REQUEST5,		0x00322000 },
	{ MT6785_DVFSRC_DDR_REQUEST7,		0x54000000 },
	{ MT6785_DVFSRC_DDR_REQUEST8,		0x55000000 },
	{ MT6785_DVFSRC_DDR_QOS0,		0x00000019 },
	{ MT6785_DVFSRC_DDR_QOS1,		0x00000026 },
	{ MT6785_DVFSRC_DDR_QOS2,		0x00000033 },
	{ MT6785_DVFSRC_DDR_QOS3,		0x0000004c },
	{ MT6785_DVFSRC_DDR_QOS4,		0x00000066 },
	{ MT6785_DVFSRC_DDR_QOS5,		0x00000077 },
	{ MT6785_DVFSRC_DDR_QOS6,		0x00000077 },
	{ MT6785_DVFSRC_95MD_SCEN_BW0_T,	0x22222220 },
	{ MT6785_DVFSRC_95MD_SCEN_BW1_T,	0x22222222 },
	{ MT6785_DVFSRC_95MD_SCEN_BW2_T,	0x22222222 },
	{ MT6785_DVFSRC_95MD_SCEN_BW3_T,	0x52222222 },
	{ MT6785_DVFSRC_95MD_SCEN_BW4,		0x00000005 },
	{ MT6785_DVFSRC_HRT_REQ_UNIT,		0x0000011e },
	{ MT6785_DVFSRC_HRT_REQ_MD_URG,		0x0000d3d3 },
	{ MT6785_DVFSRC_HRT_REQ_MD_BW(0),	0x00200802 },
	{ MT6785_DVFSRC_HRT_REQ_MD_BW(1),	0x00200800 },
	{ MT6785_DVFSRC_HRT_REQ_MD_BW(2),	0x00200002 },
	{ MT6785_DVFSRC_HRT_REQ_MD_BW(3),	0x00200802 },
	{ MT6785_DVFSRC_HRT_REQ_MD_BW(4),	0x00400802 },
	{ MT6785_DVFSRC_HRT_REQ_MD_BW(5),	0x00601404 },
	{ MT6785_DVFSRC_HRT_REQ_MD_BW(6),	0x00902008 },
	{ MT6785_DVFSRC_HRT_REQ_MD_BW(7),	0x00e0380e },
	{ MT6785_DVFSRC_HRT_REQ_MD_BW_8,	0x00000000 },
	{ MT6785_DVFSRC_HRT_REQ_MD_BW_9,	0x00000000 },
	{ MT6785_DVFSRC_HRT_REQ_MD_BW_10,	0x00034c00 },
	{ MT6785_DVFSRC_HRT1_REQ_MD_BW(0),	0x0360d836 },
	{ MT6785_DVFSRC_HRT1_REQ_MD_BW(1),	0x0360d800 },
	{ MT6785_DVFSRC_HRT1_REQ_MD_BW(2),	0x03600036 },
	{ MT6785_DVFSRC_HRT1_REQ_MD_BW(3),	0x0360d836 },
	{ MT6785_DVFSRC_HRT1_REQ_MD_BW(4),	0x0360d836 },
	{ MT6785_DVFSRC_HRT1_REQ_MD_BW(5),	0x0360d836 },
	{ MT6785_DVFSRC_HRT1_REQ_MD_BW(6),	0x0360d836 },
	{ MT6785_DVFSRC_HRT1_REQ_MD_BW(7),	0x0360d836 },
	{ MT6785_DVFSRC_HRT1_REQ_MD_BW_8,	0x00000000 },
	{ MT6785_DVFSRC_HRT1_REQ_MD_BW_9,	0x00000000 },
	{ MT6785_DVFSRC_HRT1_REQ_MD_BW_10,	0x00034c00 },
	{ MT6785_DVFSRC_HRT_HIGH,		0x070804b0 },
	{ MT6785_DVFSRC_HRT_HIGH_1,		0x11830b80 },
	{ MT6785_DVFSRC_HRT_HIGH_2,		0x18a618a6 },
	{ MT6785_DVFSRC_HRT_HIGH_3,		0x000018a6 },
	{ MT6785_DVFSRC_HRT_LOW,		0x070704af },
	{ MT6785_DVFSRC_HRT_LOW_1,		0x11820b7f },
	{ MT6785_DVFSRC_HRT_LOW_2,		0x18a518a5 },
	{ MT6785_DVFSRC_HRT_LOW_3,		0x000018a5 },
	{ MT6785_DVFSRC_HRT_REQUEST,		0x05554322 },
	{ MT6785_DVFSRC_EMI_MON_DEBOUNCE_TIME,	0x4c4c0ab0 },
	{ MT6785_DVFSRC_DDR_ADD_REQUEST,	0x05543210 },
	{ MT6785_DVFSRC_EMI_ADD_REQUEST,	0x03333210 },
	{ MT6785_DVFSRC_LEVEL_LABEL_0_1,	0x40225032 },
	{ MT6785_DVFSRC_LEVEL_LABEL_2_3,	0x20223012 },
	{ MT6785_DVFSRC_LEVEL_LABEL_4_5,	0x40211012 },
	{ MT6785_DVFSRC_LEVEL_LABEL_6_7,	0x20213011 },
	{ MT6785_DVFSRC_LEVEL_LABEL_8_9,	0x30101011 },
	{ MT6785_DVFSRC_LEVEL_LABEL_10_11,	0x10102000 },
	{ MT6785_DVFSRC_LEVEL_LABEL_12_13,	0x00000000 },
	{ MT6785_DVFSRC_LEVEL_LABEL_14_15,	0x00000000 },
	{ MT6785_DVFSRC_CURRENT_FORCE,		0x00000001 },
	{ MT6785_DVFSRC_BASIC_CONTROL,		0x7599404b },
	{ MT6785_DVFSRC_BASIC_CONTROL,		0x7599014b },
	{ MT6785_DVFSRC_CURRENT_FORCE,		0x00000000 },
};

/*
 * SPM Vcore DVFS through the vendor TF-A: SiP SPM_VCOREFS_ARGS with
 *   CMD_INIT:   load the SPM level tables for the DRAM rate of the firmware start,
 *   CMD_START:  run the Vcore DVFS scenario, with Vcore DVS and/or DRAM DFS disabled by flag,
 *   CMD_PMIC:   PMIC command slot n of the SPM = VOSEL of the Vcore buck.
 * Slots 0, 1 and 3 hold the Vcore of the levels with Vcore level 0, 1 and 2, slot 2 the voltage
 * halfway between levels 1 and 2.
 */
#define MT6785_SIP_SPM_FIRMWARE_STATUS		0xc2000221
#define MT6785_SPM_FW_RUNNING			2
#define MT6785_SIP_SPM_VCOREFS_ARGS		0xc2000226
#define MT6785_VCOREFS_CMD_INIT			0
#define MT6785_VCOREFS_CMD_START		1
#define MT6785_VCOREFS_CMD_PMIC			3
#define MT6785_SPM_FLAG_DISABLE_VCORE_DVS	BIT(3)
#define MT6785_SPM_FLAG_DISABLE_VCORE_DFS	BIT(4)
#define MT6785_SPM_PMIC_SLOT_MID		2

/* MT6359 VCORE buck: VOSEL = (uV - 400000) / 6250 */
#define MT6785_VCORE_VOSEL_BASE_UV		400000
#define MT6785_VCORE_VOSEL_STEP_UV		6250

#endif
