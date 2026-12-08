/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * CONNAC1 (MT6785) WLAN MAC registers, addresses as used with CMD_ID_ACCESS_REG.
 *
 * Bit names are only public where noted; the other bits are named after
 * their measured effect. Bits without a define are not described.
 */
#ifndef _CONNAC1_REGS_H
#define _CONNAC1_REGS_H

#include <linux/bits.h>

/*
 * WF_PF: packet filter of the receive path, 0x00f10300 with a connection and
 * the firmware out of suspend mode. Received frames carry the result in RXD
 * DW3: bit 31 PF_STS_CHECKED, bit 30 PF_MODE_BLOCK_LIST, bits 20..29
 * CLS_BITMAP (one bit per classifier).
 */
#define CONNAC1_WF_PF_CLASSIFIER_COUNT	10
#define CONNAC1_WF_PFCR			0x820f8000
/* Programmable packet-filter enable; other classifiers have separate enables. */
#define CONNAC1_WF_PFCR_EN			BIT(0)
/* independent enable, filter-function selector 1; match semantics unknown */
#define CONNAC1_WF_PFCR_1			BIT(1)
/* ARP/NS filter enable, set by the firmware suspend mode */
#define CONNAC1_WF_PFCR_ARP_NS_EN		BIT(2)
/* writes have no effect */
#define CONNAC1_WF_PFCR_RO			(GENMASK(7, 4) | BIT(11))
/* EAPOL classification; used by GTK rekey offload */
#define CONNAC1_WF_PFCR_EAPOL_EN		BIT(8)
/* public name (mt76, mt7615) */
#define CONNAC1_WF_PFCR_TDLS_EN		BIT(9)
/* unknown, set by the wake mode; no effect on host delivery while awake */
#define CONNAC1_WF_PFCR_10			BIT(10)
/*
 * Four-bit mode mask, written by packet-filter control type 0. Wake mode
 * writes 1 when enabled and 0 when disabled. Per-bit meaning is unknown.
 */
#define CONNAC1_WF_PFCR_MODE_12_15		GENMASK(15, 12)
/* set, only 802.3 frames without LLC header are checked; clear, all frames */
#define CONNAC1_WF_PFCR_CHECK_NO_LLC		BIT(16)
/*
 * classifier 9 (DW3 bit 29) matches every frame with an LLC/SNAP header;
 * with the default forwarding policy, matching broadcast and multicast frames
 * no longer reach the host. RCFR0 can route rejected frames to the host.
 */
#define CONNAC1_WF_PFCR_BMC_NO_HOST		BIT(17)
/*
 * Separate four-bit mode mask; filter initialization writes 0xf. Wake mode writes
 * 1 when enabled and 0 when disabled. Per-bit meaning is unknown.
 */
#define CONNAC1_WF_PFCR_MODE_20_23		GENMASK(23, 20)

/* bits the wake mode of the firmware packet filter changes */
#define CONNAC1_WF_PFCR_WAKE_MODE	(CONNAC1_WF_PFCR_10 | \
					 CONNAC1_WF_PFCR_MODE_12_15 | \
					 CONNAC1_WF_PFCR_CHECK_NO_LLC | \
					 CONNAC1_WF_PFCR_BMC_NO_HOST | \
					 CONNAC1_WF_PFCR_MODE_20_23)

/* Packet-filter status; clearing CHECK_NO_LLC waits for BUSY to clear. */
#define CONNAC1_WF_PFSR			0x820f8004
#define CONNAC1_WF_PFSR_BUSY		BIT(15)

/* Six indexed programmable rules; select an index before accessing a bank. */
#define CONNAC1_WF_PF_RULE_COUNT		6
#define CONNAC1_WF_PF_RULE_INDEX		0x820f80f0
#define CONNAC1_WF_PF_RULE_STATUS		0x820f8100
#define CONNAC1_WF_PF_RULE_CTRL		0x820f8104
#define CONNAC1_WF_PF_RULE_CONFIG		0x820f8108
#define CONNAC1_WF_PF_RULE_EN		BIT(0)
#define CONNAC1_WF_PF_RULE_BSS_BITMAP	GENMASK(7, 4)
/* Packet-type selector; individual encodings are not described. */
#define CONNAC1_WF_PF_RULE_PACKET_TYPE	GENMASK(10, 8)
#define CONNAC1_WF_PF_RULE_REGION_EN(n)	BIT(16 + (n))
/* Five independently enabled regions; their matching semantics are not described. */
#define CONNAC1_WF_PF_RULE_REGION_COUNT	5
/* Region 0 uses CTRL; regions 1..4 use CONFIG. */
#define CONNAC1_WF_PF_RULE_REGION_CFG(n) \
	((n) ? CONNAC1_WF_PF_RULE_CONFIG : CONNAC1_WF_PF_RULE_CTRL)
#define CONNAC1_WF_PF_RULE_REGION_SHIFT(n) ((((n) + 3) % 4) * 8)
/* Base selector encodings are not described. */
#define CONNAC1_WF_PF_RULE_REGION_BASE(n) \
	(GENMASK(1, 0) << CONNAC1_WF_PF_RULE_REGION_SHIFT(n))
/* Size codes 0..3 accompany 0, 4, 8 and 16 bytes of mask/pattern data. */
#define CONNAC1_WF_PF_RULE_REGION_SIZE(n) \
	(GENMASK(7, 2) << CONNAC1_WF_PF_RULE_REGION_SHIFT(n))
#define CONNAC1_WF_PF_RULE_MASK(n)	(0x820f8110 + (n) * 0x10)
#define CONNAC1_WF_PF_RULE_PATTERN(n)	(0x820f8190 + (n) * 0x10)
/* Do not assume a zero mask matches everything; mask polarity is not described. */

/* Sixteen independent short-pattern entries, each with a four-byte value. */
#define CONNAC1_WF_PF_SHORT_COUNT		16
#define CONNAC1_WF_PF_SHORT_CTRL(n)	(0x820f8b00 + (n) * 0x10)
#define CONNAC1_WF_PF_SHORT_VALUE(n)	(0x820f8b04 + (n) * 0x10)
#define CONNAC1_WF_PF_SHORT_EN		BIT(0)
/* Status flag read for an entry; its polarity and meaning are not described. */
#define CONNAC1_WF_PF_SHORT_STATUS	BIT(30)

/* Three ARP/NS address entries: IPv4 uses one word, IPv6 uses four words. */
#define CONNAC1_WF_PF_ADDR_COUNT		3
#define CONNAC1_WF_PF_ADDR_CTRL(n)	((n) ? 0x820f8c04 : 0x820f8c00)
#define CONNAC1_WF_PF_ADDR_SHIFT(n)	((n) == 2 ? 16 : 0)
#define CONNAC1_WF_PF_ADDR(n, w)		(0x820f8c10 + (n) * 0x10 + (w) * 4)
/* These fields are relative to ADDR_SHIFT; both entries 1 and 2 share CTRL(1). */
#define CONNAC1_WF_PF_ADDR_EN		BIT(0)
/* Fields 7..4 and 10..8 are not described. */
#define CONNAC1_WF_PF_ADDR_IPV6		BIT(12)

/* RMAC receive rejection, before packet-filter classification. */
#define CONNAC1_WF_RFCR			0x820f5000
#define CONNAC1_WF_RFCR_DROP_MCAST	BIT(5)
/* Also rejects broadcast-addressed management frames, including beacons. */
#define CONNAC1_WF_RFCR_DROP_BCAST	BIT(6)
#define CONNAC1_WF_RFCR_DROP_MCAST_FILTERED BIT(7)

/* RX classification forwarding control, first band only. Names match mt7615. */
#define CONNAC1_DMA_RCFR0			0x820f7070
#define CONNAC1_DMA_RCFR0_MCU_RX_MGMT	BIT(2)
#define CONNAC1_DMA_RCFR0_MCU_RX_CTL_NON_BAR BIT(3)
#define CONNAC1_DMA_RCFR0_MCU_RX_CTL_BAR	BIT(4)
#define CONNAC1_DMA_RCFR0_MCU_RX_TDLS	BIT(19)
#define CONNAC1_DMA_RCFR0_MCU_RX_BYPASS	BIT(21)
#define CONNAC1_DMA_RCFR0_RX_DROPPED_UCAST GENMASK(25, 24)
#define CONNAC1_DMA_RCFR0_RX_DROPPED_MCAST GENMASK(27, 26)
/* Value used to deliver rejected unicast/multicast frames to the host. */
#define CONNAC1_DMA_RCFR0_DROP_TO_HOST	2
/* Preserve these bits when replacing the forwarding policy. */
#define CONNAC1_DMA_RCFR0_POLICY_PRESERVE (GENMASK(31, 28) | BIT(23))

#endif
