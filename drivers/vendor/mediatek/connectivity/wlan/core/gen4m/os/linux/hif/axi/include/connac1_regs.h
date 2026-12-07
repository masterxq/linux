/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * CONNAC1 (MT6785) WLAN MAC registers, addresses as used with CMD_ID_ACCESS_REG.
 *
 * Bit names are only public where noted. The other bits are described by
 * their measured effect, the rest of a register is not described.
 */
#ifndef _CONNAC1_REGS_H
#define _CONNAC1_REGS_H

#include <linux/bits.h>

/* WF_PF: packet filter of the receive path */
#define CONNAC1_WF_PFCR			0x820f8000
/*
 * Value with a connection and the firmware out of suspend mode: 0x00f10300.
 *
 * Received frames report the result of the filter in RXD DW3: bit 31
 * PF_STS_CHECKED, bit 30 PF_MODE_BLOCK_LIST, bits 20..29 CLS_BITMAP (one bit
 * per classifier).
 *
 * Bit 0: set by the firmware suspend mode (together with bit 2). Clear, the
 * filter does not classify received frames and broadcast frames reach the
 * host.
 * Bits 4..7 and 11: writes have no effect.
 * Bit 9: TDLS_EN (mt76, mt7615).
 * Bit 16: set, only 802.3 frames without LLC header are checked; clear,
 * every received frame is checked (DW3 bits 31 and 30).
 * Bit 17: set, classifier 9 (DW3 bit 29) matches every frame with an
 * LLC/SNAP header; matching group addressed frames (broadcast and multicast)
 * no longer reach the host, matching unicast frames still do.
 * Bits 10, 12 and 20..23: no visible effect on the frames that reach the
 * host while the firmware is out of suspend mode.
 */
#define CONNAC1_WF_PFCR_SUSPEND		(BIT(0) | BIT(2))
#define CONNAC1_WF_PFCR_TDLS_EN		BIT(9)
#define CONNAC1_WF_PFCR_CHECK_NO_LLC	BIT(16)
#define CONNAC1_WF_PFCR_BMC_NO_HOST	BIT(17)
/*
 * Bits the wake mode of the firmware packet filter (EXT_CMD_ID_PACKET_FILTER,
 * type 5) changes. Enabling it sets bits 10, 12 and 17 and clears bits
 * 21..23 (0x00f10300 -> 0x00131700). Disabling it clears bits 10, 12, 16 and
 * 20 and leaves bit 17 set and bits 21..23 clear (-> 0x00020300).
 */
#define CONNAC1_WF_PFCR_WAKE_MODE	(BIT(10) | BIT(12) | BIT(16) | BIT(17) | \
					 GENMASK(23, 20))

#endif
