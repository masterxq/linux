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
#define CONNAC1_WF_PFCR			0x820f8000
/* set by the firmware suspend mode; clear, no received frame is classified */
#define CONNAC1_WF_PFCR_EN			BIT(0)
/* unknown, set by the firmware suspend mode together with bit 0 */
#define CONNAC1_WF_PFCR_SUSPEND_2		BIT(2)
/* writes have no effect */
#define CONNAC1_WF_PFCR_RO			(GENMASK(7, 4) | BIT(11))
/* unknown, set with a connection */
#define CONNAC1_WF_PFCR_8			BIT(8)
/* public name (mt76, mt7615) */
#define CONNAC1_WF_PFCR_TDLS_EN		BIT(9)
/* unknown, set by the wake mode; no effect on host delivery while awake */
#define CONNAC1_WF_PFCR_10			BIT(10)
/* unknown, set by the wake mode; no effect on host delivery while awake */
#define CONNAC1_WF_PFCR_12			BIT(12)
/* set, only 802.3 frames without LLC header are checked; clear, all frames */
#define CONNAC1_WF_PFCR_CHECK_NO_LLC		BIT(16)
/*
 * classifier 9 (DW3 bit 29) matches every frame with an LLC/SNAP header;
 * matching broadcast and multicast frames no longer reach the host, matching
 * unicast frames still do
 */
#define CONNAC1_WF_PFCR_BMC_NO_HOST		BIT(17)
/* unknown, set with a connection; no effect on host delivery while awake */
#define CONNAC1_WF_PFCR_20_23			GENMASK(23, 20)

/* bits the wake mode of the firmware packet filter changes */
#define CONNAC1_WF_PFCR_WAKE_MODE	(CONNAC1_WF_PFCR_10 | \
					 CONNAC1_WF_PFCR_12 | \
					 CONNAC1_WF_PFCR_CHECK_NO_LLC | \
					 CONNAC1_WF_PFCR_BMC_NO_HOST | \
					 CONNAC1_WF_PFCR_20_23)

#endif
