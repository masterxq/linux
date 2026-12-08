/* SPDX-License-Identifier: GPL-2.0-only */
/* Legacy CONNAC1 firmware command payloads. */
#ifndef _CONNAC1_FW_H
#define _CONNAC1_FW_H

#include <linux/bits.h>
#include <linux/types.h>

/* Six little-endian mask words follow the four-byte packet-drop header. */
#define CONNAC1_CMD_PACKET_DROP		0x6e
#define CONNAC1_PACKET_DROP_MAGIC	0x72
#define CONNAC1_PACKET_DROP_MASK_BYTES	24
struct connac1_packet_drop {
	u8 reserved[2];
	u8 magic;
	u8 mask_bytes;
	__le32 ipv4_low;
	__le32 ipv4_high;
	__le32 ipv6_low;
	__le32 ipv6_high;
	__le32 snap_low;
	__le32 snap_high;
};

/* IPv4 low mask: UDP rules, except the separate IGMP rule. */
#define CONNAC1_DROP_IPV4_UDP_ALL		BIT(0)
#define CONNAC1_DROP_IPV4_MDNS		BIT(1)
#define CONNAC1_DROP_IPV4_LLMNR		BIT(2)
#define CONNAC1_DROP_IPV4_NETBIOS_DGRAM	BIT(3)
#define CONNAC1_DROP_IPV4_UDP_PORT_5246	BIT(4)
#define CONNAC1_DROP_IPV4_DNS		BIT(5)
#define CONNAC1_DROP_IPV4_NETBIOS_NS	BIT(6)
#define CONNAC1_DROP_IPV4_SSDP		BIT(7)
/* Fallback for UDP not handled by a preceding special case. */
#define CONNAC1_DROP_IPV4_UDP_OTHER	BIT(8)
#define CONNAC1_DROP_IPV4_IGMP		BIT(9)
/* UDP source 68, destination 67; this is rejection, not lease renewal. */
#define CONNAC1_DROP_IPV4_DHCP_CLIENT	BIT(10)
/* Only the destination port is compared. */
#define CONNAC1_DROP_IPV4_UDP_DPORT_19132	BIT(11)
/* UDP to 224.0.0.0/24, after the preceding special port cases. */
#define CONNAC1_DROP_IPV4_UDP_LOCAL_MCAST	BIT(12)
/* UDP 67 -> 68 bypasses the specific rules, but not UDP_ALL. */

/* IPv6 low mask: own-address exceptions are checked before these flags. */
#define CONNAC1_DROP_IPV6_ALL		BIT(0)
#define CONNAC1_DROP_IPV6_MULTICAST	BIT(1)
/* SNAP low bit 0 covers the non-IPv4/non-IPv6 branch. Other masks are not described. */
#define CONNAC1_DROP_SNAP_ALL		BIT(0)

/* Periodic transmission of a supplied IP packet, not a TCP or DHCP state machine. */
#define CONNAC1_CMD_KEEPALIVE		0xa0
#define CONNAC1_KEEPALIVE_FIRST_INDEX	1
#define CONNAC1_KEEPALIVE_LAST_INDEX	2
#define CONNAC1_KEEPALIVE_PACKET_BYTES	256
#define CONNAC1_KEEPALIVE_PERIOD_OFFSET	272

#endif
