/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal declarations for building gen4m without the vendor platform
 * drivers. Names and signatures follow the kernel-mtk 4.14 headers
 * (GPL-2.0, MediaTek); constant values are placeholders.
 */
#ifndef FB_PORT_IPC_H
#define FB_PORT_IPC_H
#include <linux/types.h>
struct local_para {
	u8 ref_count;
	u8 _stub;
	u16 msg_len;
	u8 data[];
} __packed;
struct peer_buff;
struct ipc_ilm {
	u32 src_mod_id;
	u32 dest_mod_id;
	u32 sap_id;
	u32 msg_id;
	struct local_para *local_para_ptr;
	struct peer_buff *peer_buff_ptr;
};
#endif
