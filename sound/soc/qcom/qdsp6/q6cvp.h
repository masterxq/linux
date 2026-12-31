/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVP_H
#define _Q6_CVP_H

#include "q6voice.h"

/* Largest parameter sent in a packet */
#define Q6CVP_MAX_PARAM_SIZE	2048

struct q6voice_session;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topo, u32 rx_topo);
struct q6voice_session *q6cvp_session_create_v3(enum q6voice_path_type path,
						u16 tx_port, u16 rx_port,
						u32 tx_topo, u32 rx_topo);
int q6cvp_set_param(struct q6voice_session *cvp, u32 module_id, u32 param_id,
		    const void *data, size_t size);
int q6cvp_send_channel_info(struct q6voice_session *cvp, bool is_tx);
int q6cvp_send_media_format(struct q6voice_session *cvp, int port_id, bool is_tx);
int q6cvp_topology_commit(struct q6voice_session *cvp);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);

#endif /* _Q6_CVP_H */
