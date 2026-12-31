/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVP_H
#define _Q6_CVP_H

#include "q6voice.h"

/* Largest parameter sent in a packet */
#define Q6CVP_MAX_PARAM_SIZE	2048

#define Q6CVP_MAX_CHANNELS	8

/* Values of the channel map, 0 is an unused channel */
#define Q6CVP_CHANNEL_FL	1
#define Q6CVP_CHANNEL_FR	2
#define Q6CVP_CHANNEL_FC	3

enum q6cvp_direction {
	Q6CVP_RX,
	Q6CVP_TX,
	Q6CVP_EC_REF,
};

/* 16 bit samples at one end of the vocproc */
struct q6cvp_format {
	u32 rate;
	u8 num_channels;
	u8 channel_map[Q6CVP_MAX_CHANNELS];
};

struct q6cvp_config {
	u16 tx_port;
	u16 rx_port;
	u32 tx_topo;
	u32 rx_topo;
	struct q6cvp_format tx;
	struct q6cvp_format rx;
	/* Feed the RX port to the echo canceller as its reference */
	bool ec_ref;
};

struct q6voice_session;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topo, u32 rx_topo);
struct q6voice_session *q6cvp_session_create_v3(enum q6voice_path_type path,
						const struct q6cvp_config *cfg);
int q6cvp_set_param(struct q6voice_session *cvp, u32 module_id, u32 param_id,
		    const void *data, size_t size);
int q6cvp_send_channel_info(struct q6voice_session *cvp,
			    enum q6cvp_direction dir,
			    const struct q6cvp_format *fmt);
int q6cvp_send_media_format(struct q6voice_session *cvp,
			    enum q6cvp_direction dir, u16 port_id,
			    const struct q6cvp_format *fmt);
int q6cvp_send_rx_mixer(struct q6voice_session *cvp,
			const struct q6cvp_format *fmt);
int q6cvp_mute_tx(struct q6voice_session *cvp, bool mute);
int q6cvp_topology_commit(struct q6voice_session *cvp);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);

#endif /* _Q6_CVP_H */
