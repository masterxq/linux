/* SPDX-License-Identifier: GPL-2.0 */
/*
 * lisbon: interface between the vendor port_net.c and the network devices
 * ccmni0..20 (lisbon/lisbon_ccmni.c).
 *
 * The structures and constants are the ones of drivers/misc/mediatek/ccmni/
 * ccmni.h of the vendor tree (GPL-2.0), reduced to what port_net.c, the port
 * proxy and lisbon_ccmni.c use. The vendor ccmni.c (Android ioctls, MET
 * tags, IRAT, forwarding filters, ccmni-lan ARP replies) is not ported.
 */
#ifndef __LISBON_CCMNI_H__
#define __LISBON_CCMNI_H__

#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <mt-plat/mtk_ccci_common.h>

#define CCMNI_MTU		1500
#define CCMNI_TX_QUEUE		1000

/* CCCI channels of one network interface (port_net.c) */
struct ccmni_ch {
	int		   rx;
	int		   rx_ack;
	int		   tx;
	int		   tx_ack;
	int		   dl_ack;
	int		   multiq;
};

/* what the CCCI side offers to the network devices (port_net.c) */
struct ccmni_ccci_ops {
	int                ccmni_ver;   /* CCMNI_DRV_VER */
	int                ccmni_num;
	/* "ccmni" or "cc2mni" or "ccemni" */
	unsigned char      name[16];
	unsigned int       md_ability;
	/* with which md on iRAT */
	unsigned int       irat_md_id;
	unsigned int       napi_poll_weigh;
	int (*send_pkt)(int md_id, int ccmni_idx, void *data, int is_ack);
	int (*napi_poll)(int md_id, int ccmni_idx,
			struct napi_struct *napi, int weight);
	int (*get_ccmni_ch)(int md_id, int ccmni_idx, struct ccmni_ch *channel);
};

/* what the network devices offer to the CCCI side (lisbon_ccmni.c) */
struct ccmni_dev_ops {
	/* must-have */
	int  skb_alloc_size;
	int  (*init)(int md_id, struct ccmni_ccci_ops *ccci_info);
	int  (*rx_callback)(int md_id, int ccmni_idx,
			struct sk_buff *skb, void *priv_data);
	void (*md_state_callback)(int md_id,
		int ccmni_idx, enum MD_STATE state);
	void (*queue_state_callback)(int md_id, int ccmni_idx,
			enum HIF_STATE state, int is_ack);
	void (*exit)(int md_id);
	void (*dump)(int md_id, int ccmni_idx, unsigned int flag);
	void (*dump_rx_status)(int md_id, unsigned long long *status);
	struct ccmni_ch *(*get_ch)(int md_id, int ccmni_idx);
	int (*is_ack_skb)(int md_id, struct sk_buff *skb);
};

enum {
	/* for eemcs/eccci */
	CCMNI_DRV_V0   = 0,
	/* for dual_ccci ccmni_v1 */
	CCMNI_DRV_V1   = 1,
	/* for dual_ccci ccmni_v2 */
	CCMNI_DRV_V2   = 2,
};

enum {
	/* ccci send pkt success */
	CCMNI_ERR_TX_OK = 0,
	/* ccci tx packet buffer full and tx fail */
	CCMNI_ERR_TX_BUSY = -1,
	/* modem not ready and tx fail */
	CCMNI_ERR_MD_NO_READY = -2,
	/* modem not ready and tx fail */
	CCMNI_ERR_TX_INVAL = -3,
};

enum {
	CCMNI_TXQ_NORMAL = 0,
	CCMNI_TXQ_FAST = 1,
	CCMNI_TXQ_NUM,
	CCMNI_TXQ_END = CCMNI_TXQ_NUM
};

/* DPMAIF rx thread (vendor ccmni.c: GRO flush timer, not used here) */
void ccmni_clr_flush_timer(void);

#endif /* __LISBON_CCMNI_H__ */
