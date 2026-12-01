// SPDX-License-Identifier: GPL-2.0
/*
 * lisbon: network devices ccmni0..N for the modem data path (DPMAIF).
 *
 * Replacement for the vendor ccmni.c (drivers/misc/mediatek/ccmni, 2000
 * lines with Android ioctls, MET tags, IRAT switching, forwarding filters and
 * the ccmni-lan ARP proxy). What is kept is the interface port_net.c expects
 * (struct ccmni_dev_ops ccmni_ops) and the behaviour of the vendor driver
 * towards the CCCI side:
 *  - one pure IP device per PDN interface id of the modem, named after the
 *    vendor port table (ccmni<index>), two tx queues (normal, fast/ack) and
 *    one rx queue, no link layer header, MTU 1500;
 *  - tx: port_net.c puts the CCCI header in front and hands the packet to
 *    DPMAIF (the interface id goes into the DRB message entry);
 *  - rx: port_net.c strips the LHIF header and calls rx_callback() from the
 *    DPMAIF rx thread (process context);
 *  - queue state: TX_FULL from DPMAIF stops the tx queue, TX_IRQ (tx done)
 *    wakes it;
 *  - modem state: carrier on only while the modem is READY.
 * Packets that arrive while an interface is down stay in the port rx list
 * (port_net.c) until the interface is opened, as in the vendor driver.
 */

#include <linux/if_arp.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/pm_wakeup.h>
#include <linux/skbuff.h>
#include <linux/timer.h>
#include <linux/workqueue.h>

#include "ccci_config.h"
#include "ccci_core.h"
#include "ccci_bm.h"
#include "port_net.h"
#include "ccmni.h"
#include "lisbon_plat.h"

#define LISBON_CCMNI_MAX	32
/* retry interval when the DPMAIF tx ring is full and no TX_IRQ follows */
#define LISBON_CCMNI_TX_RETRY	msecs_to_jiffies(10)

static int ccmni_count = 8;
module_param(ccmni_count, int, 0444);
MODULE_PARM_DESC(ccmni_count,
	"number of network devices ccmni0..N-1 (vendor table: up to 21, default 8)");

/*
 * The modem tells which interface a newly activated PDN uses with an RPC
 * (queue mapping, port_rpc.c); it moves on with every activation (ccmni0,
 * ccmni1, ...). The AT side of this modem gives no interface id, so user
 * space reads the last one here: pdn_netif (ccmni index, -1 = none yet) and
 * pdn_seq (counts the reports, to tell a new one from an old one).
 */
static int pdn_netif = -1;
module_param(pdn_netif, int, 0444);
MODULE_PARM_DESC(pdn_netif, "ccmni index of the last PDN the modem reported (-1: none)");
static unsigned int pdn_seq;
module_param(pdn_seq, uint, 0444);
MODULE_PARM_DESC(pdn_seq, "number of PDN interface reports of the modem");

void lisbon_ccmni_note_pdn(int net_if)
{
	WRITE_ONCE(pdn_netif, net_if);
	WRITE_ONCE(pdn_seq, pdn_seq + 1);
}

struct lisbon_ccmni {
	struct net_device *dev;
	int md_id;
	int index;
	struct ccmni_ch ch;
	struct timer_list tx_retry;
	struct work_struct open_work;
};

static struct ccmni_ccci_ops lisbon_ccci_ops;
static struct net_device *lisbon_ccmni_dev[LISBON_CCMNI_MAX];
static bool lisbon_md_ready;

static struct lisbon_ccmni *lisbon_ccmni_get(int md_id, int idx)
{
	if (md_id != MD_SYS1 || idx < 0 || idx >= LISBON_CCMNI_MAX ||
	    !lisbon_ccmni_dev[idx])
		return NULL;
	return netdev_priv(lisbon_ccmni_dev[idx]);
}

/*
 * Deliver what port_net.c queued while the interface was down. Runs as work
 * so that ndo_open does not feed the stack under the RTNL lock.
 */
static void lisbon_ccmni_open_work(struct work_struct *work)
{
	struct lisbon_ccmni *ccmni =
		container_of(work, struct lisbon_ccmni, open_work);

	if (netif_running(ccmni->dev) &&
	    mtk_ccci_handle_port_list(1, ccmni->dev->name))
		netdev_warn(ccmni->dev, "no CCCI port for this interface\n");
}

static void lisbon_ccmni_tx_retry(struct timer_list *t)
{
	struct lisbon_ccmni *ccmni = timer_container_of(ccmni, t, tx_retry);

	if (netif_running(ccmni->dev) && READ_ONCE(lisbon_md_ready))
		netif_tx_wake_all_queues(ccmni->dev);
}

static int lisbon_ccmni_open(struct net_device *dev)
{
	struct lisbon_ccmni *ccmni = netdev_priv(dev);

	if (READ_ONCE(lisbon_md_ready))
		netif_carrier_on(dev);
	else
		netif_carrier_off(dev);
	netif_tx_start_all_queues(dev);
	schedule_work(&ccmni->open_work);
	return 0;
}

static int lisbon_ccmni_stop(struct net_device *dev)
{
	struct lisbon_ccmni *ccmni = netdev_priv(dev);

	netif_tx_disable(dev);
	timer_delete_sync(&ccmni->tx_retry);
	cancel_work_sync(&ccmni->open_work);
	/* drop what is still queued and queue from now on */
	mtk_ccci_handle_port_list(0, dev->name);
	return 0;
}

static u16 lisbon_ccmni_select_queue(struct net_device *dev,
				     struct sk_buff *skb,
				     struct net_device *sb_dev)
{
	/* no ack prioritisation: everything on the normal queue */
	return CCMNI_TXQ_NORMAL;
}

static netdev_tx_t lisbon_ccmni_start_xmit(struct sk_buff *skb,
					   struct net_device *dev)
{
	struct lisbon_ccmni *ccmni = netdev_priv(dev);
	unsigned int len = skb->len;
	int ret;

	if (!READ_ONCE(lisbon_md_ready) || len > dev->mtu ||
	    skb_cow_head(skb, sizeof(struct ccci_header)))
		goto drop;

	ret = lisbon_ccci_ops.send_pkt(ccmni->md_id, ccmni->index, skb, 0);
	if (ret == CCMNI_ERR_TX_BUSY) {
		/*
		 * port_net.c turns every failure into "busy". With the modem
		 * gone the packet is dropped; otherwise the DPMAIF ring is
		 * full: stop the queue (DPMAIF did that already when it sent
		 * TX_FULL) and look again after a short time in case no
		 * TX_IRQ follows.
		 */
		if (!READ_ONCE(lisbon_md_ready))
			goto drop;
		netif_tx_stop_queue(skb_get_tx_queue(dev, skb));
		mod_timer(&ccmni->tx_retry, jiffies + LISBON_CCMNI_TX_RETRY);
		return NETDEV_TX_BUSY;
	}
	if (ret != CCMNI_ERR_TX_OK)
		goto drop;

	dev_sw_netstats_tx_add(dev, 1, len);
	return NETDEV_TX_OK;

drop:
	dev_core_stats_tx_dropped_inc(dev);
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static const struct net_device_ops lisbon_ccmni_netdev_ops = {
	.ndo_open	= lisbon_ccmni_open,
	.ndo_stop	= lisbon_ccmni_stop,
	.ndo_start_xmit	= lisbon_ccmni_start_xmit,
	.ndo_select_queue = lisbon_ccmni_select_queue,
};

static void lisbon_ccmni_setup(struct net_device *dev)
{
	/* pure IP device, as the vendor ccmni (ARPHRD_RAWIP) and mhi_net */
	dev->type = ARPHRD_RAWIP;
	dev->header_ops = NULL;
	dev->hard_header_len = 0;
	dev->addr_len = 0;
	dev->flags = IFF_POINTOPOINT | IFF_NOARP;
	dev->mtu = CCMNI_MTU;
	dev->min_mtu = IPV6_MIN_MTU;
	dev->max_mtu = CCMNI_MTU;
	dev->tx_queue_len = CCMNI_TX_QUEUE;
	dev->needed_headroom = sizeof(struct ccci_header);
	dev->features = NETIF_F_VLAN_CHALLENGED;
	dev->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
	dev->netdev_ops = &lisbon_ccmni_netdev_ops;
}

static int lisbon_ccmni_add(int md_id, int idx)
{
	struct lisbon_ccmni *ccmni;
	struct net_device *dev;
	char name[IFNAMSIZ];
	int ret;

	snprintf(name, sizeof(name), "%s%d", lisbon_ccci_ops.name, idx);
	dev = alloc_netdev_mqs(sizeof(*ccmni), name, NET_NAME_PREDICTABLE,
			       lisbon_ccmni_setup, CCMNI_TXQ_NUM, 1);
	if (!dev)
		return -ENOMEM;

	ccmni = netdev_priv(dev);
	ccmni->dev = dev;
	ccmni->md_id = md_id;
	ccmni->index = idx;
	timer_setup(&ccmni->tx_retry, lisbon_ccmni_tx_retry, 0);
	INIT_WORK(&ccmni->open_work, lisbon_ccmni_open_work);
	ret = lisbon_ccci_ops.get_ccmni_ch(md_id, idx, &ccmni->ch);
	if (ret || ccmni->ch.rx == CCCI_INVALID_CH_ID) {
		/* ccmni8 is a placeholder for ccmni-lan in the vendor table */
		free_netdev(dev);
		return 0;
	}

	/*
	 * Parent the interface to the modem platform device, as the AT port
	 * (wwan0at0) is. ModemManager groups the ports of one modem by that
	 * physical device and ignores network devices without one (virtual).
	 */
	if (lisbon_plat_dev())
		SET_NETDEV_DEV(dev, lisbon_plat_dev());
	netif_carrier_off(dev);
	ret = register_netdev(dev);
	if (ret) {
		free_netdev(dev);
		return ret;
	}
	/*
	 * The interface is a wakeup device: a system wake-up by received data
	 * (DPMAIF) is reported on it, so that user space can tell a wake-up by
	 * network traffic from one by the modem control path.
	 */
	device_init_wakeup(&dev->dev, true);
	lisbon_ccmni_dev[idx] = dev;
	/* port rx list of this interface (port_net.c) */
	mtk_ccci_net_port_init(dev->name);
	return 0;
}

/*
 * Called from the noirq resume of the modem when the DPMAIF interrupt woke the
 * system. The interrupt does not tell the interface, so report the wake-up on
 * the first interface that is up with carrier (a connected PDN), else on the
 * first interface.
 */
void lisbon_ccmni_report_wakeup(void)
{
	struct net_device *first = NULL, *dev;
	int i;

	for (i = 0; i < LISBON_CCMNI_MAX; i++) {
		dev = lisbon_ccmni_dev[i];
		if (!dev)
			continue;
		if (!first)
			first = dev;
		if (netif_running(dev) && netif_carrier_ok(dev)) {
			first = dev;
			break;
		}
	}
	if (first)
		pm_wakeup_dev_event(&first->dev, 0, false);
}

static int lisbon_ccmni_init(int md_id, struct ccmni_ccci_ops *ccci_info)
{
	int num, i, ret;

	if (md_id != MD_SYS1)
		return -EINVAL;
	lisbon_ccci_ops = *ccci_info;
	/* the strings of the ops are copied with the structure */
	lisbon_ccci_ops.name[sizeof(lisbon_ccci_ops.name) - 1] = '\0';

	num = min3(ccmni_count, lisbon_ccci_ops.ccmni_num, LISBON_CCMNI_MAX);
	for (i = 0; i < num; i++) {
		ret = lisbon_ccmni_add(md_id, i);
		if (ret) {
			CCCI_ERROR_LOG(md_id, NET, "%s%d: register failed %d\n",
				       lisbon_ccci_ops.name, i, ret);
			return ret;
		}
	}
	CCCI_INIT_LOG(md_id, NET, "%d network devices %s0..%d (md_ability 0x%x)\n",
		      num, lisbon_ccci_ops.name, num - 1,
		      lisbon_ccci_ops.md_ability);
	return 0;
}

static int lisbon_ccmni_rx_callback(int md_id, int idx, struct sk_buff *skb,
				    void *priv_data)
{
	struct lisbon_ccmni *ccmni = lisbon_ccmni_get(md_id, idx);
	struct net_device *dev;
	unsigned int len = skb->len;

	if (!ccmni || !len) {
		/* interface id without a device (ccmni_count) */
		dev_kfree_skb_any(skb);
		return -ENODEV;
	}
	dev = ccmni->dev;

	skb_reset_transport_header(skb);
	skb_reset_network_header(skb);
	skb_reset_mac_header(skb);
	skb->dev = dev;
	switch (skb->data[0] & 0xf0) {
	case 0x40:
		skb->protocol = htons(ETH_P_IP);
		break;
	case 0x60:
		skb->protocol = htons(ETH_P_IPV6);
		break;
	default:
		dev_core_stats_rx_dropped_inc(dev);
		dev_kfree_skb_any(skb);
		return -EPROTO;
	}

	dev_sw_netstats_rx_add(dev, len);
	netif_rx(skb);
	return 0;
}

static void lisbon_ccmni_md_state_callback(int md_id, int idx,
					   enum MD_STATE state)
{
	struct lisbon_ccmni *ccmni = lisbon_ccmni_get(md_id, idx);

	switch (state) {
	case READY:
		WRITE_ONCE(lisbon_md_ready, true);
		if (ccmni && netif_running(ccmni->dev)) {
			netif_carrier_on(ccmni->dev);
			netif_tx_wake_all_queues(ccmni->dev);
		}
		break;
	case EXCEPTION:
	case RESET:
	case WAITING_TO_STOP:
	case GATED:
		WRITE_ONCE(lisbon_md_ready, false);
		if (ccmni) {
			netif_tx_disable(ccmni->dev);
			netif_carrier_off(ccmni->dev);
		}
		break;
	default:
		break;
	}
}

static void lisbon_ccmni_queue_state_callback(int md_id, int idx,
					      enum HIF_STATE state, int is_ack)
{
	struct lisbon_ccmni *ccmni = lisbon_ccmni_get(md_id, idx);
	struct netdev_queue *txq;

	if (!ccmni)
		return;
	txq = netdev_get_tx_queue(ccmni->dev,
				  is_ack ? CCMNI_TXQ_FAST : CCMNI_TXQ_NORMAL);
	switch (state) {
	case TX_IRQ:
		if (netif_running(ccmni->dev) && netif_tx_queue_stopped(txq))
			netif_tx_wake_queue(txq);
		break;
	case TX_FULL:
		netif_tx_stop_queue(txq);
		break;
	default:
		/* RX_IRQ (NAPI) and RX_FLUSH (GRO) are not used */
		break;
	}
}

static void lisbon_ccmni_dump(int md_id, int idx, unsigned int flag)
{
	struct lisbon_ccmni *ccmni = lisbon_ccmni_get(md_id, idx);
	struct rtnl_link_stats64 st;

	if (!ccmni)
		return;
	dev_get_stats(ccmni->dev, &st);
	CCCI_MEM_LOG_TAG(md_id, NET,
		"%s: flags 0x%x carrier %d txq %d/%d rx %llu tx %llu drop %llu/%llu\n",
		ccmni->dev->name, ccmni->dev->flags,
		netif_carrier_ok(ccmni->dev),
		netif_tx_queue_stopped(netdev_get_tx_queue(ccmni->dev, 0)),
		netif_tx_queue_stopped(netdev_get_tx_queue(ccmni->dev, 1)),
		st.rx_packets, st.tx_packets, st.rx_dropped, st.tx_dropped);
}

static void lisbon_ccmni_dump_rx_status(int md_id, unsigned long long *status)
{
}

static struct ccmni_ch *lisbon_ccmni_get_ch(int md_id, int idx)
{
	struct lisbon_ccmni *ccmni = lisbon_ccmni_get(md_id, idx);
	static struct ccmni_ch invalid = {
		.rx = CCCI_INVALID_CH_ID,
		.tx = CCCI_INVALID_CH_ID,
		.dl_ack = CCCI_INVALID_CH_ID,
	};

	return ccmni ? &ccmni->ch : &invalid;
}

static int lisbon_ccmni_is_ack_skb(int md_id, struct sk_buff *skb)
{
	return 0;
}

struct ccmni_dev_ops ccmni_ops = {
	.skb_alloc_size = 1600,
	.init = lisbon_ccmni_init,
	.rx_callback = lisbon_ccmni_rx_callback,
	.md_state_callback = lisbon_ccmni_md_state_callback,
	.queue_state_callback = lisbon_ccmni_queue_state_callback,
	.dump = lisbon_ccmni_dump,
	.dump_rx_status = lisbon_ccmni_dump_rx_status,
	.get_ch = lisbon_ccmni_get_ch,
	.is_ack_skb = lisbon_ccmni_is_ack_skb,
};

/* vendor ccmni.c: GRO flush timer of the DPMAIF rx thread, no GRO here */
void ccmni_clr_flush_timer(void)
{
}
