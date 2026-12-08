// SPDX-License-Identifier: GPL-2.0-only
/*
 * lisbon bring-up diagnostics, data path: debugfs file "net" next to the files of connac1_diag.c.
 * Only software state of gen4m and the network device is read (no register access), under the
 * glue mutex of connac1.c so that WLAN cannot be switched off meanwhile.
 */

#include <linux/debugfs.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/seq_file.h>

#include "precomp.h"
#include "connac1_glue.h"
#include "connac1_regs.h"

/* Counters contain no frame contents or addresses and survive WLAN off/on. */
static bool rx_filter_stats;
module_param(rx_filter_stats, bool, 0644);
MODULE_PARM_DESC(rx_filter_stats, "Count host-visible RXD filter results (default off)");

struct c1_filter_counts {
	atomic64_t received;
	atomic64_t checked;
	atomic64_t block_list;
	atomic64_t llc_mismatch;
	atomic64_t sanity_drop;
	atomic64_t classifier[CONNAC1_WF_PF_CLASSIFIER_COUNT];
};

static struct c1_filter_counts c1_filter[3];
static atomic64_t c1_wake_reasons[256];

void connac1_diag_rx_filter(struct HW_MAC_RX_DESC *rxd, bool sanity_drop)
{
	struct c1_filter_counts *c;
	u32 bitmap;
	int i;

	if (!READ_ONCE(rx_filter_stats))
		return;
	c = &c1_filter[HAL_RX_STATUS_IS_BC(rxd) ? 2 :
		       HAL_RX_STATUS_IS_MC(rxd) ? 1 : 0];
	atomic64_inc(&c->received);
	if (HAL_RX_STATUS_IS_PF_CHECKED(rxd))
		atomic64_inc(&c->checked);
	if (HAL_RX_STATUS_IS_PF_BLOCK_LIST(rxd))
		atomic64_inc(&c->block_list);
	if (HAL_RX_STATUS_IS_LLC_MIS(rxd))
		atomic64_inc(&c->llc_mismatch);
	if (sanity_drop)
		atomic64_inc(&c->sanity_drop);
	bitmap = HAL_RX_STATUS_GET_CLS_BITMAP(rxd);
	for (i = 0; i < ARRAY_SIZE(c->classifier); i++)
		if (bitmap & BIT(i))
			atomic64_inc(&c->classifier[i]);
}

void connac1_diag_wake_reason(u8 reason)
{
	atomic64_inc(&c1_wake_reasons[reason]);
}

static u32 c1_pfcr_saved, c1_pfcr_restored;
static atomic_t c1_pfcr_saves, c1_pfcr_restores, c1_pfcr_errors;

void connac1_diag_pfcr(bool restored, bool ok, u32 value)
{
	if (!ok) {
		atomic_inc(&c1_pfcr_errors);
		return;
	}
	if (restored) {
		WRITE_ONCE(c1_pfcr_restored, value);
		atomic_inc(&c1_pfcr_restores);
	} else {
		WRITE_ONCE(c1_pfcr_saved, value);
		atomic_inc(&c1_pfcr_saves);
	}
}

static int c1_filter_show(struct seq_file *s, void *v)
{
	static const char * const names[] = { "unicast", "multicast", "broadcast" };
	struct GLUE_INFO *glue;
	int i, j;

	seq_printf(s, "rx_filter_stats %u\n", READ_ONCE(rx_filter_stats));
	seq_printf(s, "pfcr saved 0x%08x restored 0x%08x saves %d restores %d errors %d\n",
		   READ_ONCE(c1_pfcr_saved), READ_ONCE(c1_pfcr_restored),
		   atomic_read(&c1_pfcr_saves), atomic_read(&c1_pfcr_restores),
		   atomic_read(&c1_pfcr_errors));
	seq_puts(s, "module-lifetime counters; live reads are not an atomic snapshot\n");
	seq_puts(s, "host-visible data RXDs only; excludes frames retained or dropped by firmware\n");
	for (i = 0; i < ARRAY_SIZE(c1_filter); i++) {
		struct c1_filter_counts *c = &c1_filter[i];

		seq_printf(s, "%s received %lld checked %lld block_list %lld llc_mismatch %lld sanity_drop %lld\n",
			   names[i], atomic64_read(&c->received), atomic64_read(&c->checked),
			   atomic64_read(&c->block_list), atomic64_read(&c->llc_mismatch),
			   atomic64_read(&c->sanity_drop));
		seq_puts(s, "  classifier");
		for (j = 0; j < ARRAY_SIZE(c->classifier); j++)
			seq_printf(s, " %d:%lld", j, atomic64_read(&c->classifier[j]));
		seq_putc(s, '\n');
	}
	seq_puts(s, "firmware wake-reason events (raw reason:count; not a system wake count):\n");
	for (i = 0; i < ARRAY_SIZE(c1_wake_reasons); i++) {
		s64 n = atomic64_read(&c1_wake_reasons[i]);

		if (n)
			seq_printf(s, "  %d:%lld\n", i, n);
	}
	connac1_glue_mutex_lock();
	glue = connac1_diag_get_glue();
	if (glue && glue->prAdapter) {
		struct ADAPTER *ad = glue->prAdapter;

		seq_printf(s, "driver config: arp_ns_slots %u eapol_suspend_offload %u wow_enable %u\n",
			   CFG_PF_ARP_NS_MAX_NUM, ad->rWifiVar.ucEapolSuspendOffload,
			   ad->rWowCtrl.fgWowEnable);
		seq_puts(s, "configuration only; not confirmation of firmware offload activity\n");
	} else {
		seq_puts(s, "WLAN off\n");
	}
	connac1_glue_mutex_unlock();
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(c1_filter);

#define N(x)	[x] = #x

static const char * const c1_rx_names[RX_STATISTIC_COUNTER_NUM] = {
	N(RX_MPDU_TOTAL_COUNT), N(RX_SIZE_ERR_DROP_COUNT), N(RX_DATA_INDICATION_COUNT),
	N(RX_DATA_INDICATION_END_COUNT), N(RX_DATA_NAPI_GRO_RECEIVE_COUNT),
	N(RX_DATA_FORWARD_COUNT), N(RX_PACKET_ALLOC_COUNT), N(RX_PACKET_FREE_COUNT),
	N(RX_DATA_RETURNED_COUNT), N(RX_DATA_RETAINED_COUNT), N(RX_DATA_REORDER_TOTAL_COUNT),
	N(RX_DATA_REORDER_MISS_COUNT), N(RX_DATA_REORDER_WITHIN_COUNT),
	N(RX_DATA_REORDER_AHEAD_COUNT), N(RX_DATA_REORDER_BEHIND_COUNT),
	N(RX_DATA_MSDU_IN_AMSDU_COUNT), N(RX_DATA_AMSDU_MISS_COUNT), N(RX_DATA_AMSDU_COUNT),
	N(RX_DROP_TOTAL_COUNT), N(RX_NO_STA_DROP_COUNT), N(RX_INACTIVE_BSS_DROP_COUNT),
	N(RX_HS20_DROP_COUNT), N(RX_LESS_SW_RFB_DROP_COUNT), N(RX_DUPICATE_DROP_COUNT),
	N(RX_MIC_ERROR_DROP_COUNT), N(RX_BAR_DROP_COUNT), N(RX_NO_INTEREST_DROP_COUNT),
	N(RX_REORDER_BEHIND_DROP_COUNT), N(RX_TYPE_ERR_DROP_COUNT), N(RX_POINTER_ERR_DROP_COUNT),
	N(RX_CLASS_ERR_DROP_COUNT), N(RX_DST_NULL_DROP_COUNT),
#if CFG_TCP_IP_CHKSUM_OFFLOAD || CFG_TCP_IP_CHKSUM_OFFLOAD_NDIS_60
	N(RX_CSUM_TCP_FAILED_COUNT), N(RX_CSUM_UDP_FAILED_COUNT), N(RX_CSUM_IP_FAILED_COUNT),
	N(RX_CSUM_TCP_SUCCESS_COUNT), N(RX_CSUM_UDP_SUCCESS_COUNT), N(RX_CSUM_IP_SUCCESS_COUNT),
	N(RX_CSUM_UNKNOWN_L4_PKT_COUNT), N(RX_CSUM_UNKNOWN_L3_PKT_COUNT), N(RX_IP_V6_PKT_CCOUNT),
#endif
	N(RX_ICS_LOG_COUNT), N(RX_ICS_DROP_COUNT),
#if CFG_SUPPORT_BAR_DELAY_INDICATION
	N(RX_BAR_DELAY_COUNT),
#endif
	N(RX_FW_DROP_SSN_COUNT), N(RX_FCS_ERR_DROP_COUNT), N(RX_DAF_ERR_DROP_COUNT),
	N(RX_ICV_ERR_DROP_COUNT), N(RX_TKIP_MIC_ERROR_DROP_COUNT), N(RX_CIPHER_MISMATCH_DROP_COUNT),
	N(RX_FRAGMENT_BMC_DROP_COUNT), N(RX_SNIFFER_LOG_COUNT), N(RX_PDMA_RECEIVE_RFB_COUNT),
	N(RX_PDMA_SCATTER_DATA_COUNT), N(RX_PDMA_SCATTER_INDICATION_COUNT), N(RX_INTR_COUNT),
	N(RX_TASKLET_COUNT), N(RX_WORK_COUNT), N(RX_NAPI_SCHEDULE_COUNT),
	N(RX_NAPI_LEGACY_SCHED_COUNT), N(RX_NAPI_WORK_COUNT), N(RX_NAPI_POLL_COUNT),
	N(RX_NAPI_FIFO_IN_COUNT), N(RX_NAPI_FIFO_OUT_COUNT), N(RX_NAPI_FIFO_FULL_COUNT),
	N(RX_NAPI_FIFO_ABNORMAL_COUNT), N(RX_NAPI_FIFO_ABN_FULL_COUNT), N(RX_NULL_PACKET_COUNT),
};

static const char * const c1_tx_names[TX_STATISTIC_COUNTER_NUM] = {
	N(TX_MPDU_TOTAL_COUNT), N(TX_INACTIVE_BSS_DROP), N(TX_INACTIVE_STA_DROP),
	N(TX_FORWARD_OVERFLOW_DROP), N(TX_AP_BORADCAST_DROP), N(TX_INVALID_MSDUINFO_COUNT),
	N(TX_DROP_PID_COUNT), N(TX_IN_COUNT), N(TX_MSDUINFO_COUNT), N(TX_DIRECT_DEQUEUE_COUNT),
	N(TX_DIRECT_MSDUINFO_COUNT),
};

#undef N

static void c1_net_dev(struct seq_file *s, const char *tag, struct net_device *dev)
{
	struct rtnl_link_stats64 st;
	netdev_features_t f;

	if (!dev)
		return;
	dev_get_stats(dev, &st);
	f = dev->features;
	seq_printf(s, "%s %s mtu %u flags 0x%x carrier %d\n", tag, dev->name, dev->mtu,
		   dev->flags, netif_carrier_ok(dev));
	seq_printf(s, "  rx_packets %llu rx_bytes %llu rx_dropped %llu rx_errors %llu\n",
		   st.rx_packets, st.rx_bytes, st.rx_dropped, st.rx_errors);
	seq_printf(s, "  tx_packets %llu tx_bytes %llu tx_dropped %llu tx_errors %llu\n",
		   st.tx_packets, st.tx_bytes, st.tx_dropped, st.tx_errors);
	seq_printf(s, "  features ip_csum %d ipv6_csum %d hw_csum %d rxcsum %d sg %d tso %d gro %d\n",
		   !!(f & NETIF_F_IP_CSUM), !!(f & NETIF_F_IPV6_CSUM), !!(f & NETIF_F_HW_CSUM),
		   !!(f & NETIF_F_RXCSUM), !!(f & NETIF_F_SG), !!(f & NETIF_F_TSO),
		   !!(f & NETIF_F_GRO));
	seq_printf(s, "  queue stopped %d (txq 0..3: %d %d %d %d)\n",
		   netif_queue_stopped(dev),
		   dev->real_num_tx_queues > 0 ? netif_tx_queue_stopped(netdev_get_tx_queue(dev, 0)) : -1,
		   dev->real_num_tx_queues > 1 ? netif_tx_queue_stopped(netdev_get_tx_queue(dev, 1)) : -1,
		   dev->real_num_tx_queues > 2 ? netif_tx_queue_stopped(netdev_get_tx_queue(dev, 2)) : -1,
		   dev->real_num_tx_queues > 3 ? netif_tx_queue_stopped(netdev_get_tx_queue(dev, 3)) : -1);
}

static int c1_net_show(struct seq_file *s, void *v)
{
	struct GLUE_INFO *glue;
	struct ADAPTER *ad;
	struct GL_HIF_INFO *hif;
	int req, set, i;
	u32 calls;

	connac1_diag_ps_state(&req, &set, &calls);
	seq_printf(s, "power_save requested %d set %d (calls %u; -1 = not yet)\n", req, set, calls);
	seq_printf(s, "csum_offload parameter %d\n", connac1_csum_offload);

	connac1_glue_mutex_lock();
	glue = connac1_diag_get_glue();
	if (!glue || !glue->prAdapter) {
		seq_puts(s, "WLAN off\n");
		goto out;
	}
	ad = glue->prAdapter;
	hif = &glue->rHifInfo;

	c1_net_dev(s, "netdev", glue->prDevHandler);
	seq_printf(s, "fw csum offload %d flags 0x%x\n", ad->fgIsSupportCsumOffload,
		   ad->u4CSUMFlags);
	seq_printf(s, "msdu tokens %u used %u\n", hif->rTokenInfo.u4TokenNum,
		   hif->rTokenInfo.u4UsedCnt);
	for (i = 0; i < NUM_OF_TX_RING; i++) {
		struct RTMP_TX_RING *r = &hif->TxRing[i];

		if (!r->u4RingSize)
			continue;
		seq_printf(s, "tx ring[%d] hw %u size %u cpu %u dma %u used %u total %u\n", i,
			   r->u4RingIdx, r->u4RingSize, r->TxCpuIdx, r->TxDmaIdx, r->u4UsedCnt,
			   r->u4TotalCnt);
	}
	for (i = 0; i < NUM_OF_RX_RING; i++) {
		struct RTMP_RX_RING *r = &hif->RxRing[i];

		if (!r->u4RingSize)
			continue;
		seq_printf(s, "rx ring[%d] hw %u size %u buf %u cpu %u dma %u seg %d\n", i,
			   r->u4RingIdx, r->u4RingSize, r->u4BufSize, r->RxCpuIdx, r->RxDmaIdx,
			   r->fgRxSegPkt);
	}
	seq_puts(s, "rx counters (non-zero):\n");
	for (i = 0; i < RX_STATISTIC_COUNTER_NUM; i++) {
		u64 c = RX_GET_CNT(&ad->rRxCtrl, i);

		if (c)
			seq_printf(s, "  %s %llu\n", c1_rx_names[i] ? c1_rx_names[i] : "?", c);
	}
	seq_puts(s, "tx counters (non-zero):\n");
	for (i = 0; i < TX_STATISTIC_COUNTER_NUM; i++) {
		u32 c = TX_GET_CNT(&ad->rTxCtrl, i);

		if (c)
			seq_printf(s, "  %s %u\n", c1_tx_names[i] ? c1_tx_names[i] : "?", c);
	}
out:
	connac1_glue_mutex_unlock();
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(c1_net);

void connac1_diag_net_init(struct dentry *dir)
{
	debugfs_create_file("net", 0400, dir, NULL, &c1_net_fops);
	debugfs_create_file("filter", 0400, dir, NULL, &c1_filter_fops);
}
