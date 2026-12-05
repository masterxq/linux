// SPDX-License-Identifier: GPL-2.0-only
/*
 * SCO audio of the MT6785 consys Bluetooth controller.
 *
 * The controller does not carry synchronous (SCO/eSCO) data over HCI: it accepts HCI SCO
 * packets but does not transmit them, and it never delivers received ones. Its baseband
 * exchanges the air payload of the voice link with the host through two memory regions:
 *  - PKV: the packet indicator (interrupt, packet type, one valid bit per received packet) and
 *    the SRAM addresses of the current receive and transmit packets,
 *  - Bluetooth SRAM bank 2: the packet buffers.
 * With every interrupt (22.5 ms for the usual packet types) the host reads the received packets
 * and writes the same amount to send. The payload is the air data: transparent air mode (mSBC)
 * carries the frames as they are, CVSD air mode the CVSD bit stream (64 kbit/s, first bit in the
 * LSB). The controller does no voice coding.
 *
 * This file presents that interface to the Bluetooth core as ordinary HCI SCO packets of the
 * voice link, so SCO sockets work as with any other controller: transparent data is passed
 * through, CVSD air data is converted from and to the 16 bit linear PCM at 8 kHz that the host
 * stack uses as input coding. The link is taken from the (Synchronous) Connection Complete and
 * Disconnection Complete events on their way to the core. One voice link at a time.
 */

#include <linux/bitfield.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "btmtkstp.h"

#define PKV_RX_ADDR		0x140	/* SRAM address of the received packets */
#define PKV_TX_ADDR		0x144	/* SRAM address for the packets to send */
#define PKV_CTRL		0x148	/* packet indicator */
#define PKV_CTRL_VALID		GENMASK(17, 0)	/* bit n: received packet n is valid */
#define PKV_CTRL_TYPE		GENMASK(20, 18)
#define PKV_CTRL_TX_NREADY	BIT(21)
#define PKV_CTRL_RX_READY	BIT(22)
#define PKV_CTRL_TX_UNDERFLOW	BIT(23)
#define PKV_CTRL_RX_OVERFLOW	BIT(24)
#define PKV_CTRL_IRQ		BIT(31)
#define PKV_CTRL_CLEAR		(PKV_CTRL_TX_NREADY | PKV_CTRL_RX_READY | \
				 PKV_CTRL_TX_UNDERFLOW | PKV_CTRL_RX_OVERFLOW | PKV_CTRL_IRQ)
#define PKV_ADDR_MASK		GENMASK(15, 0)
#define PKV_ADDR_ASLEEP		0xdeadfeed	/* read back while the controller sleeps */

/* INFRA_MISC: bit 11 masks the interrupt of the packet interface towards the AP */
#define INFRA_MISC		0xf00
#define INFRA_MISC_BT_SCO_MASK	BIT(11)

#define SCO_HCI_MAX		120	/* payload of one HCI SCO packet (controller MTU 184) */
#define SCO_TX_MAX		720	/* transmit backlog in air bytes, four intervals */
#define SCO_IRQ_MAX		180	/* air bytes per interrupt and direction */

#define AIR_MODE_CVSD		0x02
#define AIR_MODE_TRANSPARENT	0x03

/*
 * Packet types of the indicator: length of one air packet and packets per interrupt. Packets
 * whose length is not a multiple of 4 are followed by 2 bytes of padding in the SRAM.
 */
static const struct {
	u8 len;
	u8 num;
} btmtkstp_sco_types[] = {
	{ 30, 6 }, { 60, 3 }, { 90, 2 }, { 120, 1 }, { 10, 18 }, { 20, 9 },
};

/* mSBC encoding of a silent frame (57 bytes), sent after the H2 header and before 1 pad byte */
static const u8 btmtkstp_msbc_silence[57] = {
	0xad, 0x00, 0x00, 0xc5, 0x00, 0x00, 0x00, 0x00, 0x77, 0x6d,
	0xb6, 0xdd, 0xdb, 0x6d, 0xb7, 0x76, 0xdb, 0x6d, 0xdd, 0xb6,
	0xdb, 0x77, 0x6d, 0xb6, 0xdd, 0xdb, 0x6d, 0xb7, 0x76, 0xdb,
	0x6d, 0xdd, 0xb6, 0xdb, 0x77, 0x6d, 0xb6, 0xdd, 0xdb, 0x6d,
	0xb7, 0x76, 0xdb, 0x6d, 0xdd, 0xb6, 0xdb, 0x77, 0x6d, 0xb6,
	0xdd, 0xdb, 0x6d, 0xb7, 0x76, 0xdb, 0x6c,
};

/* second byte of the H2 synchronization header, sequence numbers 0..3 */
static const u8 btmtkstp_h2_seq[4] = { 0x08, 0x38, 0xc8, 0xf8 };

struct btmtkstp_sco {
	struct device *dev;
	struct hci_dev *hdev;
	void __iomem *pkv;
	void __iomem *sram;
	resource_size_t sram_size;
	struct regmap *infracfg;
	int irq;

	struct work_struct work;
	struct mutex cfg_lock;		/* irq_on, interrupt and mask switching */
	bool irq_on;

	spinlock_t lock;		/* everything below up to dec */
	bool active;
	u16 handle;
	u8 air_mode;
	unsigned int link_seq;		/* counts voice links */
	unsigned int silence_seq;
	u8 tx[SCO_TX_MAX];
	unsigned int tx_len;
	struct btmtkstp_cvsd_enc enc;

	/* interrupt thread only */
	struct btmtkstp_cvsd_dec dec;
	unsigned int dec_seq;		/* link the decoder state belongs to */
};

/* ---------------------------------------------------------------- SRAM access */

static unsigned int btmtkstp_sco_stride(unsigned int len)
{
	return len % 4 ? len + 2 : len;
}

static bool btmtkstp_sco_span_ok(struct btmtkstp_sco *sco, u32 addr, unsigned int len,
				 unsigned int num)
{
	return (addr & PKV_ADDR_MASK) + btmtkstp_sco_stride(len) * num <= sco->sram_size;
}

/* the packet buffers take 16 bit accesses, whatever the packet length */
static void btmtkstp_sco_read(struct btmtkstp_sco *sco, u32 addr, u8 *buf, unsigned int len,
			      unsigned int num)
{
	void __iomem *src = sco->sram + (addr & PKV_ADDR_MASK);
	unsigned int p, i;

	for (p = 0; p < num; p++, src += btmtkstp_sco_stride(len))
		for (i = 0; i < len; i += 2)
			put_unaligned(__raw_readw(src + i), (u16 *)(buf + p * len + i));
}

static void btmtkstp_sco_write(struct btmtkstp_sco *sco, u32 addr, const u8 *buf,
			       unsigned int len, unsigned int num)
{
	void __iomem *dst = sco->sram + (addr & PKV_ADDR_MASK);
	unsigned int p, i;

	for (p = 0; p < num; p++, dst += btmtkstp_sco_stride(len))
		for (i = 0; i < len; i += 2)
			__raw_writew(get_unaligned((const u16 *)(buf + p * len + i)), dst + i);
}

/* ---------------------------------------------------------------- receive */

static struct sk_buff *btmtkstp_sco_skb(u16 handle, u8 status, const void *data, unsigned int len)
{
	struct hci_sco_hdr *hdr;
	struct sk_buff *skb;

	skb = bt_skb_alloc(HCI_SCO_HDR_SIZE + len, GFP_KERNEL);
	if (!skb)
		return NULL;
	hci_skb_pkt_type(skb) = HCI_SCODATA_PKT;
	hdr = skb_put(skb, HCI_SCO_HDR_SIZE);
	hdr->handle = cpu_to_le16(handle | (status << 12));
	hdr->dlen = len;
	skb_put_data(skb, data, len);
	return skb;
}

/* air packets -> HCI SCO packets on @q; CVSD is decoded to linear PCM */
static void btmtkstp_sco_rx(struct btmtkstp_sco *sco, const u8 *air, unsigned int len,
			    unsigned int num, u32 valid, u16 handle, u8 air_mode,
			    struct sk_buff_head *q)
{
	static const u8 cvsd_idle[SCO_IRQ_MAX] = { [0 ... SCO_IRQ_MAX - 1] = 0x55 };
	s16 pcm[SCO_IRQ_MAX];
	unsigned int p, n, off;

	for (p = 0; p < num; p++) {
		const u8 *pkt = air + p * len;
		/* Packet_Status_Flag 2: no data received */
		u8 status = valid & BIT(p) ? 0 : 2;
		struct sk_buff *skb;

		if (status)
			sco->hdev->stat.err_rx++;

		if (air_mode == AIR_MODE_TRANSPARENT) {
			skb = btmtkstp_sco_skb(handle, status, pkt, len);
			if (skb)
				__skb_queue_tail(q, skb);
			continue;
		}

		/* a lost packet decays to silence instead of feeding stale bits to the decoder */
		btmtkstp_cvsd_decode(&sco->dec, status ? cvsd_idle : pkt, len, pcm);
		n = 2 * len > SCO_HCI_MAX ? len : 2 * len;	/* bytes per HCI packet */
		for (off = 0; off < 2 * len; off += n) {
			skb = btmtkstp_sco_skb(handle, status, (u8 *)pcm + off, n);
			if (skb)
				__skb_queue_tail(q, skb);
		}
	}
}

/* ---------------------------------------------------------------- transmit */

/* one air packet to send: from the backlog, or silence; called with sco->lock held */
static void btmtkstp_sco_tx_packet(struct btmtkstp_sco *sco, u8 *pkt, unsigned int len)
{
	s16 zero[SCO_IRQ_MAX] = { };

	if (sco->tx_len >= len) {
		memcpy(pkt, sco->tx, len);
		sco->tx_len -= len;
		memmove(sco->tx, sco->tx + len, sco->tx_len);
		return;
	}

	/* underrun: silence */
	if (sco->air_mode == AIR_MODE_CVSD) {
		btmtkstp_cvsd_encode(&sco->enc, zero, len, pkt);
		return;
	}

	memset(pkt, 0, len);
	if (len >= 2 + sizeof(btmtkstp_msbc_silence)) {
		pkt[0] = 0x01;
		pkt[1] = btmtkstp_h2_seq[sco->silence_seq++ & 3];
		memcpy(pkt + 2, btmtkstp_msbc_silence, sizeof(btmtkstp_msbc_silence));
	}
}

/*
 * HCI SCO packet from the core. Returns true when it belongs to the voice link served here
 * (the skb is consumed), false to let it take the HCI path.
 */
bool btmtkstp_sco_send(struct btmtkstp_sco *sco, struct sk_buff *skb)
{
	s16 pcm[SCO_HCI_MAX / 2];
	u8 air[SCO_HCI_MAX / 2];
	const u8 *data;
	unsigned int len, n;
	u16 handle;

	if (!sco || skb->len < HCI_SCO_HDR_SIZE)
		return false;
	handle = hci_handle(__le16_to_cpu(hci_sco_hdr(skb)->handle));
	data = skb->data + HCI_SCO_HDR_SIZE;
	len = min_t(unsigned int, hci_sco_hdr(skb)->dlen, skb->len - HCI_SCO_HDR_SIZE);

	spin_lock(&sco->lock);
	if (!sco->active || handle != sco->handle) {
		spin_unlock(&sco->lock);
		return false;
	}

	if (sco->air_mode == AIR_MODE_CVSD) {
		/* 16 bit samples, one CVSD byte each */
		while (len >= 2) {
			n = min(len / 2, (unsigned int)ARRAY_SIZE(pcm));
			if (sco->tx_len + n > SCO_TX_MAX) {
				/* backlog full: drop */
				sco->hdev->stat.err_tx++;
				break;
			}
			memcpy(pcm, data, 2 * n);
			btmtkstp_cvsd_encode(&sco->enc, pcm, n, air);
			memcpy(sco->tx + sco->tx_len, air, n);
			sco->tx_len += n;
			data += 2 * n;
			len -= 2 * n;
		}
	} else if (sco->tx_len + len <= SCO_TX_MAX) {
		/* whole packets only, so the frames stay aligned to the air packets */
		memcpy(sco->tx + sco->tx_len, data, len);
		sco->tx_len += len;
	} else {
		sco->hdev->stat.err_tx++;
	}
	spin_unlock(&sco->lock);

	sco->hdev->stat.byte_tx += skb->len;
	kfree_skb(skb);
	return true;
}

/* ---------------------------------------------------------------- interrupt */

static irqreturn_t btmtkstp_sco_irq(int irq, void *data)
{
	struct btmtkstp_sco *sco = data;
	u8 rx[SCO_IRQ_MAX], tx[SCO_IRQ_MAX];
	unsigned int type, len, num, p;
	struct sk_buff_head q;
	struct sk_buff *skb;
	u32 ctrl, rx_addr, tx_addr;
	unsigned int seq;
	u16 handle;
	u8 air_mode;
	bool active;

	ctrl = readl(sco->pkv + PKV_CTRL);
	type = FIELD_GET(PKV_CTRL_TYPE, ctrl);
	if (!(ctrl & PKV_CTRL_IRQ) || type >= ARRAY_SIZE(btmtkstp_sco_types))
		goto clear;

	spin_lock(&sco->lock);
	active = sco->active;
	handle = sco->handle;
	air_mode = sco->air_mode;
	seq = sco->link_seq;
	spin_unlock(&sco->lock);
	if (!active)
		goto clear;
	if (seq != sco->dec_seq) {
		btmtkstp_cvsd_dec_init(&sco->dec);
		sco->dec_seq = seq;
	}

	len = btmtkstp_sco_types[type].len;
	num = btmtkstp_sco_types[type].num;
	rx_addr = readl(sco->pkv + PKV_RX_ADDR);
	tx_addr = readl(sco->pkv + PKV_TX_ADDR);
	if (rx_addr == PKV_ADDR_ASLEEP || tx_addr == PKV_ADDR_ASLEEP ||
	    !btmtkstp_sco_span_ok(sco, rx_addr, len, num) ||
	    !btmtkstp_sco_span_ok(sco, tx_addr, len, num)) {
		dev_warn_ratelimited(sco->dev, "SCO packet addresses unusable (0x%08x, 0x%08x)\n",
				     rx_addr, tx_addr);
		goto clear;
	}

	btmtkstp_sco_read(sco, rx_addr, rx, len, num);

	spin_lock(&sco->lock);
	for (p = 0; p < num; p++)
		btmtkstp_sco_tx_packet(sco, tx + p * len, len);
	spin_unlock(&sco->lock);
	btmtkstp_sco_write(sco, tx_addr, tx, len, num);

	writel(readl(sco->pkv + PKV_CTRL) & ~PKV_CTRL_CLEAR, sco->pkv + PKV_CTRL);

	/* the core drops the link before its Disconnection Complete arrives */
	if (!hci_conn_hash_lookup_handle(sco->hdev, handle))
		return IRQ_HANDLED;

	__skb_queue_head_init(&q);
	btmtkstp_sco_rx(sco, rx, len, num, FIELD_GET(PKV_CTRL_VALID, ctrl), handle, air_mode, &q);
	while ((skb = __skb_dequeue(&q))) {
		sco->hdev->stat.byte_rx += skb->len;
		hci_recv_frame(sco->hdev, skb);
	}
	return IRQ_HANDLED;

clear:
	writel(readl(sco->pkv + PKV_CTRL) & ~PKV_CTRL_CLEAR, sco->pkv + PKV_CTRL);
	return IRQ_HANDLED;
}

/* ---------------------------------------------------------------- link state */

static void btmtkstp_sco_apply(struct btmtkstp_sco *sco, bool on)
{
	mutex_lock(&sco->cfg_lock);
	if (on && !sco->irq_on) {
		writel(readl(sco->pkv + PKV_CTRL) & ~PKV_CTRL_CLEAR, sco->pkv + PKV_CTRL);
		regmap_update_bits(sco->infracfg, INFRA_MISC, INFRA_MISC_BT_SCO_MASK, 0);
		enable_irq(sco->irq);
		sco->irq_on = true;
	} else if (!on && sco->irq_on) {
		regmap_update_bits(sco->infracfg, INFRA_MISC, INFRA_MISC_BT_SCO_MASK,
				   INFRA_MISC_BT_SCO_MASK);
		disable_irq(sco->irq);
		sco->irq_on = false;
	}
	mutex_unlock(&sco->cfg_lock);
}

static void btmtkstp_sco_work(struct work_struct *work)
{
	struct btmtkstp_sco *sco = container_of(work, struct btmtkstp_sco, work);
	bool on;

	spin_lock(&sco->lock);
	on = sco->active;
	spin_unlock(&sco->lock);
	btmtkstp_sco_apply(sco, on);
}

static void btmtkstp_sco_start(struct btmtkstp_sco *sco, u16 handle, u8 air_mode)
{
	if (air_mode != AIR_MODE_CVSD && air_mode != AIR_MODE_TRANSPARENT) {
		bt_dev_warn(sco->hdev, "SCO air mode 0x%02x not supported", air_mode);
		return;
	}

	spin_lock(&sco->lock);
	if (sco->active) {
		spin_unlock(&sco->lock);
		bt_dev_warn(sco->hdev, "second voice link 0x%04x without audio", handle);
		return;
	}
	sco->active = true;
	sco->handle = handle;
	sco->air_mode = air_mode;
	sco->tx_len = 0;
	sco->silence_seq = 0;
	sco->link_seq++;
	btmtkstp_cvsd_enc_init(&sco->enc);
	spin_unlock(&sco->lock);

	bt_dev_info(sco->hdev, "voice link 0x%04x, %s, over the SCO packet interface", handle,
		    air_mode == AIR_MODE_CVSD ? "CVSD" : "transparent");
	schedule_work(&sco->work);
}

/* @handle U16_MAX: whatever link is active */
static void btmtkstp_sco_end(struct btmtkstp_sco *sco, u16 handle)
{
	spin_lock(&sco->lock);
	if (!sco->active || (handle != U16_MAX && handle != sco->handle)) {
		spin_unlock(&sco->lock);
		return;
	}
	sco->active = false;
	spin_unlock(&sco->lock);
	schedule_work(&sco->work);
}

/* complete HCI event on its way to the core */
void btmtkstp_sco_event(struct btmtkstp_sco *sco, const struct sk_buff *skb)
{
	const struct hci_event_hdr *hdr = (const void *)skb->data;
	const u8 *p = skb->data + HCI_EVENT_HDR_SIZE;

	if (!sco || skb->len < HCI_EVENT_HDR_SIZE || skb->len < HCI_EVENT_HDR_SIZE + hdr->plen)
		return;

	switch (hdr->evt) {
	case HCI_EV_SYNC_CONN_COMPLETE: {
		const struct hci_ev_sync_conn_complete *ev = (const void *)p;

		if (hdr->plen >= sizeof(*ev) && !ev->status)
			btmtkstp_sco_start(sco, __le16_to_cpu(ev->handle) & HCI_CONN_HANDLE_MAX,
					   ev->air_mode);
		break;
	}
	case HCI_EV_CONN_COMPLETE: {
		const struct hci_ev_conn_complete *ev = (const void *)p;

		/* SCO links set up without the synchronous commands use the voice setting: CVSD */
		if (hdr->plen >= sizeof(*ev) && !ev->status && ev->link_type == SCO_LINK)
			btmtkstp_sco_start(sco, __le16_to_cpu(ev->handle) & HCI_CONN_HANDLE_MAX,
					   AIR_MODE_CVSD);
		break;
	}
	case HCI_EV_CMD_COMPLETE: {
		const struct hci_ev_cmd_complete *ev = (const void *)p;

		/* a reset ends all links without Disconnection Complete events */
		if (hdr->plen >= sizeof(*ev) && __le16_to_cpu(ev->opcode) == HCI_OP_RESET)
			btmtkstp_sco_end(sco, U16_MAX);
		break;
	}
	case HCI_EV_DISCONN_COMPLETE: {
		const struct hci_ev_disconn_complete *ev = (const void *)p;

		if (hdr->plen >= sizeof(*ev) && !ev->status)
			btmtkstp_sco_end(sco, __le16_to_cpu(ev->handle) & HCI_CONN_HANDLE_MAX);
		break;
	}
	}
}

/* controller off or reset: no voice link left */
void btmtkstp_sco_stop(struct btmtkstp_sco *sco)
{
	if (!sco)
		return;
	spin_lock(&sco->lock);
	sco->active = false;
	spin_unlock(&sco->lock);
	cancel_work_sync(&sco->work);
	btmtkstp_sco_apply(sco, false);
}

/* ---------------------------------------------------------------- probe */

static void btmtkstp_sco_release(void *data)
{
	btmtkstp_sco_stop(data);
}

/*
 * The packet interface is optional: without its registers in the device tree the controller
 * works without voice links.
 */
struct btmtkstp_sco *btmtkstp_sco_probe(struct device *dev, struct hci_dev *hdev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct btmtkstp_sco *sco;
	struct resource *res;
	int ret;

	if (!platform_get_resource_byname(pdev, IORESOURCE_MEM, "pkv"))
		return NULL;

	sco = devm_kzalloc(dev, sizeof(*sco), GFP_KERNEL);
	if (!sco)
		return ERR_PTR(-ENOMEM);
	sco->dev = dev;
	sco->hdev = hdev;
	spin_lock_init(&sco->lock);
	mutex_init(&sco->cfg_lock);
	INIT_WORK(&sco->work, btmtkstp_sco_work);

	sco->pkv = devm_platform_ioremap_resource_byname(pdev, "pkv");
	if (IS_ERR(sco->pkv))
		return ERR_CAST(sco->pkv);
	sco->sram = devm_platform_ioremap_resource_byname(pdev, "sram");
	if (IS_ERR(sco->sram))
		return ERR_CAST(sco->sram);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	sco->sram_size = resource_size(res);

	sco->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
	if (IS_ERR(sco->infracfg))
		return ERR_PTR(dev_err_probe(dev, PTR_ERR(sco->infracfg), "no infracfg\n"));

	/* masked until a voice link exists; the interface is only reachable with BT on */
	ret = regmap_update_bits(sco->infracfg, INFRA_MISC, INFRA_MISC_BT_SCO_MASK,
				 INFRA_MISC_BT_SCO_MASK);
	if (ret)
		return ERR_PTR(ret);

	sco->irq = platform_get_irq(pdev, 0);
	if (sco->irq < 0)
		return ERR_PTR(sco->irq);
	ret = devm_request_threaded_irq(dev, sco->irq, NULL, btmtkstp_sco_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "btmtkstp-sco", sco);
	if (ret)
		return ERR_PTR(dev_err_probe(dev, ret, "SCO interrupt\n"));

	ret = devm_add_action_or_reset(dev, btmtkstp_sco_release, sco);
	if (ret)
		return ERR_PTR(ret);
	return sco;
}
