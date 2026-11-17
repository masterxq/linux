// SPDX-License-Identifier: GPL-2.0
/*
 * lisbon (Motorola Moto G60s, MT6785): boot diagnostics of the ECCCI port.
 *
 * debugfs lisbon-modem/
 *   packets   last 256 CCCI headers per direction and queue (no payload):
 *             time, queue, channel, data[0], data[1], seq, length, result
 *   queues    per CCIF queue: packets and errors in both directions, the live
 *             ring buffer control words (normal and exception ring) and two
 *             snapshots: at the HS2 timeout and before the switch to the
 *             exception ring
 *   features  runtime feature exchange at HS1: what the MD asked for, what
 *             the AP side supports and what was answered (first data words)
 *   smem      share memory region table (id, offset, size, AP and MD view)
 *
 * The ring control words live in the CCISM_MCU share memory and are written
 * by both sides: rx.write and tx.read by the MD, rx.read and tx.write by the
 * AP, so one table shows both sides.
 */

#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/timekeeping.h>

#include "ccci_config.h"
#include "ccci_core.h"
#include "ccci_modem.h"
#include "modem_sys.h"
#include "lisbon_plat.h"

#define PKT_TRACE	256

struct pkt_ev {
	u64 ns;
	u8 tx;
	u8 qno;
	u16 channel;
	u32 data0;
	u32 data1;
	u16 seq;
	u16 assert_bit;
	u32 reserved;
	int len;
	int ret;
};

static struct {
	spinlock_t lock;
	struct pkt_ev ev[PKT_TRACE];
	unsigned int head;
	unsigned int count;
	u32 rx_pkts[LISBON_DIAG_QUEUES];
	u32 rx_err[LISBON_DIAG_QUEUES];
	int rx_last_err[LISBON_DIAG_QUEUES];
	u32 tx_pkts[LISBON_DIAG_QUEUES];
	u32 tx_err[LISBON_DIAG_QUEUES];
	int tx_last_err[LISBON_DIAG_QUEUES];
} pt = {
	.lock = __SPIN_LOCK_UNLOCKED(pt.lock),
};

void lisbon_diag_pkt(int tx, int qno, const void *hdr, int len, int ret)
{
	const struct ccci_header *h = hdr;
	unsigned long flags;
	struct pkt_ev *e;

	if (qno < 0 || qno >= LISBON_DIAG_QUEUES)
		qno = LISBON_DIAG_QUEUES - 1;
	spin_lock_irqsave(&pt.lock, flags);
	e = &pt.ev[pt.head];
	memset(e, 0, sizeof(*e));
	e->ns = ktime_get_boottime_ns();
	e->tx = !!tx;
	e->qno = qno;
	if (h) {
		e->channel = h->channel;
		e->data0 = h->data[0];
		e->data1 = h->data[1];
		e->seq = h->seq_num;
		e->assert_bit = h->assert_bit;
		e->reserved = h->reserved;
	}
	e->len = len;
	e->ret = ret;
	pt.head = (pt.head + 1) % PKT_TRACE;
	if (pt.count < PKT_TRACE)
		pt.count++;
	if (tx) {
		pt.tx_pkts[qno]++;
		if (ret < 0) {
			pt.tx_err[qno]++;
			pt.tx_last_err[qno] = ret;
		}
	} else {
		pt.rx_pkts[qno]++;
		if (ret < 0) {
			pt.rx_err[qno]++;
			pt.rx_last_err[qno] = ret;
		}
	}
	spin_unlock_irqrestore(&pt.lock, flags);
}

void lisbon_diag_pkt_reset(void)
{
	unsigned long flags;

	spin_lock_irqsave(&pt.lock, flags);
	memset(pt.ev, 0, sizeof(pt.ev));
	pt.head = 0;
	pt.count = 0;
	memset(pt.rx_pkts, 0, sizeof(pt.rx_pkts));
	memset(pt.rx_err, 0, sizeof(pt.rx_err));
	memset(pt.rx_last_err, 0, sizeof(pt.rx_last_err));
	memset(pt.tx_pkts, 0, sizeof(pt.tx_pkts));
	memset(pt.tx_err, 0, sizeof(pt.tx_err));
	memset(pt.tx_last_err, 0, sizeof(pt.tx_last_err));
	spin_unlock_irqrestore(&pt.lock, flags);
}

static int packets_show(struct seq_file *m, void *v)
{
	unsigned int i, idx, n;
	unsigned long flags;
	struct pkt_ev *copy;

	copy = kcalloc(PKT_TRACE, sizeof(*copy), GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	spin_lock_irqsave(&pt.lock, flags);
	n = pt.count;
	idx = (pt.head + PKT_TRACE - n) % PKT_TRACE;
	for (i = 0; i < n; i++)
		copy[i] = pt.ev[(idx + i) % PKT_TRACE];
	spin_unlock_irqrestore(&pt.lock, flags);
	seq_puts(m, "time          dir q  ch    data0      data1      seq   a reserved   len    ret\n");
	for (i = 0; i < n; i++)
		seq_printf(m, "[%5llu.%03llu] %s %2u %5u 0x%08x 0x%08x %5u %u 0x%08x %6d %d\n",
			   copy[i].ns / NSEC_PER_SEC,
			   (copy[i].ns % NSEC_PER_SEC) / NSEC_PER_MSEC,
			   copy[i].tx ? "tx" : "rx", copy[i].qno,
			   copy[i].channel, copy[i].data0, copy[i].data1,
			   copy[i].seq, copy[i].assert_bit, copy[i].reserved,
			   copy[i].len, copy[i].ret);
	kfree(copy);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(packets);

static int queues_show(struct seq_file *m, void *v)
{
	int i;

	seq_puts(m, "q  rx_pkts rx_err last   tx_pkts tx_err last\n");
	for (i = 0; i < LISBON_DIAG_QUEUES; i++)
		seq_printf(m, "%2d %7u %6u %6d %7u %6u %6d\n", i,
			   pt.rx_pkts[i], pt.rx_err[i], pt.rx_last_err[i],
			   pt.tx_pkts[i], pt.tx_err[i], pt.tx_last_err[i]);
	lisbon_ccif_rings_show(m);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(queues);

/* runtime features: index = feature id */
struct feat_ev {
	u8 valid;
	u8 md;		/* MD query: support_mask | version << 4 */
	u8 ap;		/* AP side config */
	u8 answered;
	u8 ans;		/* answer: support_mask | version << 4 */
	u32 data_len;
	u32 data[4];
};

static struct feat_ev feat[64];
static u64 feat_ns;

static u8 feat_byte(const void *fs)
{
	const struct ccci_feature_support *f = fs;

	return f->support_mask | (f->version << 4);
}

void lisbon_diag_feature_query(int id, const void *md_fs, const void *ap_fs)
{
	if (id < 0 || id >= ARRAY_SIZE(feat))
		return;
	if (id == 0) {
		memset(feat, 0, sizeof(feat));
		feat_ns = ktime_get_boottime_ns();
	}
	feat[id].valid = 1;
	feat[id].md = feat_byte(md_fs);
	feat[id].ap = feat_byte(ap_fs);
}

void lisbon_diag_feature_answer(const void *rt_feature, const void *data)
{
	const struct ccci_runtime_feature *f = rt_feature;
	unsigned int id = f->feature_id;
	u32 n;

	if (id >= ARRAY_SIZE(feat))
		return;
	feat[id].answered = 1;
	feat[id].ans = feat_byte(&f->support_info);
	feat[id].data_len = f->data_len;
	memset(feat[id].data, 0, sizeof(feat[id].data));
	n = min_t(u32, f->data_len, sizeof(feat[id].data));
	if (data && n)
		memcpy(feat[id].data, data, n);
}

static const char *mask_name(u8 b)
{
	switch (b & 0xf) {
	case CCCI_FEATURE_NOT_EXIST: return "not-exist";
	case CCCI_FEATURE_NOT_SUPPORT: return "no";
	case CCCI_FEATURE_MUST_SUPPORT: return "must";
	case CCCI_FEATURE_OPTIONAL_SUPPORT: return "optional";
	case CCCI_FEATURE_SUPPORT_BACKWARD_COMPAT: return "backward";
	default: return "?";
	}
}

static int features_show(struct seq_file *m, void *v)
{
	int i;

	if (!feat_ns) {
		seq_puts(m, "no feature query from the MD yet\n");
		return 0;
	}
	seq_printf(m, "query at [%llu.%03llu]\n", feat_ns / NSEC_PER_SEC,
		   (feat_ns % NSEC_PER_SEC) / NSEC_PER_MSEC);
	seq_puts(m, "id md(mask/ver)   ap(mask/ver)   answer(mask/ver) len data\n");
	for (i = 0; i < ARRAY_SIZE(feat); i++) {
		if (!feat[i].valid)
			continue;
		seq_printf(m, "%2d %-9s/%u    %-9s/%u    ", i,
			   mask_name(feat[i].md), feat[i].md >> 4,
			   mask_name(feat[i].ap), feat[i].ap >> 4);
		if (feat[i].answered)
			seq_printf(m, "%-9s/%u %3u 0x%08x 0x%08x 0x%08x 0x%08x\n",
				   mask_name(feat[i].ans), feat[i].ans >> 4,
				   feat[i].data_len, feat[i].data[0],
				   feat[i].data[1], feat[i].data[2],
				   feat[i].data[3]);
		else
			seq_puts(m, "-\n");
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(features);

static void show_regions(struct seq_file *m, const char *title,
			 struct ccci_smem_region *r)
{
	int i;

	seq_printf(m, "%s:\n", title);
	if (!r) {
		seq_puts(m, "  (none)\n");
		return;
	}
	for (i = 0; i < SMEM_USER_MAX && r[i].id != SMEM_USER_MAX; i++)
		seq_printf(m, "  id %2u off 0x%08x size 0x%08x flag 0x%x ap 0x%llx md 0x%llx %s\n",
			   r[i].id, r[i].offset, r[i].size, r[i].flag,
			   (u64)r[i].base_ap_view_phy,
			   (u64)r[i].base_md_view_phy,
			   r[i].base_ap_view_vir ? "mapped" : "-");
}

static int smem_show(struct seq_file *m, void *v)
{
	struct ccci_modem *md = ccci_md_get_modem_by_id(MD_SYS1);
	struct ccci_mem_layout *ml;

	if (!md) {
		seq_puts(m, "modem not probed\n");
		return 0;
	}
	ml = &md->mem_layout;
	seq_printf(m, "noncacheable total: ap 0x%llx md 0x%llx size 0x%x\n",
		   (u64)ml->md_bank4_noncacheable_total.base_ap_view_phy,
		   (u64)ml->md_bank4_noncacheable_total.base_md_view_phy,
		   ml->md_bank4_noncacheable_total.size);
	seq_printf(m, "cacheable total:    ap 0x%llx md 0x%llx size 0x%x\n",
		   (u64)ml->md_bank4_cacheable_total.base_ap_view_phy,
		   (u64)ml->md_bank4_cacheable_total.base_md_view_phy,
		   ml->md_bank4_cacheable_total.size);
	show_regions(m, "noncacheable regions", ml->md_bank4_noncacheable);
	show_regions(m, "cacheable regions", ml->md_bank4_cacheable);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(smem);

void lisbon_trace_init(struct dentry *dir)
{
	debugfs_create_file("packets", 0444, dir, NULL, &packets_fops);
	debugfs_create_file("queues", 0444, dir, NULL, &queues_fops);
	debugfs_create_file("features", 0444, dir, NULL, &features_fops);
	debugfs_create_file("smem", 0444, dir, NULL, &smem_fops);
}
