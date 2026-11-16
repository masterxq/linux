// SPDX-License-Identifier: GPL-2.0-only
/*
 * lisbon bring-up diagnostics for gen4m on the CONNAC1 consys (no hardware access of its own
 * except the register snapshots below, which only run where gen4m itself reads these registers).
 *
 * debugfs /sys/kernel/debug/<wifi device>/ (e.g. 18000000.wifi):
 *   regtrace  host register accesses of gen4m (kalDevRegRead/Write), same line format as the
 *             4.14 WLTRC instrumentation: "WLTRC n R|W cr= bus= v= caller t_us=" (write: reset)
 *   initlog   INIT commands sent and INIT events received (header + first bytes, hex)
 *   snapshot  decoded CONN_HIF_ON / WFDMA registers: before the first INIT command (driver own
 *             just taken), on an INIT event error or timeout, CONN_HIF_ON only after a failed
 *             wifi_on (consys still powered, ownership unknown)
 *   stats     IRQ count, reserved pool, MSDU buffers, INIT command/event counters
 *   net       data path while WLAN is on (connac1_diag_net.c): netdev counters and features,
 *             gen4m RX/TX counters with drop reasons, MSDU tokens, ring indices, power save
 * Module parameters (/sys/module/wlan_drv_gen4m_6785/parameters/):
 *   trace_mcr   size of the register trace in entries (read at probe; 0 = off)
 *   trace_ring  0: keep the first trace_mcr accesses after "wifi_on", 1: keep the last ones
 *   snap_print  also print snapshots to the kernel log
 *   dump_init   bytes per INIT command/event kept in initlog (0..96)
 *   power_save  -1: as cfg80211 requests, 0: always off, 1: on. cfg80211 requests off when the
 *               interface comes up: wlanCreateWirelessDevice() assigns wiphy->flags without
 *               WIPHY_FLAG_PS_ON_BY_DEFAULT (CONFIG_CFG80211_DEFAULT_PS has no effect), the same
 *               result as Android/4.14 ("set_power_mgmt enabled=0"); "iw ... set power_save on"
 *               switches it on.
 * Everything is reset when wifi_on is switched on.
 */

#include <linux/atomic.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/vmalloc.h>

#include "connac1_glue.h"

static int trace_mcr = 4096;
module_param(trace_mcr, int, 0444);
MODULE_PARM_DESC(trace_mcr, "lisbon diag: register trace entries (0 = off), allocated at probe");
static bool trace_ring;
module_param(trace_ring, bool, 0644);
MODULE_PARM_DESC(trace_ring, "lisbon diag: 0 = keep the first accesses after wifi_on, 1 = the last");
static bool snap_print = true;
module_param(snap_print, bool, 0644);
MODULE_PARM_DESC(snap_print, "lisbon diag: print register snapshots to the kernel log");
static int dump_init = 64;
module_param(dump_init, int, 0644);
MODULE_PARM_DESC(dump_init, "lisbon diag: bytes per INIT command/event kept in initlog (0..96)");

static int power_save = -1;
module_param(power_save, int, 0644);
MODULE_PARM_DESC(power_save, "lisbon: 802.11 power save: -1 as requested by cfg80211/iw, 0 always off, 1 on");

/* ------------------------------------------------------------------ register trace */

struct c1_rt {
	u64 t_ns;
	void *caller;
	u32 cr, bus, val;
	char op;
};

static struct c1_rt *c1_rt_buf;
static u32 c1_rt_size;
static atomic_t c1_rt_n = ATOMIC_INIT(0);
static u64 c1_t0;

void connac1_diag_reg(char op, u32 cr, u32 bus, u32 val, void *caller)
{
	struct c1_rt *e;
	u32 n;

	if (!c1_rt_buf)
		return;
	n = (u32)atomic_inc_return(&c1_rt_n) - 1;
	if (n >= c1_rt_size) {
		if (!trace_ring)
			return;
		n %= c1_rt_size;
	}
	e = &c1_rt_buf[n];
	e->op = 0;
	e->t_ns = ktime_get_ns();
	e->caller = caller;
	e->cr = cr;
	e->bus = bus;
	e->val = val;
	smp_wmb();
	e->op = op;
}

/* ------------------------------------------------------------------ INIT command/event log */

#define C1_IL_MAX	64
#define C1_IL_DATA	96

struct c1_il {
	u64 t_ns;
	u32 len;
	s32 status;
	u8 dir;		/* 'T' command, 'R' event, 'X' event timeout */
	u8 id, seq, want_id, want_seq, kept;
	u8 data[C1_IL_DATA];
};

static DEFINE_SPINLOCK(c1_lock);
static struct c1_il c1_il[C1_IL_MAX];
static u32 c1_il_n;
static u32 c1_cmds, c1_evt_ok, c1_evt_bad, c1_evt_timeout, c1_scatter, c1_scatter_bytes;
static bool c1_first_cmd_done;

static void c1_il_add(u8 dir, u8 id, u8 seq, u8 want_id, u8 want_seq, const void *buf,
		      u32 len, s32 status)
{
	struct c1_il *e;
	unsigned long flags;
	u32 keep = clamp(dump_init, 0, C1_IL_DATA);

	spin_lock_irqsave(&c1_lock, flags);
	if (c1_il_n < C1_IL_MAX) {
		e = &c1_il[c1_il_n++];
		e->t_ns = ktime_get_ns();
		e->dir = dir;
		e->id = id;
		e->seq = seq;
		e->want_id = want_id;
		e->want_seq = want_seq;
		e->len = len;
		e->status = status;
		e->kept = buf ? min(keep, len) : 0;
		if (e->kept)
			memcpy(e->data, buf, e->kept);
	}
	spin_unlock_irqrestore(&c1_lock, flags);
}

/* ------------------------------------------------------------------ register snapshots */

#define C1_SNAP_SIZE	(24 * 1024)
static char *c1_snap;
static size_t c1_snap_len;
static u32 c1_snap_n;

static __printf(1, 2) void c1_snap_add(const char *fmt, ...)
{
	char line[256];
	unsigned long flags;
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vscnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	if (snap_print)
		pr_info("connac1-diag: %s", line);
	spin_lock_irqsave(&c1_lock, flags);
	if (c1_snap && c1_snap_len + n < C1_SNAP_SIZE) {
		memcpy(c1_snap + c1_snap_len, line, n);
		c1_snap_len += n;
	}
	spin_unlock_irqrestore(&c1_lock, flags);
}

static u32 c1_ms(u64 t_ns, u32 *frac)
{
	u64 d = t_ns > c1_t0 ? t_ns - c1_t0 : 0;
	u32 us = (u32)div_u64(d, 1000);

	*frac = us % 1000;
	return us / 1000;
}

/*
 * Offsets in the 1 MiB window at 0x18000000 (bus = cr for these, see the 4.14 WLTRC trace).
 * Only registers without read side effects; 0x7004 (IRQ_STAT) and the 0x71xx debug block,
 * which gen4m drives with selector writes, are left out.
 */
void connac1_diag_snapshot(void __iomem *csr, const char *why, bool wfdma)
{
	static const u8 tx_rings[] = { 0, 3, 15 };	/* data, FWDL, command (connac_bus_info) */
	u32 lp, ena, mdlp, mdena, sta, msk, glo, frac, ms, i;

	if (!csr)
		return;
	ms = c1_ms(ktime_get_ns(), &frac);
	c1_snap_add("=== snapshot %u \"%s\" t=%u.%03u ms after wifi_on\n", ++c1_snap_n, why, ms,
		    frac);
	lp = readl(csr + 0x7000);
	ena = readl(csr + 0x7008);
	mdlp = readl(csr + 0x7030);
	mdena = readl(csr + 0x7038);
	c1_snap_add("HIF_ON LPCTL(7000)=%08x [bit0 %s, hclk b17:16=%u] IRQ_ENA(7008)=%08x MD_LPCTL(7030)=%08x MD_IRQ_ENA(7038)=%08x\n",
		    lp, (lp & BIT(0)) ? "fw-own" : "driver-own", (lp >> 16) & 3, ena, mdlp, mdena);
	if (!wfdma)
		return;
	sta = readl(csr + 0x4200);
	msk = readl(csr + 0x4204);
	glo = readl(csr + 0x4208);
	c1_snap_add("WFDMA INT_STA(4200)=%08x [rx0 %u rx1 %u tx0 %u tx3 %u tx15 %u mcu2host %u] INT_ENA(4204)=%08x\n",
		    sta, !!(sta & BIT(0)), !!(sta & BIT(1)), !!(sta & BIT(4)), !!(sta & BIT(7)),
		    !!(sta & BIT(19)), !!(sta & BIT(29)), msk);
	c1_snap_add("WFDMA GLO_CFG(4208)=%08x [tx_en %u tx_busy %u rx_en %u rx_busy %u] RST_PTR(420c)=%08x PAUSE_TX_Q(4224)=%08x\n",
		    glo, glo & 1, (glo >> 1) & 1, (glo >> 2) & 1, (glo >> 3) & 1,
		    readl(csr + 0x420c), readl(csr + 0x4224));
	c1_snap_add("WFDMA HIF_RST(4100)=%08x 4154=%08x SLPPROT(4160)=%08x 41f4=%08x 4260=%08x 4264=%08x DUMMY(40a8)=%08x\n",
		    readl(csr + 0x4100), readl(csr + 0x4154), readl(csr + 0x4160),
		    readl(csr + 0x41f4), readl(csr + 0x4260), readl(csr + 0x4264),
		    readl(csr + 0x40a8));
	for (i = 0; i < ARRAY_SIZE(tx_rings); i++) {
		void __iomem *r = csr + 0x4300 + 0x10 * tx_rings[i];

		c1_snap_add("TX%-2u base %08x cnt %4u cidx %4u didx %4u\n", tx_rings[i],
			    readl(r), readl(r + 4), readl(r + 8), readl(r + 12));
	}
	for (i = 0; i < 2; i++) {
		void __iomem *r = csr + 0x4400 + 0x10 * i;

		c1_snap_add("RX%-2u base %08x cnt %4u cidx %4u didx %4u\n", i,
			    readl(r), readl(r + 4), readl(r + 8), readl(r + 12));
	}
}

void connac1_diag_init_cmd(void __iomem *csr, u8 cid, u8 seq, const void *buf, u32 len)
{
	if (!c1_first_cmd_done) {
		c1_first_cmd_done = true;
		connac1_diag_snapshot(csr, "before the first INIT command", true);
	}
	if (cid == 0) {		/* firmware scatter: count only */
		c1_scatter++;
		c1_scatter_bytes += len;
		return;
	}
	c1_cmds++;
	c1_il_add('T', cid, seq, 0, 0, buf, len, 0);
}

void connac1_diag_init_evt(void __iomem *csr, const void *buf, u32 len, u8 eid, u8 seq,
			   u8 want_eid, u8 want_seq, int status)
{
	if (!buf) {
		c1_evt_timeout++;
		c1_il_add('X', 0, 0, want_eid, want_seq, NULL, 0, status);
		connac1_diag_snapshot(csr, "INIT event timeout", true);
		return;
	}
	if (status)
		c1_evt_bad++;
	else
		c1_evt_ok++;
	c1_il_add('R', eid, seq, want_eid, want_seq, buf, len, status);
	if (status)
		connac1_diag_snapshot(csr, "INIT event mismatch", true);
}

/* ------------------------------------------------------------------ power save, glue */

static void *c1_glue;
static int c1_ps_req = -1, c1_ps_set = -1;
static u32 c1_ps_calls;

bool connac1_diag_power_save(u8 bss, bool requested)
{
	bool on = power_save < 0 ? requested : !!power_save;

	c1_ps_req = requested;
	c1_ps_set = on;
	c1_ps_calls++;
	pr_info("connac1: power save bss %u: requested %d, set %d (power_save=%d)\n", bss,
		requested, on, power_save);
	return on;
}

void connac1_diag_ps_state(int *req, int *set, u32 *calls)
{
	*req = c1_ps_req;
	*set = c1_ps_set;
	*calls = c1_ps_calls;
}

/* glBusSetIrq()/glBusFreeIrq(): the GLUE_INFO of the running WLAN, for debugfs "net" */
void connac1_diag_set_glue(void *glue)
{
	WRITE_ONCE(c1_glue, glue);
}

void *connac1_diag_get_glue(void)
{
	return READ_ONCE(c1_glue);
}

/* ------------------------------------------------------------------ IRQ, pool */

static atomic_t c1_irq_n = ATOMIC_INIT(0);
static u64 c1_irq_last;
static phys_addr_t c1_pool_pa;
static u64 c1_pool_size;
static u32 c1_pool_used, c1_msdu_ok, c1_msdu_want;

void connac1_diag_irq(void)
{
	atomic_inc(&c1_irq_n);
	c1_irq_last = ktime_get_ns();
}

void connac1_diag_pool(phys_addr_t pa, u64 size, u32 used, u32 msdu_ok, u32 msdu_want)
{
	c1_pool_pa = pa;
	c1_pool_size = size;
	c1_pool_used = used;
	c1_msdu_ok = msdu_ok;
	c1_msdu_want = msdu_want;
}

/* called by wifi_on_store() before switching on */
void connac1_diag_wifi_on_start(void)
{
	unsigned long flags;

	spin_lock_irqsave(&c1_lock, flags);
	c1_t0 = ktime_get_ns();
	c1_il_n = 0;
	c1_snap_len = 0;
	c1_snap_n = 0;
	c1_cmds = c1_evt_ok = c1_evt_bad = c1_evt_timeout = 0;
	c1_scatter = c1_scatter_bytes = 0;
	c1_first_cmd_done = false;
	spin_unlock_irqrestore(&c1_lock, flags);
	atomic_set(&c1_irq_n, 0);
	c1_irq_last = 0;
	atomic_set(&c1_rt_n, 0);
}

/* ------------------------------------------------------------------ debugfs */

static void *c1_rt_start(struct seq_file *s, loff_t *pos)
{
	u32 n = (u32)atomic_read(&c1_rt_n);
	u32 cnt = min(n, c1_rt_size);

	return *pos < cnt ? pos : NULL;
}

static void *c1_rt_next(struct seq_file *s, void *v, loff_t *pos)
{
	++*pos;
	return c1_rt_start(s, pos);
}

static void c1_rt_stop(struct seq_file *s, void *v)
{
}

static int c1_rt_show(struct seq_file *s, void *v)
{
	u32 n = (u32)atomic_read(&c1_rt_n);
	u32 idx = (u32)*(loff_t *)v, first = 0, frac, ms;
	struct c1_rt *e;

	if (n > c1_rt_size && trace_ring)
		first = n - c1_rt_size;	/* oldest kept entry */
	e = &c1_rt_buf[(first + idx) % c1_rt_size];
	if (!e->op)
		return 0;
	smp_rmb();
	ms = c1_ms(e->t_ns, &frac);
	seq_printf(s, "WLTRC %u %c cr=0x%08x bus=0x%05x v=0x%08x %pS t=%u.%03u\n",
		   first + idx + 1, e->op, e->cr, e->bus, e->val, e->caller, ms, frac);
	return 0;
}

static const struct seq_operations c1_rt_sops = {
	.start = c1_rt_start,
	.next = c1_rt_next,
	.stop = c1_rt_stop,
	.show = c1_rt_show,
};

static int c1_rt_open(struct inode *inode, struct file *file)
{
	return seq_open(file, &c1_rt_sops);
}

static ssize_t c1_rt_write(struct file *file, const char __user *buf, size_t count, loff_t *ppos)
{
	atomic_set(&c1_rt_n, 0);
	return count;
}

static const struct file_operations c1_rt_fops = {
	.owner = THIS_MODULE,
	.open = c1_rt_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = seq_release,
	.write = c1_rt_write,
};

static int c1_initlog_show(struct seq_file *s, void *v)
{
	u32 i, frac, ms;

	seq_printf(s, "# dir T=command R=event X=timeout; id/seq, wanted eid/seq for events; len; status; first bytes\n");
	for (i = 0; i < c1_il_n && i < C1_IL_MAX; i++) {
		struct c1_il *e = &c1_il[i];

		ms = c1_ms(e->t_ns, &frac);
		seq_printf(s, "%u.%03u %c id 0x%02x seq %u", ms, frac, e->dir, e->id, e->seq);
		if (e->dir != 'T')
			seq_printf(s, " want 0x%02x/%u", e->want_id, e->want_seq);
		seq_printf(s, " len %u status %d: %*ph\n", e->len, e->status, e->kept, e->data);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(c1_initlog);

static int c1_snapshot_show(struct seq_file *s, void *v)
{
	if (c1_snap)
		seq_write(s, c1_snap, c1_snap_len);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(c1_snapshot);

static int c1_stats_show(struct seq_file *s, void *v)
{
	u32 frac, ms = c1_irq_last ? c1_ms(c1_irq_last, &frac) : 0;

	if (!c1_irq_last)
		frac = 0;
	seq_printf(s, "irq_count %u\nirq_last_ms %u.%03u\n", atomic_read(&c1_irq_n), ms, frac);
	seq_printf(s, "pool_pa %pa\npool_size 0x%llx\npool_used 0x%x\nmsdu_buffers %u of %u\n",
		   &c1_pool_pa, c1_pool_size, c1_pool_used, c1_msdu_ok, c1_msdu_want);
	seq_printf(s, "init_cmds %u\ninit_evt_ok %u\ninit_evt_bad %u\ninit_evt_timeout %u\n",
		   c1_cmds, c1_evt_ok, c1_evt_bad, c1_evt_timeout);
	seq_printf(s, "fw_scatter_cmds %u\nfw_scatter_bytes %u\n", c1_scatter, c1_scatter_bytes);
	seq_printf(s, "regtrace_entries %u of %u (%s)\nsnapshots %u\n",
		   min_t(u32, atomic_read(&c1_rt_n), c1_rt_size), c1_rt_size,
		   trace_ring ? "ring" : "first", c1_snap_n);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(c1_stats);

static struct dentry *c1_dir;

struct dentry *connac1_diag_dir(void)
{
	return c1_dir;
}

void connac1_diag_probe(struct platform_device *pdev)
{
	if (trace_mcr > 0) {
		c1_rt_size = min(trace_mcr, 65536);
		c1_rt_buf = vzalloc(array_size(c1_rt_size, sizeof(*c1_rt_buf)));
		if (!c1_rt_buf)
			c1_rt_size = 0;
	}
	c1_snap = vzalloc(C1_SNAP_SIZE);
	c1_dir = debugfs_create_dir(dev_name(&pdev->dev), NULL);
	debugfs_create_file("regtrace", 0600, c1_dir, NULL, &c1_rt_fops);
	debugfs_create_file("initlog", 0400, c1_dir, NULL, &c1_initlog_fops);
	debugfs_create_file("snapshot", 0400, c1_dir, NULL, &c1_snapshot_fops);
	debugfs_create_file("stats", 0400, c1_dir, NULL, &c1_stats_fops);
	connac1_diag_net_init(c1_dir);
}

void connac1_diag_remove(void)
{
	debugfs_remove_recursive(c1_dir);
	c1_dir = NULL;
	vfree(c1_rt_buf);
	c1_rt_buf = NULL;
	c1_rt_size = 0;
	vfree(c1_snap);
	c1_snap = NULL;
}
