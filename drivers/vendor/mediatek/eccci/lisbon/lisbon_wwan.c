// SPDX-License-Identifier: GPL-2.0
/*
 * lisbon (Motorola Moto G60s, MT6785): the AT channel of the modem (CCCI
 * UART2, char node /dev/ttyC0) as a WWAN AT port (/dev/wwan0at0), so that
 * ModemManager finds it: MM only looks at the tty, net, usbmisc and wwan
 * subsystems, the vendor char nodes live in the class ccci_node.
 *
 * The WWAN port exists while the modem is READY: the driver creates it when
 * the modem reaches READY and removes it on any other state, like a WWAN
 * driver whose modem announces its ports after the handshake. Module
 * parameter wwan_at=0 keeps it away (AT only on /dev/ttyC0), wwan_at=1 (the
 * default) allows it again. The channel has one owner at a time: opening
 * the WWAN port takes the usage count of the char port (an open /dev/ttyC0
 * or /dev/ttyCCCI0 of lisbon_tty.c makes the WWAN open fail with EBUSY and
 * the other way round, as the vendor char open does), so the user space that starts the modem has to
 * finish its own AT commands on /dev/ttyC0 before ModemManager is started.
 *
 * Data path: received packets of the channel go to the WWAN port while it is
 * open (payload without the CCCI header, copied into a fresh skb, the CCCI
 * buffer goes back to its pool); writes are split into CCCI packets of at
 * most CCCI_MTU bytes and sent like port_dev_write() does it.
 */

#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/skbuff.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>
#if IS_ENABLED(CONFIG_WWAN)
#include <linux/wwan.h>
#endif

#include "mt-plat/mtk_ccci_common.h"
#include "ccci_config.h"
#include "ccci_bm.h"
#include "ccci_fsm.h"
#include "port_t.h"
#include "port_proxy.h"
#include "lisbon_plat.h"

#if IS_ENABLED(CONFIG_WWAN)

static struct {
	struct mutex lock;		/* create/remove, wanted */
	spinlock_t rx_lock;		/* wport/active against the receive path */
	struct wwan_port *wport;
	struct port_t *cport;		/* CCCI char port of the AT channel */
	bool active;			/* WWAN port open, owns the channel */
	bool wanted;			/* wwan_at=1 */
	struct work_struct sync_work;	/* follows the modem state */
	bool lock_ready;		/* lisbon_wwan_init() done */
	unsigned long rx_pkts, rx_drop, tx_pkts;
} ww = { .wanted = true };

static struct port_t *at_port(void)
{
	return port_get_by_channel(0, CCCI_UART2_RX);
}

static void purge_char_rx(struct port_t *port)
{
	struct sk_buff *skb;
	unsigned long flags;

	spin_lock_irqsave(&port->rx_skb_list.lock, flags);
	while ((skb = __skb_dequeue(&port->rx_skb_list)) != NULL)
		ccci_free_skb(skb);
	spin_unlock_irqrestore(&port->rx_skb_list.lock, flags);
}

static int ww_start(struct wwan_port *wport)
{
	struct port_t *port = ww.cport;
	unsigned long flags;

	if (!port)
		return -ENODEV;
	if (ccci_fsm_get_md_state(port->md_id) != READY)
		return -ENODEV;
	/* same exclusivity as port_dev_open(): one user of the channel */
	if (atomic_cmpxchg(&port->usage_cnt, 0, 1) != 0)
		return -EBUSY;
	purge_char_rx(port);
	spin_lock_irqsave(&ww.rx_lock, flags);
	ww.active = true;
	spin_unlock_irqrestore(&ww.rx_lock, flags);
	lisbon_diag_event("wwan: AT port opened");
	return 0;
}

static void ww_stop(struct wwan_port *wport)
{
	struct port_t *port = ww.cport;
	unsigned long flags;

	spin_lock_irqsave(&ww.rx_lock, flags);
	ww.active = false;
	spin_unlock_irqrestore(&ww.rx_lock, flags);
	if (port) {
		atomic_dec(&port->usage_cnt);
		purge_char_rx(port);
	}
	lisbon_diag_event("wwan: AT port closed");
}

static int ww_tx_one(struct port_t *port, struct sk_buff *src, int off, int len,
		     bool blocking)
{
	struct ccci_header *h;
	struct sk_buff *skb;
	int ret;

	skb = ccci_alloc_skb(len + sizeof(*h), 1, blocking);
	if (!skb)
		return -EAGAIN;
	h = skb_put(skb, sizeof(*h));
	h->data[0] = 0;
	h->data[1] = len + sizeof(*h);
	h->channel = port->tx_ch;
	h->reserved = 0;
	ret = skb_copy_bits(src, off, skb_put(skb, len), len);
	if (!ret)
		ret = port_send_skb_to_md(port, skb, blocking);
	if (ret) {
		/* as port_dev_write(): the skb is still ours on error */
		ccci_free_skb(skb);
		return ret == -EBUSY && !blocking ? -EAGAIN : ret;
	}
	ww.tx_pkts++;
	return 0;
}

static int ww_tx_common(struct wwan_port *wport, struct sk_buff *skb, bool blocking)
{
	struct port_t *port = ww.cport;
	int off, n, ret;

	if (!port || ccci_fsm_get_md_state(port->md_id) != READY)
		return -ENODEV;
	for (off = 0; off < skb->len; off += n) {
		n = min_t(int, skb->len - off, CCCI_MTU);
		ret = ww_tx_one(port, skb, off, n, blocking);
		if (ret)
			return ret;	/* the WWAN core frees skb */
	}
	consume_skb(skb);
	return 0;
}

static int ww_tx(struct wwan_port *wport, struct sk_buff *skb)
{
	return ww_tx_common(wport, skb, false);
}

static int ww_tx_blocking(struct wwan_port *wport, struct sk_buff *skb)
{
	return ww_tx_common(wport, skb, true);
}

static const struct wwan_port_ops ww_ops = {
	.start = ww_start,
	.stop = ww_stop,
	.tx = ww_tx,
	.tx_blocking = ww_tx_blocking,
};

/*
 * Receive hook of the char port (port_char_recv_skb). Returns true when the
 * packet was taken: it went to the open WWAN port or was dropped there.
 * Any context: the CCIF receive path may run in a tasklet.
 */
bool lisbon_wwan_recv(struct port_t *port, struct sk_buff *skb)
{
	struct sk_buff *n = NULL;
	unsigned long flags;
	int len;

	if (port != ww.cport || !READ_ONCE(ww.active))
		return false;
	len = (int)skb->len - (int)sizeof(struct ccci_header);
	if (len > 0) {
		n = alloc_skb(len, GFP_ATOMIC);
		if (n)
			skb_put_data(n, skb->data + sizeof(struct ccci_header), len);
	}
	spin_lock_irqsave(&ww.rx_lock, flags);
	if (n && ww.active && ww.wport) {
		wwan_port_rx(ww.wport, n);
		ww.rx_pkts++;
		n = NULL;
	} else {
		ww.rx_drop++;
	}
	spin_unlock_irqrestore(&ww.rx_lock, flags);
	kfree_skb(n);
	ccci_free_skb(skb);
	return true;
}

static void ww_remove_locked(const char *why)
{
	struct wwan_port *wport = ww.wport;
	unsigned long flags;

	if (!wport)
		return;
	spin_lock_irqsave(&ww.rx_lock, flags);
	ww.wport = NULL;
	spin_unlock_irqrestore(&ww.rx_lock, flags);
	wwan_remove_port(wport);	/* calls ww_stop() if open */
	lisbon_diag_event("wwan: AT port removed (%s)", why);
}

static int ww_create_locked(void)
{
	struct device *dev = lisbon_plat_dev();
	struct wwan_port *wport;
	unsigned long flags;

	if (ww.wport)
		return 0;
	ww.cport = at_port();
	if (!dev || !ww.cport)
		return -ENODEV;
	if (ccci_fsm_get_md_state(ww.cport->md_id) != READY)
		return -EAGAIN;
	wport = wwan_create_port(dev, WWAN_PORT_AT, &ww_ops, NULL, NULL);
	if (IS_ERR(wport))
		return PTR_ERR(wport);
	spin_lock_irqsave(&ww.rx_lock, flags);
	ww.wport = wport;
	spin_unlock_irqrestore(&ww.rx_lock, flags);
	lisbon_diag_event("wwan: AT port created");
	return 0;
}

/* port present exactly while the modem is READY and the port is wanted */
static void ww_sync_locked(void)
{
	struct port_t *port = ww.cport ? ww.cport : at_port();
	bool ready = port && ccci_fsm_get_md_state(port->md_id) == READY;
	int ret;

	if (!ww.wanted) {
		ww_remove_locked("wwan_at=0");
		return;
	}
	if (!ready) {
		ww_remove_locked("modem left READY");
		return;
	}
	ret = ww_create_locked();
	if (ret)
		lisbon_diag_event("wwan: AT port not created (%d)", ret);
}

static void ww_sync_work(struct work_struct *w)
{
	mutex_lock(&ww.lock);
	ww_sync_locked();
	mutex_unlock(&ww.lock);
}

/* modem state hook (proxy_dispatch_md_status), may run in atomic context */
void lisbon_wwan_md_state(unsigned int state)
{
	if (state == READY || READ_ONCE(ww.wport))
		schedule_work(&ww.sync_work);
}

static int wwan_at_set(const char *val, const struct kernel_param *kp)
{
	bool on;
	int ret;

	ret = kstrtobool(val, &on);
	if (ret)
		return ret;
	/* before lisbon_wwan_init() (parameter on the command line): only note it */
	if (!ww.lock_ready) {
		ww.wanted = on;
		return 0;
	}
	mutex_lock(&ww.lock);
	ww.wanted = on;
	ww_sync_locked();
	mutex_unlock(&ww.lock);
	return 0;
}

static int wwan_at_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(ww.wanted) ? 1 : 0);
}

static const struct kernel_param_ops wwan_at_ops = {
	.set = wwan_at_set,
	.get = wwan_at_get,
};
module_param_cb(wwan_at, &wwan_at_ops, NULL, 0644);
MODULE_PARM_DESC(wwan_at, "AT channel as WWAN port /dev/wwanNat0 while the modem is READY (default 1; 0 = /dev/ttyC0 only)");

void lisbon_wwan_init(void)
{
	mutex_init(&ww.lock);
	spin_lock_init(&ww.rx_lock);
	INIT_WORK(&ww.sync_work, ww_sync_work);
	ww.lock_ready = true;
}

void lisbon_wwan_show(struct seq_file *m)
{
	seq_printf(m, "wwan_at: port %s, %s, rx %lu (drop %lu), tx %lu\n",
		   ww.wport ? "present" : "absent", ww.active ? "open" : "closed",
		   ww.rx_pkts, ww.rx_drop, ww.tx_pkts);
}

#else /* !CONFIG_WWAN */

bool lisbon_wwan_recv(struct port_t *port, struct sk_buff *skb)
{
	return false;
}

void lisbon_wwan_md_state(unsigned int state)
{
}

void lisbon_wwan_init(void)
{
}

void lisbon_wwan_show(struct seq_file *m)
{
	seq_puts(m, "wwan_at: kernel without CONFIG_WWAN\n");
}

#endif
