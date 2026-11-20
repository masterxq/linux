// SPDX-License-Identifier: GPL-2.0
/*
 * lisbon (Motorola Moto G60s, MT6785): the AT channel of the modem (CCCI
 * UART2, the channel behind /dev/ttyC0 and /dev/wwan0at0) as a real tty,
 * /dev/ttyCCCI0, so that a line discipline can be attached to it. The user
 * is the 3GPP TS 27.010 multiplexer n_gsm: after AT+CMUX the modem speaks
 * 27.010 frames on this channel and offers the command and URC channels of
 * both SIMs as separate DLCIs, the way the vendor user space runs it.
 *
 * Ownership: the channel has one user at a time. Opening the tty takes the
 * usage count of the char port like the WWAN port and the vendor char open
 * do, so whichever of /dev/ttyC0, /dev/wwan0at0 and /dev/ttyCCCI0 is opened
 * first owns the channel and the others fail with EBUSY until it is closed.
 * The modem keeps one AT parser state per channel (and after AT+CMUX the
 * channel carries frames, not text), so sharing it would corrupt both
 * sides; first come, first served keeps the single SIM setup (ModemManager
 * on /dev/wwan0at0) exactly as it is while nobody opens the tty.
 *
 * The tty node exists for the lifetime of the module and has no parent
 * device (it is a virtual tty like the gsmtty ports on top of it), so the
 * ModemManager port filter does not probe it. Opening it needs a READY
 * modem; when the modem leaves READY (stop, restart, exception) the tty is
 * hung up and has to be reopened after the next READY.
 *
 * Transmit: write() may be called in atomic context (n_gsm writes under its
 * tx spinlock), so the bytes go into a fifo and a work item sends them in
 * CCCI packets of at most CCCI_MTU bytes. A full CCIF queue is retried a
 * little later instead of waiting for the ring, write_room() reports the
 * free fifo space and the tty is woken once data left the fifo. The work
 * item runs on the freezable workqueue: nothing is sent to the modem while
 * the system is suspending or suspended; the modem itself stays READY
 * across a suspend (eccci.md_suspend) and its replies wake the system
 * through CCIF as before.
 *
 * Receive: packets of the channel go to the tty flip buffer while the tty
 * is open (payload without the CCCI header); the CCCI buffer goes back to
 * its pool.
 */

#include <linux/kfifo.h>
#include <linux/seq_file.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/tty.h>
#include <linux/tty_driver.h>
#include <linux/tty_flip.h>
#include <linux/tty_port.h>
#include <linux/workqueue.h>

#include "mt-plat/mtk_ccci_common.h"
#include "ccci_config.h"
#include "ccci_bm.h"
#include "ccci_fsm.h"
#include "port_t.h"
#include "port_proxy.h"
#include "lisbon_plat.h"

#define LT_FIFO_SIZE	4096	/* eight 27.010 frames of 512 bytes */
#define LT_RETRY_MS	5	/* CCIF queue full: try again after this */

static struct {
	struct tty_driver *drv;
	struct tty_port port;
	spinlock_t lock;		/* active, fifo */
	DECLARE_KFIFO(fifo, u8, LT_FIFO_SIZE);
	struct port_t *cport;		/* CCCI char port of the AT channel */
	bool active;			/* tty open, owns the channel */
	struct delayed_work tx_work;
	struct work_struct state_work;	/* hangup when the modem leaves READY */
	u8 txbuf[CCCI_MTU];		/* tx_work only */
	unsigned long rx_bytes, rx_drop, tx_bytes, tx_err, tx_retry;
} lt;

static bool lt_md_ready(struct port_t *port)
{
	return port && ccci_fsm_get_md_state(port->md_id) == READY;
}

static void lt_purge_char_rx(struct port_t *port)
{
	struct sk_buff *skb;
	unsigned long flags;

	spin_lock_irqsave(&port->rx_skb_list.lock, flags);
	while ((skb = __skb_dequeue(&port->rx_skb_list)) != NULL)
		ccci_free_skb(skb);
	spin_unlock_irqrestore(&port->rx_skb_list.lock, flags);
}

static int lt_send(struct port_t *port, const u8 *buf, int len)
{
	struct ccci_header *h;
	struct sk_buff *skb;
	int ret;

	skb = ccci_alloc_skb(len + sizeof(*h), 1, 0);
	if (!skb)
		return -EAGAIN;
	h = skb_put(skb, sizeof(*h));
	h->data[0] = 0;
	h->data[1] = len + sizeof(*h);
	h->channel = port->tx_ch;
	h->reserved = 0;
	skb_put_data(skb, buf, len);
	ret = port_send_skb_to_md(port, skb, 0);
	if (ret) {
		/* as port_dev_write(): the skb is still ours on error */
		ccci_free_skb(skb);
		return ret == -EBUSY ? -EAGAIN : ret;
	}
	return 0;
}

static void lt_tx_work(struct work_struct *work)
{
	struct port_t *port = lt.cport;
	unsigned long flags;
	bool sent = false;
	unsigned int n;
	int ret;

	for (;;) {
		spin_lock_irqsave(&lt.lock, flags);
		if (!lt.active || !lt_md_ready(port)) {
			kfifo_reset(&lt.fifo);
			spin_unlock_irqrestore(&lt.lock, flags);
			break;
		}
		n = kfifo_out_peek(&lt.fifo, lt.txbuf, sizeof(lt.txbuf));
		spin_unlock_irqrestore(&lt.lock, flags);
		if (!n)
			break;

		ret = lt_send(port, lt.txbuf, n);
		if (ret == -EAGAIN) {
			lt.tx_retry++;
			queue_delayed_work(system_freezable_wq, &lt.tx_work,
					   msecs_to_jiffies(LT_RETRY_MS));
			break;
		}
		if (ret)
			lt.tx_err++;	/* the modem refused it: drop the bytes */
		else
			lt.tx_bytes += n;

		spin_lock_irqsave(&lt.lock, flags);
		kfifo_skip_count(&lt.fifo, n);
		spin_unlock_irqrestore(&lt.lock, flags);
		sent = true;
	}
	if (sent)
		tty_port_tty_wakeup(&lt.port);
}

/*
 * Receive hook of the char port (port_char_recv_skb). Returns true when the
 * packet was taken: it went to the open tty or was dropped there. Any
 * context: the CCIF receive path may run in a tasklet.
 */
bool lisbon_tty_recv(struct port_t *port, struct sk_buff *skb)
{
	unsigned long flags;
	int len, done = 0;

	if (port != lt.cport || !READ_ONCE(lt.active))
		return false;
	len = (int)skb->len - (int)sizeof(struct ccci_header);
	spin_lock_irqsave(&lt.lock, flags);
	if (lt.active && len > 0) {
		done = tty_insert_flip_string(&lt.port,
					      skb->data + sizeof(struct ccci_header),
					      len);
		lt.rx_bytes += done;
		lt.rx_drop += len - done;
	}
	spin_unlock_irqrestore(&lt.lock, flags);
	if (done)
		tty_flip_buffer_push(&lt.port);
	ccci_free_skb(skb);
	return true;
}

static int lt_activate(struct tty_port *tport, struct tty_struct *tty)
{
	struct port_t *port = port_get_by_channel(0, CCCI_UART2_RX);
	unsigned long flags;

	if (!lt_md_ready(port))
		return -ENODEV;
	/* same exclusivity as port_dev_open() and the WWAN port */
	if (atomic_cmpxchg(&port->usage_cnt, 0, 1) != 0)
		return -EBUSY;
	lt_purge_char_rx(port);
	spin_lock_irqsave(&lt.lock, flags);
	lt.cport = port;
	kfifo_reset(&lt.fifo);
	lt.active = true;
	spin_unlock_irqrestore(&lt.lock, flags);
	lisbon_diag_event("tty: AT channel opened");
	return 0;
}

static void lt_shutdown(struct tty_port *tport)
{
	struct port_t *port = lt.cport;
	unsigned long flags;

	spin_lock_irqsave(&lt.lock, flags);
	lt.active = false;
	kfifo_reset(&lt.fifo);
	spin_unlock_irqrestore(&lt.lock, flags);
	cancel_delayed_work_sync(&lt.tx_work);
	atomic_dec(&port->usage_cnt);
	lt_purge_char_rx(port);
	lisbon_diag_event("tty: AT channel closed");
}

static const struct tty_port_operations lt_port_ops = {
	.activate = lt_activate,
	.shutdown = lt_shutdown,
};

static int lt_install(struct tty_driver *driver, struct tty_struct *tty)
{
	return tty_port_install(&lt.port, driver, tty);
}

static int lt_open(struct tty_struct *tty, struct file *filp)
{
	return tty_port_open(&lt.port, tty, filp);
}

static void lt_close(struct tty_struct *tty, struct file *filp)
{
	tty_port_close(&lt.port, tty, filp);
}

static void lt_hangup(struct tty_struct *tty)
{
	tty_port_hangup(&lt.port);
}

static ssize_t lt_write(struct tty_struct *tty, const u8 *buf, size_t count)
{
	unsigned long flags;
	unsigned int n;

	spin_lock_irqsave(&lt.lock, flags);
	if (!lt.active) {
		spin_unlock_irqrestore(&lt.lock, flags);
		return -EIO;
	}
	n = kfifo_in(&lt.fifo, buf, count);
	spin_unlock_irqrestore(&lt.lock, flags);
	if (n)
		queue_delayed_work(system_freezable_wq, &lt.tx_work, 0);
	return n;
}

static unsigned int lt_write_room(struct tty_struct *tty)
{
	unsigned long flags;
	unsigned int n;

	spin_lock_irqsave(&lt.lock, flags);
	n = kfifo_avail(&lt.fifo);
	spin_unlock_irqrestore(&lt.lock, flags);
	return n;
}

static unsigned int lt_chars_in_buffer(struct tty_struct *tty)
{
	unsigned long flags;
	unsigned int n;

	spin_lock_irqsave(&lt.lock, flags);
	n = kfifo_len(&lt.fifo);
	spin_unlock_irqrestore(&lt.lock, flags);
	return n;
}

static void lt_flush_buffer(struct tty_struct *tty)
{
	unsigned long flags;

	spin_lock_irqsave(&lt.lock, flags);
	kfifo_reset(&lt.fifo);
	spin_unlock_irqrestore(&lt.lock, flags);
	tty_port_tty_wakeup(&lt.port);
}

static const struct tty_operations lt_ops = {
	.install = lt_install,
	.open = lt_open,
	.close = lt_close,
	.hangup = lt_hangup,
	.write = lt_write,
	.write_room = lt_write_room,
	.chars_in_buffer = lt_chars_in_buffer,
	.flush_buffer = lt_flush_buffer,
};

static void lt_state_work(struct work_struct *work)
{
	if (READ_ONCE(lt.active) && !lt_md_ready(lt.cport)) {
		lisbon_diag_event("tty: modem left READY, hangup");
		tty_port_tty_hangup(&lt.port, false);
	}
}

/* modem state hook (proxy_dispatch_md_status), may run in atomic context */
void lisbon_tty_md_state(unsigned int state)
{
	if (lt.drv && state != READY && READ_ONCE(lt.active))
		schedule_work(&lt.state_work);
}

/*
 * Called once from the module init. The module has no exit path (see
 * lisbon_main.c), so the driver stays registered until reboot. A failure
 * only costs the tty, the modem works without it.
 */
void lisbon_tty_init(void)
{
	struct tty_driver *drv;
	struct device *dev;
	int ret;

	spin_lock_init(&lt.lock);
	INIT_KFIFO(lt.fifo);
	INIT_DELAYED_WORK(&lt.tx_work, lt_tx_work);
	INIT_WORK(&lt.state_work, lt_state_work);
	tty_port_init(&lt.port);
	lt.port.ops = &lt_port_ops;

	drv = tty_alloc_driver(1, TTY_DRIVER_REAL_RAW |
			       TTY_DRIVER_DYNAMIC_DEV);
	if (IS_ERR(drv)) {
		ret = PTR_ERR(drv);
		goto err;
	}
	drv->driver_name = "lisbon_ccci_at";
	drv->name = "ttyCCCI";
	drv->type = TTY_DRIVER_TYPE_SERIAL;
	drv->subtype = SERIAL_TYPE_NORMAL;
	drv->init_termios = tty_std_termios;
	drv->init_termios.c_cflag = B115200 | CS8 | CREAD | HUPCL | CLOCAL;
	drv->init_termios.c_ispeed = 115200;
	drv->init_termios.c_ospeed = 115200;
	tty_set_operations(drv, &lt_ops);

	ret = tty_register_driver(drv);
	if (ret)
		goto err_put;
	/* no parent: a virtual tty, ignored by the ModemManager port filter */
	dev = tty_port_register_device(&lt.port, drv, 0, NULL);
	if (IS_ERR(dev)) {
		ret = PTR_ERR(dev);
		goto err_unreg;
	}
	lt.drv = drv;
	return;

err_unreg:
	tty_unregister_driver(drv);
err_put:
	tty_driver_kref_put(drv);
err:
	tty_port_destroy(&lt.port);
	lisbon_diag_event("tty: AT tty not registered (%d)", ret);
}

void lisbon_tty_show(struct seq_file *m)
{
	seq_printf(m, "at_tty: %s, %s, rx %lu (drop %lu), tx %lu (err %lu, retry %lu)\n",
		   lt.drv ? "present" : "absent",
		   lt.active ? "open" : "closed", lt.rx_bytes, lt.rx_drop,
		   lt.tx_bytes, lt.tx_err, lt.tx_retry);
}
