// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bluetooth HCI driver for the MediaTek CONNAC1 connectivity subsystem (MT6785 "soc1_0").
 *
 * The consys driver (drivers/soc/mediatek/mtk-connac1-*.c) owns the BTIF, the STP link and
 * the WMT control channel. This driver switches the Bluetooth function on and off through it
 * (WMT function control) and exchanges HCI packets in H4 format (type byte first) inside STP
 * frames of type BT, which is how MediaTek's GPL-2.0 vendor character device stp_chrdev_bt.c
 * (bt-mt66xx, wmt/) hands them to the Android stack. The BT RAM patch is placed in the consys
 * memory at power-on, so there is no firmware download here. Independent implementation, no
 * vendor code copied.
 *
 * SCO audio does not travel over HCI on this controller; btmtkstp_sco.c serves it through the
 * packet interface of the Bluetooth subsystem and presents it as HCI SCO packets.
 *
 * The controller has no address of its own: after power-on it reports the same default on every
 * device. The factory address comes from the bootloader (androidboot.btmacaddr on its command
 * line); if that is missing or unusable, a stable locally administered one is derived from the
 * serial number. The core sets it at every open, before the controller is used; without any
 * address the device stays unconfigured. The address is never logged.
 *
 * The links stay up in the system sleep, only the search for LE devices pauses, see
 * btmtkstp_le_pause().
 */

#include <linux/etherdevice.h>
#include <linux/hex.h>
#include <linux/jhash.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/skbuff.h>
#include <linux/soc/mediatek/mtk-connac1.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "btmtkstp.h"

#define VERSION "0.3"

static int bdaddr_mode = 1;
module_param(bdaddr_mode, int, 0444);
MODULE_PARM_DESC(bdaddr_mode, "device address: 1 = from the bootloader, else a stable locally administered one (default), 2 = always the locally administered one, 0 = none, stay unconfigured (btmgmt public-addr)");

static bool sleep_mode = true;
module_param(sleep_mode, bool, 0644);
MODULE_PARM_DESC(sleep_mode, "let the controller sleep while idle (vendor command 0xfc7a at setup, default on)");

/* diagnosis: further HCI_QUIRK_* numbers to set at probe, without rebuilding the driver */
static int quirks[8];
static int nquirks;
module_param_array(quirks, int, &nquirks, 0444);
MODULE_PARM_DESC(quirks, "additional HCI quirk numbers (enum in include/net/bluetooth/hci.h) set at probe, comma separated");

struct btmtkstp_dev {
	struct device *dev;
	struct hci_dev *hdev;
	struct consys *cs;
	struct btmtkstp_sco *sco;	/* NULL without the SCO packet interface */
	struct mutex lock;		/* open, close and chip reset: on, reset */
	bool on;
	bool reset;			/* switched off by a chip reset under the open device */

	struct notifier_block pm_nb;
	bool le_paused;			/* only touched from the PM notifier */

	struct sk_buff_head txq;
	struct work_struct tx_work;

	/* H4 reassembly; only touched from the receive callback (STP lock) and with BT off */
	struct sk_buff *rx_skb;
	bool rx_hdr_done;
};

/* ---------------------------------------------------------------- receive */

static void btmtkstp_rx_drop(struct btmtkstp_dev *bdev)
{
	kfree_skb(bdev->rx_skb);
	bdev->rx_skb = NULL;
	bdev->hdev->stat.err_rx++;
}

/*
 * Read Local Supported Commands of this controller (HCI 11, LMP subver 0xffd7) leaves octets 25
 * to 28 at zero, the LE commands of Bluetooth 4.0, although it implements all of them: each one
 * was answered with success or with a complaint about its parameters, while an unassigned opcode
 * of the same group gets Unknown HCI Command. The core derives the LE event mask from these bits
 * and would leave out the advertising reports and the connection events, so that no device could
 * be found or connected. Fill in the commands that were checked.
 */
#define BTMTKSTP_LE_CMDS_OCTET	25

static const u8 btmtkstp_le_cmds[] = {
	0xf7,	/* 25: 0x2001..0x2003, 0x2005..0x2008 (bit 3 is reserved) */
	0xff,	/* 26: 0x2009..0x2010 */
	0xff,	/* 27: 0x2011..0x2018 */
	0x7f,	/* 28: 0x2019..0x201f */
};

static void btmtkstp_fix_commands(struct sk_buff *skb)
{
	struct hci_rp_read_local_commands *rp;
	struct hci_ev_cmd_complete *ev;
	size_t i;

	if (skb->len < HCI_EVENT_HDR_SIZE + sizeof(*ev) + sizeof(*rp) ||
	    hci_event_hdr(skb)->evt != HCI_EV_CMD_COMPLETE)
		return;
	ev = (void *)(skb->data + HCI_EVENT_HDR_SIZE);
	rp = (void *)(ev + 1);
	if (__le16_to_cpu(ev->opcode) != HCI_OP_READ_LOCAL_COMMANDS || rp->status)
		return;
	for (i = 0; i < ARRAY_SIZE(btmtkstp_le_cmds); i++)
		rp->commands[BTMTKSTP_LE_CMDS_OCTET + i] |= btmtkstp_le_cmds[i];
}

/* one STP frame of type BT: an H4 stream, normally exactly one packet */
static void btmtkstp_recv(void *priv, const u8 *data, size_t len)
{
	struct btmtkstp_dev *bdev = priv;
	struct hci_dev *hdev = bdev->hdev;

	hdev->stat.byte_rx += len;
	while (len) {
		struct sk_buff *skb = bdev->rx_skb;
		unsigned int dlen;
		size_t n;

		if (!skb) {
			unsigned int hlen;

			switch (data[0]) {
			case HCI_EVENT_PKT:
				hlen = HCI_EVENT_HDR_SIZE;
				break;
			case HCI_ACLDATA_PKT:
				hlen = HCI_ACL_HDR_SIZE;
				break;
			case HCI_SCODATA_PKT:
				hlen = HCI_SCO_HDR_SIZE;
				break;
			case HCI_ISODATA_PKT:
				hlen = HCI_ISO_HDR_SIZE;
				break;
			default:
				hdev->stat.err_rx++;
				bt_dev_err_ratelimited(hdev, "unknown packet type 0x%02x, %zu bytes dropped",
						       data[0], len);
				return;
			}
			skb = bt_skb_alloc(HCI_MAX_FRAME_SIZE, GFP_ATOMIC);
			if (!skb) {
				hdev->stat.err_rx++;
				return;
			}
			hci_skb_pkt_type(skb) = data[0];
			hci_skb_expect(skb) = hlen;
			bdev->rx_skb = skb;
			bdev->rx_hdr_done = false;
			data++;
			len--;
			continue;
		}

		n = min_t(size_t, hci_skb_expect(skb) - skb->len, len);
		skb_put_data(skb, data, n);
		data += n;
		len -= n;
		if (skb->len < hci_skb_expect(skb))
			continue;

		if (!bdev->rx_hdr_done) {
			switch (hci_skb_pkt_type(skb)) {
			case HCI_EVENT_PKT:
				dlen = hci_event_hdr(skb)->plen;
				break;
			case HCI_ACLDATA_PKT:
				dlen = __le16_to_cpu(hci_acl_hdr(skb)->dlen);
				break;
			case HCI_SCODATA_PKT:
				dlen = hci_sco_hdr(skb)->dlen;
				break;
			default:
				dlen = hci_iso_data_len(__le16_to_cpu(hci_iso_hdr(skb)->dlen));
				break;
			}
			if (dlen > skb_tailroom(skb)) {
				bt_dev_err_ratelimited(hdev, "packet type 0x%02x too long (%u)",
						       hci_skb_pkt_type(skb), dlen);
				btmtkstp_rx_drop(bdev);
				return;
			}
			bdev->rx_hdr_done = true;
			hci_skb_expect(skb) += dlen;
			if (dlen)
				continue;
		}

		bdev->rx_skb = NULL;
		if (hci_skb_pkt_type(skb) == HCI_EVENT_PKT) {
			btmtkstp_fix_commands(skb);
			btmtkstp_sco_event(bdev->sco, skb);
		}
		hci_recv_frame(hdev, skb);
	}
}

static const struct connac1_bt_ops btmtkstp_ops = {
	.recv = btmtkstp_recv,
};

/* ---------------------------------------------------------------- send */

static void btmtkstp_tx_work(struct work_struct *work)
{
	struct btmtkstp_dev *bdev = container_of(work, struct btmtkstp_dev, tx_work);
	struct hci_dev *hdev = bdev->hdev;
	struct sk_buff *skb;
	int ret;

	while ((skb = skb_dequeue(&bdev->txq))) {
		ret = connac1_bt_send(bdev->cs, hci_skb_pkt_type(skb), skb->data, skb->len);
		if (ret) {
			hdev->stat.err_tx++;
			bt_dev_err_ratelimited(hdev, "send failed: %d", ret);
		} else {
			hdev->stat.byte_tx += skb->len + 1;
		}
		kfree_skb(skb);
	}
}

static int btmtkstp_send_frame(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmtkstp_dev *bdev = hci_get_drvdata(hdev);

	switch (hci_skb_pkt_type(skb)) {
	case HCI_COMMAND_PKT:
		hdev->stat.cmd_tx++;
		break;
	case HCI_ACLDATA_PKT:
		hdev->stat.acl_tx++;
		break;
	case HCI_SCODATA_PKT:
		hdev->stat.sco_tx++;
		if (btmtkstp_sco_send(bdev->sco, skb))
			return 0;
		break;
	case HCI_ISODATA_PKT:
		break;
	default:
		return -EILSEQ;
	}

	skb_queue_tail(&bdev->txq, skb);
	schedule_work(&bdev->tx_work);
	return 0;
}

/* ---------------------------------------------------------------- open, close, setup */

static int btmtkstp_open(struct hci_dev *hdev)
{
	struct btmtkstp_dev *bdev = hci_get_drvdata(hdev);
	int ret;

	mutex_lock(&bdev->lock);
	ret = connac1_bt_on(bdev->cs, &btmtkstp_ops, bdev);
	if (ret)
		bt_dev_err(hdev, "BT function on failed: %d", ret);
	else
		bdev->on = true;
	mutex_unlock(&bdev->lock);
	return ret;
}

/* bdev->lock held */
static void btmtkstp_off(struct btmtkstp_dev *bdev)
{
	/* before BT off: the packet interface is only reachable while the function is on */
	btmtkstp_sco_stop(bdev->sco);
	cancel_work_sync(&bdev->tx_work);
	skb_queue_purge(&bdev->txq);
	if (bdev->on) {
		connac1_bt_off(bdev->cs);
		bdev->on = false;
	}
	/* the receive callback is gone now */
	kfree_skb(bdev->rx_skb);
	bdev->rx_skb = NULL;
}

static int btmtkstp_close(struct hci_dev *hdev)
{
	struct btmtkstp_dev *bdev = hci_get_drvdata(hdev);

	mutex_lock(&bdev->lock);
	btmtkstp_off(bdev);
	bdev->reset = false;
	mutex_unlock(&bdev->lock);
	return 0;
}

/*
 * Chip reset: the controller is gone with all its state. The function goes off here; the HCI
 * device stays open until the consys may be switched on again, then the core closes and
 * reopens it as after a hardware error of the controller, which runs the setup again and
 * tells the user space that the adapter was off.
 */
static void btmtkstp_reset_stop(void *priv)
{
	struct btmtkstp_dev *bdev = priv;

	mutex_lock(&bdev->lock);
	if (bdev->on) {
		btmtkstp_off(bdev);
		bdev->reset = true;
		bt_dev_warn(bdev->hdev, "off (chip reset)");
	}
	mutex_unlock(&bdev->lock);
}

static void btmtkstp_reset_start(void *priv)
{
	struct btmtkstp_dev *bdev = priv;
	bool reset;

	mutex_lock(&bdev->lock);
	reset = bdev->reset;
	bdev->reset = false;
	mutex_unlock(&bdev->lock);
	if (reset)
		hci_reset_dev(bdev->hdev);
}

static const struct connac1_reset_ops btmtkstp_reset_ops = {
	.stop = btmtkstp_reset_stop,
	.start = btmtkstp_reset_start,
};

static int btmtkstp_flush(struct hci_dev *hdev)
{
	struct btmtkstp_dev *bdev = hci_get_drvdata(hdev);

	skb_queue_purge(&bdev->txq);
	cancel_work_sync(&bdev->tx_work);
	return 0;
}

/* vendor command 0xfc1a, as btmtk_set_bdaddr() */
static int btmtkstp_set_bdaddr(struct hci_dev *hdev, const bdaddr_t *bdaddr)
{
	struct sk_buff *skb;

	skb = __hci_cmd_sync(hdev, 0xfc1a, sizeof(*bdaddr), bdaddr, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		bt_dev_err(hdev, "setting the address failed: %ld", PTR_ERR(skb));
		return PTR_ERR(skb);
	}
	kfree_skb(skb);
	return 0;
}

/* value of "key" in the command line the bootloader put in /chosen (as the WLAN glue) */
static bool btmtkstp_bootarg(const char *key, char *val, size_t len)
{
	const char *args = NULL, *p, *e;
	size_t klen = strlen(key), n;

	if (!of_chosen || of_property_read_string(of_chosen, "bootargs", &args) || !args)
		return false;
	for (p = args; (p = strstr(p, key)); p += klen) {
		if (p != args && p[-1] != ' ')
			continue;
		p += klen;
		e = strchrnul(p, ' ');
		n = min_t(size_t, e - p, len - 1);
		memcpy(val, p, n);
		val[n] = 0;
		return n > 0;
	}
	return false;
}

/*
 * Factory address from the bootloader, "aa:bb:cc:dd:ee:ff". An unprogrammed device may hand over
 * the default of the chip vendor, which is not unique either.
 */
static bool btmtkstp_factory_addr(bdaddr_t *ba)
{
	static const u8 default_oui[] = { 0x00, 0x00, 0x46 };
	u8 mac[ETH_ALEN];
	char buf[64];

	if (!btmtkstp_bootarg("androidboot.btmacaddr=", buf, sizeof(buf)))
		return false;
	if (strlen(buf) != 3 * ETH_ALEN - 1 || !mac_pton(buf, mac) ||
	    !is_valid_ether_addr(mac) || !memcmp(mac, default_oui, sizeof(default_oui)))
		return false;
	baswap(ba, (bdaddr_t *)mac);
	return true;
}

/* stable locally administered address from the serial number (other salts than WLAN) */
static bool btmtkstp_laa(bdaddr_t *ba)
{
	char buf[64];
	u32 h1, h2;

	if (!btmtkstp_bootarg("androidboot.serialno=", buf, sizeof(buf)))
		return false;
	h1 = jhash(buf, strlen(buf), 0x62746164);
	h2 = jhash(buf, strlen(buf), 0x6c697362);
	/* b[5] is the first octet of the written form: 02:xx:xx:xx:xx:xx */
	ba->b[5] = 0x02;
	ba->b[4] = h1 >> 24;
	ba->b[3] = h1 >> 16;
	ba->b[2] = h1 >> 8;
	ba->b[1] = h1;
	ba->b[0] = h2;
	return true;
}

/*
 * The address the core sets after each setup. The quirk marks the one of the controller as
 * invalid, so that the device stays unconfigured if there is none here.
 */
static void btmtkstp_init_bdaddr(struct device *dev, struct hci_dev *hdev)
{
	bdaddr_t ba;

	hci_set_quirk(hdev, HCI_QUIRK_INVALID_BDADDR);
	if (bdaddr_mode == 0) {
		dev_info(dev, "no address set, unconfigured (btmgmt public-addr)\n");
		return;
	}
	if (bdaddr_mode != 2 && btmtkstp_factory_addr(&ba)) {
		dev_info(dev, "address from the bootloader\n");
	} else if (btmtkstp_laa(&ba)) {
		dev_info(dev, "stable locally administered address (%s)\n",
			 bdaddr_mode == 2 ? "bdaddr_mode=2" : "none from the bootloader");
	} else {
		dev_warn(dev, "neither an address nor a serial number from the bootloader, unconfigured\n");
		return;
	}
	bacpy(&hdev->public_addr, &ba);
}

/*
 * Vendor command 0xfc7a: sleep settings of the controller. Without it the controller stays
 * awake while idle and keeps the clock request of the consys up even when the consys itself
 * sleeps, so the SoC never switches the 26 MHz clock off. The first parameter byte selects the
 * sleep mode.
 */
static int btmtkstp_set_sleep(struct hci_dev *hdev)
{
	static const u8 param[] = { 0x03, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00 };
	struct sk_buff *skb;

	skb = __hci_cmd_sync(hdev, 0xfc7a, sizeof(param), param, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb))
		return PTR_ERR(skb);
	kfree_skb(skb);
	return 0;
}

static int btmtkstp_setup(struct hci_dev *hdev)
{
	struct hci_rp_read_local_version *ver;
	struct sk_buff *skb;

	/* the BT part was just switched on: start from a reset controller */
	skb = __hci_cmd_sync(hdev, HCI_OP_RESET, 0, NULL, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		bt_dev_err(hdev, "HCI reset failed: %ld", PTR_ERR(skb));
		return PTR_ERR(skb);
	}
	kfree_skb(skb);

	if (sleep_mode) {
		int ret = btmtkstp_set_sleep(hdev);

		/* the controller works without, it only draws more */
		if (ret)
			bt_dev_warn(hdev, "sleep settings failed: %d", ret);
	}

	skb = __hci_cmd_sync(hdev, HCI_OP_READ_LOCAL_VERSION, 0, NULL, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		bt_dev_err(hdev, "reading the version failed: %ld", PTR_ERR(skb));
		return PTR_ERR(skb);
	}
	if (skb->len >= sizeof(*ver)) {
		ver = (void *)skb->data;
		bt_dev_info(hdev, "HCI %u rev 0x%04x, LMP %u subver 0x%04x, manufacturer %u",
			    ver->hci_ver, __le16_to_cpu(ver->hci_rev), ver->lmp_ver,
			    __le16_to_cpu(ver->lmp_subver), __le16_to_cpu(ver->manufacturer));
	}
	kfree_skb(skb);

	return 0;
}

/* ---------------------------------------------------------------- system sleep */

/*
 * HCI_QUIRK_NO_SUSPEND_NOTIFIER keeps the links over the system sleep, but the core then does not
 * stop the search for LE devices either, and every device advertising nearby would wake the
 * system. Pause just that part here: end a connection attempt, during which the controller scans
 * for the peer, stop the scan and keep the core from starting another one until the resume.
 */
static void btmtkstp_le_pause(struct btmtkstp_dev *bdev)
{
	struct hci_cp_le_set_scan_enable cp = { .enable = LE_SCAN_DISABLE };
	struct hci_dev *hdev = bdev->hdev;
	struct hci_conn *conn;
	int ret = 0;

	/* as if it had timed out: the core then cancels it in the controller as well */
	hci_dev_lock(hdev);
	conn = hci_lookup_le_connect(hdev);
	if (conn && test_bit(HCI_CONN_CREATE, conn->flags))
		hci_cmd_sync_cancel_sync(hdev, ETIMEDOUT);
	hci_dev_unlock(hdev);

	hci_req_sync_lock(hdev);
	if (hdev_is_powered(hdev) && !hci_dev_test_flag(hdev, HCI_USER_CHANNEL)) {
		hdev->discovery_paused = true;
		hdev->scanning_paused = true;
		bdev->le_paused = true;
		/* the controller has no extended scan, a discovery ends with the scan */
		if (hci_dev_test_flag(hdev, HCI_LE_SCAN))
			ret = __hci_cmd_sync_status(hdev, HCI_OP_LE_SET_SCAN_ENABLE, sizeof(cp),
						    &cp, HCI_CMD_TIMEOUT);
	}
	hci_req_sync_unlock(hdev);
	if (ret)
		bt_dev_warn(hdev, "LE scan goes on in the system sleep: %d", ret);
}

/*
 * The resume of the core works out anew what to scan for, also after a link was lost in the
 * sleep. It only acts on a device marked as suspended.
 */
static void btmtkstp_le_resume(struct btmtkstp_dev *bdev)
{
	struct hci_dev *hdev = bdev->hdev;

	if (!bdev->le_paused)
		return;
	bdev->le_paused = false;

	hci_req_sync_lock(hdev);
	hdev->discovery_paused = false;	/* nothing to restart, the user space does that */
	hdev->suspended = true;
	hci_req_sync_unlock(hdev);

	hci_resume_dev(hdev);

	/* switched off meanwhile: the next power on starts the scan */
	hci_req_sync_lock(hdev);
	hdev->suspended = false;
	hdev->scanning_paused = false;
	hci_req_sync_unlock(hdev);
}

static int btmtkstp_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct btmtkstp_dev *bdev = container_of(nb, struct btmtkstp_dev, pm_nb);

	switch (action) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
		btmtkstp_le_pause(bdev);
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
		btmtkstp_le_resume(bdev);
		break;
	}
	return NOTIFY_DONE;
}

/* ---------------------------------------------------------------- probe */

static int btmtkstp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct btmtkstp_dev *bdev;
	struct hci_dev *hdev;
	int i, ret;

	bdev = devm_kzalloc(dev, sizeof(*bdev), GFP_KERNEL);
	if (!bdev)
		return -ENOMEM;
	bdev->dev = dev;
	mutex_init(&bdev->lock);
	skb_queue_head_init(&bdev->txq);
	INIT_WORK(&bdev->tx_work, btmtkstp_tx_work);

	bdev->cs = connac1_get(dev);
	if (IS_ERR(bdev->cs))
		return dev_err_probe(dev, PTR_ERR(bdev->cs), "no consys\n");

	hdev = hci_alloc_dev();
	if (!hdev) {
		ret = -ENOMEM;
		goto err_put;
	}
	bdev->hdev = hdev;
	hdev->bus = HCI_UART;
	hci_set_drvdata(hdev, bdev);
	hdev->open = btmtkstp_open;
	hdev->close = btmtkstp_close;
	hdev->flush = btmtkstp_flush;
	hdev->setup = btmtkstp_setup;
	hdev->send = btmtkstp_send_frame;
	hdev->set_bdaddr = btmtkstp_set_bdaddr;
	hdev->manufacturer = 70;	/* MediaTek */
	/* BT off at close loses the controller state: setup again at every open */
	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);
	/*
	 * Seen on the MT6785 consys (HCI 11, LMP subver 0xffd7): extended features page 2
	 * announces the synchronization train, but Read Synchronization Train Parameters
	 * (0x0c77) fails with Unknown Command and aborts the init. Do not read page 2.
	 */
	hci_set_quirk(hdev, HCI_QUIRK_BROKEN_LOCAL_EXT_FEATURES_PAGE_2);
	/*
	 * The consys stays powered in the system sleep and keeps its links: the
	 * controller holds them in sniff mode on its own and calls the host
	 * through the BGF wake-up line when it has an event or data. Do not let
	 * the core disconnect everything before a suspend; the PM notifier
	 * below stops the LE scans.
	 */
	hci_set_quirk(hdev, HCI_QUIRK_NO_SUSPEND_NOTIFIER);
	for (i = 0; i < nquirks; i++) {
		if (quirks[i] < 0 || quirks[i] >= __HCI_NUM_QUIRKS) {
			dev_warn(dev, "quirk %d out of range, ignored\n", quirks[i]);
			continue;
		}
		hci_set_quirk(hdev, quirks[i]);
		dev_info(dev, "quirk %d set (module parameter)\n", quirks[i]);
	}
	btmtkstp_init_bdaddr(dev, hdev);
	SET_HCIDEV_DEV(hdev, dev);
	platform_set_drvdata(pdev, bdev);

	bdev->sco = btmtkstp_sco_probe(dev, hdev);
	if (IS_ERR(bdev->sco)) {
		ret = PTR_ERR(bdev->sco);
		goto err_free;
	}
	if (bdev->sco)
		/* transparent air mode works through the packet interface (mSBC) */
		hci_set_quirk(hdev, HCI_QUIRK_WIDEBAND_SPEECH_SUPPORTED);
	else
		dev_info(dev, "no SCO packet interface, voice links without audio\n");

	ret = hci_register_dev(hdev);
	if (ret < 0) {
		dev_err(dev, "registering the HCI device failed: %d\n", ret);
		goto err_free;
	}
	ret = connac1_reset_register(bdev->cs, CONNAC1_FUNC_BT, &btmtkstp_reset_ops, bdev);
	if (ret)
		dev_warn(dev, "no chip reset handling: %d\n", ret);
	bdev->pm_nb.notifier_call = btmtkstp_pm_notify;
	ret = register_pm_notifier(&bdev->pm_nb);
	if (ret)
		dev_warn(dev, "LE scans go on in the system sleep: %d\n", ret);
	dev_info(dev, "MediaTek CONNAC1 Bluetooth over STP, %s\n", hdev->name);
	return 0;

err_free:
	hci_free_dev(hdev);
err_put:
	connac1_put(bdev->cs);
	return ret;
}

static void btmtkstp_remove(struct platform_device *pdev)
{
	struct btmtkstp_dev *bdev = platform_get_drvdata(pdev);

	unregister_pm_notifier(&bdev->pm_nb);
	connac1_reset_unregister(bdev->cs, CONNAC1_FUNC_BT);
	/* closes the device (BT off) if it is open */
	hci_unregister_dev(bdev->hdev);
	hci_free_dev(bdev->hdev);
	connac1_put(bdev->cs);
}

static const struct of_device_id btmtkstp_of_match[] = {
	{ .compatible = "mediatek,mt6785-bluetooth" },
	{ }
};
MODULE_DEVICE_TABLE(of, btmtkstp_of_match);

static struct platform_driver btmtkstp_driver = {
	.probe = btmtkstp_probe,
	.remove = btmtkstp_remove,
	.driver = {
		.name = "btmtkstp",
		.of_match_table = btmtkstp_of_match,
	},
};
module_platform_driver(btmtkstp_driver);

MODULE_DESCRIPTION("MediaTek CONNAC1 consys Bluetooth driver (STP over BTIF) ver " VERSION);
MODULE_VERSION(VERSION);
MODULE_LICENSE("GPL");
