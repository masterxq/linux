// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6382 MIPI-DSI bridge (DSI RX -> RDMA -> DSC -> DSI TX): SPI control interface,
 * takeover of a bootloader-initialised chip.
 *
 * The MT6382 is controlled through a vendor SPI slave protocol with 32-bit little-endian register
 * addresses, sent LSB first on the wire:
 *
 *   read:  [CR, addr(4), len-1(4)] [RS] -> status & 0x06 == 0x06
 *          [RD, dummy(len)]        [RS] -> no error bits, poll RDWR_FINISH
 *   write: [CW, addr(4), len-1(4)] [RS] -> status & 0x06 == 0x06
 *          [WD, data(len)]         [RS] -> no error bits, poll RDWR_FINISH
 *   error: [WS, 0xff] clears the slave error status
 *   init:  [CT, 0x04] selects 4-byte single-wire transfers
 *
 * At probe the driver takes the chip over as the bootloader left it and only issues read commands
 * (CR/RD/RS). Everything that changes the state of the chip - register writes (CW/WD), the
 * "write status" and "config type" commands - is refused unless the module parameter "allow_writes"
 * is set, with these exceptions. "init_on_cfg_error": if the read-only chip ID read fails in the
 * config phase, the driver runs exactly the vendor spislv_init() sequence once (CT, SPISLV_CTRL,
 * DRV_CFG0) and reads again. The 26 MHz clock output for an NFC controller: with
 * "mediatek,nfc-clkreq-gpios" the output follows the clock request line of that controller (bit
 * NFC_CK_OUT_EN in CKBUF_CTRL, read-modify-write), independent of the display path. The
 * power-down while the display is off and the bring-up after it ("power_down", see there). And the
 * recovery ("recover", see there): a reset of the display path re-initialises bridge and panel.
 *
 * The driver stays bound even when the bridge does not answer, so that the SPI parameters can be
 * varied through debugfs.
 *
 * DRM ("drm" module parameter, default off): the driver becomes the drm_bridge between the SoC DSI
 * host and the panel. It registers itself as DSI device on the SoC host (4 lanes RGB888, sync-pulse
 * video, clock lane LP in blanking, as lk programs the link) and provides a DSI host for the panel
 * that sends commands through the TX command queue over SPI. The first enable takes the bridge over
 * as lk left it (TX started in video mode, RX in IPI mode); nothing of the bridge is reprogrammed.
 * With "drm" off no DSI device is registered, the SoC DSI host never gets a downstream device and
 * mediatek-drm never binds a card.
 *
 * The protocol, timing and limits follow MediaTek's GPL-2.0 vendor driver spi_slave.c ("SPI driver
 * for mt6382", Copyright (C) 2018 MediaTek Inc.) as shipped in the Motorola Moto G60s vendor
 * kernel, together with the SPI controller settings it hands to the vendor spi-mt65xx driver (LSB
 * first, tick delay, CS timing). The code here is a re-implementation on top of regmap.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/pm.h>
#include <linux/platform_data/spi-mt65xx.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <video/mipi_display.h>

/* SPI slave commands */
#define MT6382_CMD_RS			0x06	/* read status */
#define MT6382_CMD_WS			0x08	/* write status */
#define MT6382_CMD_CR			0x0a	/* config read */
#define MT6382_CMD_CW			0x0c	/* config write */
#define MT6382_CMD_WD			0x0e	/* write data */
#define MT6382_CMD_CT			0x10	/* config type */
#define MT6382_CMD_RD			0x81	/* read data */

#define MT6382_CT_4BYTE_SINGLE		0x04
#define MT6382_WS_CLEAR_ALL		0xff

/* SPI slave status byte (second byte of the RS answer) */
#define MT6382_SR_SLV_ON		BIT(0)
#define MT6382_SR_CFG_SUCCESS		BIT(1)
#define MT6382_SR_TXRX_FIFO_RDY		BIT(2)
#define MT6382_SR_RD_ERR		BIT(3)
#define MT6382_SR_WR_ERR		BIT(4)
#define MT6382_SR_RDWR_FINISH		BIT(5)
#define MT6382_SR_TIMEOUT_ERR		BIT(6)
#define MT6382_SR_CMD_ERR		BIT(7)
#define MT6382_SR_CFG_READY		(MT6382_SR_CFG_SUCCESS | MT6382_SR_TXRX_FIFO_RDY)
#define MT6382_SR_ERRORS		(MT6382_SR_RD_ERR | MT6382_SR_WR_ERR | \
					 MT6382_SR_TIMEOUT_ERR)

/* stop reading the register list after this many failures in a row */
#define MT6382_PROBE_MAX_FAILS		3

/* limits of the vendor driver */
#define MT6382_XFER_MAX			(SZ_64K - 1)
#define MT6382_FINISH_POLLS		10
#define MT6382_RETRIES			10

/*
 * Bus speed. The vendor driver starts with 6.5 MHz for both directions and only switches to 55 MHz
 * (TX) / 28 MHz (RX) after re-initialising the bridge, which this driver never does.
 */
#define MT6382_SPI_LOW_HZ		6500000
#define MT6382_SPI_MIN_HZ		100000
#define MT6382_SPI_TX_MAX_HZ		55000000
#define MT6382_SPI_RX_MAX_HZ		28000000

/* "low-speed-tick-delay" of the vendor DT */
#define MT6382_MTK_TICK_DELAY_LOW	4
/*
 * Vendor spi-mt65xx: CS setup, hold and idle time = 2 * sck_time ticks when
 * the chip config leaves them 0, i.e. 18 ticks of 109.2 MHz at 6.5 MHz.
 */
#define MT6382_CS_TIME_NS		165

/* registers */
#define MT6382_REG_CHIP_ID		0x00000
#define MT6382_CHIP_ID_MASK		GENMASK(31, 16)
#define MT6382_CHIP_ID_VAL		0x63820000
#define MT6382_REG_CKBUF_CTRL		0x000a0
#define MT6382_CKBUF_INIT		0x02	/* after reset; NFC output off */
#define MT6382_CKBUF_NFC_CK_OUT_EN	BIT(5)
#define MT6382_REG_LDO_STATUS		0x000ac
#define MT6382_REG_SPISLV_CTRL		0x02000
#define MT6382_SPISLV_CTRL_INIT		0x00000040	/* early-trans 0 (vendor DT) */
#define MT6382_REG_IOCFG_DRV_CFG0	0x05000
#define MT6382_DRV_CFG0_SPIS_SLVO	GENMASK(23, 21)
#define MT6382_SLAVE_DRIVE_STRENGTH	3		/* vendor DT slave-drive-strength */
#define MT6382_REG_DSI_TX_START		0x21000
#define MT6382_REG_DSI_TX_MODE		0x21014
#define MT6382_REG_RX_MODE		0x23170
#define MT6382_MAX_REGISTER		0x4fffc

#define MT6382_SMALL_BUF		16

static bool allow_writes;
module_param(allow_writes, bool, 0644);
MODULE_PARM_DESC(allow_writes,
		 "Allow commands that change the bridge state (register writes, WS, CT). Default: off");

static int mt6382_drm_set(const char *val, const struct kernel_param *kp);
static const struct kernel_param_ops mt6382_drm_ops = {
	.set = mt6382_drm_set,
	.get = param_get_bool,
};
static bool drm;
module_param_cb(drm, &mt6382_drm_ops, &drm, 0644);
MODULE_PARM_DESC(drm,
		 "Build the DRM pipeline (register the DSI device on the SoC host) after drm_delay_ms. Default: off");

static uint drm_delay_ms = 20000;
module_param(drm_delay_ms, uint, 0644);
MODULE_PARM_DESC(drm_delay_ms, "Delay between switching drm on and registering the DSI device (ms)");

static bool init_on_cfg_error;
module_param(init_on_cfg_error, bool, 0444);
MODULE_PARM_DESC(init_on_cfg_error,
		 "If the read-only chip ID read fails in the config phase, run the vendor spislv_init sequence once (CT, SPISLV_CTRL, DRV_CFG0) and read again. Default: off");

/*
 * Registers read in takeover mode. The vendor driver reads all of them while the display is
 * running, so reading them does not disturb the bridge. Everything else is not readable through
 * regmap on purpose.
 */
static const u32 mt6382_known_regs[] = {
	0x00000, 0x00008, 0x00010, 0x00064, 0x00080, 0x00084,	/* SYSREG */
	0x000a0, 0x000a4, 0x000a8, 0x000ac,
	0x05000,						/* IOCFG DRV_CFG0 */
	0x14010, 0x14020, 0x1412c,				/* OCLA */
	0x20000,						/* DSC */
	0x21000, 0x2100c, 0x21010, 0x21014, 0x21018, 0x2101c,	/* DSI TX */
	0x21020, 0x21024, 0x21028, 0x2102c, 0x21050, 0x21054,
	0x21058, 0x21104, 0x21110, 0x21114, 0x21118, 0x2111c,
	0x2200c, 0x22028, 0x2202c, 0x22030, 0x2203c,		/* MIPI TX */
	0x23170, 0x23174,					/* MMSYS_CONFIG */
	0x24014,						/* RDMA */
	0x25020, 0x2502c, 0x25030,				/* MUTEX */
};

/*
 * Wider read-only snapshot (debugfs "dump"): the register blocks the vendor
 * init sequence programs (ddp_disp_bdg.c bdg_common_init/bdg_tx_init/
 * bdg_dsc_init/mipi_dsi_rx_mac_init), word by word. Only blocks that are
 * powered while the display runs; left out on purpose: EFUSE (reads may
 * trigger the fuse logic), GCE, the RX D-PHY at 0x40000 and the interrupt
 * status registers of the DSI2 device (0xd00c, 0xd200-0xd2ff), which may
 * clear on read.
 */
static const struct {
	u32 start, end;		/* end inclusive */
} mt6382_dump_ranges[] = {
	{ 0x00000, 0x000ac },	/* SYSREG */
	{ 0x02000, 0x02000 },	/* SPISLV_CTRL */
	{ 0x03000, 0x03018 },	/* TOPCKGEN */
	{ 0x04000, 0x0400c },	/* APMIXEDSYS */
	{ 0x04200, 0x04224 },
	{ 0x05000, 0x05000 },	/* IOCFG DRV_CFG0 */
	{ 0x0d000, 0x0d008 },	/* DSI2 device (RX MAC) */
	{ 0x0d010, 0x0d1fc },
	{ 0x0d300, 0x0d4ec },
	{ 0x14000, 0x14500 },	/* OCLA (RX lanes) */
	{ 0x20000, 0x20200 },	/* DSC */
	{ 0x21000, 0x211fc },	/* DSI TX */
	{ 0x21400, 0x2141c },
	{ 0x22000, 0x22554 },	/* MIPI TX */
	{ 0x23000, 0x231a8 },	/* MMSYS_CONFIG */
	{ 0x24000, 0x240b4 },	/* RDMA */
	{ 0x25000, 0x25030 },	/* MUTEX */
};

struct mt6382_bufs {
	u8 cmd[9];
	u8 rs_tx[2];
	u8 rs_rx[2];
	u8 ws[2];
	u8 ct[2];
	u8 data_tx[MT6382_SMALL_BUF];
	u8 data_rx[MT6382_SMALL_BUF];
};

struct mt6382 {
	struct device *dev;
	struct spi_device *spi;
	struct regmap *regmap;
	struct dentry *debugfs;

	/* serialises the SPI command sequences, the buffers and SPI settings */
	struct mutex lock;
	struct mt6382_bufs *bufs;	/* separate allocation, DMA-safe */

	struct mtk_chip_config chip_cfg;	/* handed to spi-mt65xx */
	void *orig_controller_data;
	bool mtk_controller;
	u32 tx_hz;
	u32 rx_hz;
	u32 cs_time_ns;

	/* the vendor init sequence may write exactly these, nothing else */
	bool init_running;
	/* DRM: one register write on behalf of the panel host (m->lock held) */
	bool scoped_write;

	bool connected;
	u32 chip_id;
	u8 last_status;
	unsigned int err_cfg;
	unsigned int err_status;
	unsigned int err_finish;
	unsigned int err_bus;
	unsigned int refused;

	u32 dbg_addr;

	/* DRM */
	struct drm_bridge bridge;
	struct mipi_dsi_host panel_host;	/* for the panel behind the TX */
	struct mipi_dsi_device *dsi;		/* us, on the SoC DSI host */
	struct mipi_dsi_device *panel_dsi;
	struct drm_panel *panel;
	struct device_node *soc_host_node;
	struct device_node *panel_node;
	struct delayed_work drm_work;
	unsigned int drm_tries;
	bool drm_host_registered;
	bool drm_bridge_added;
	bool drm_done;
	bool tx_running;			/* TX video running at DRM start */
	bool takeover_pending;			/* first enable keeps the bridge as it is */
	bool tx_writes;				/* TX command queue may be written */
	bool bridge_off;			/* bridge and panel off, next enable inits */
	bool recovering;			/* bridge writes of a re-initialisation */
	bool bridge_lost;			/* path reset of a bridge that does not answer */

	/* power-down while the display is off */
	struct work_struct power_off_work;
	struct drm_crtc_commit *off_commit;	/* the commit that switched the display off */
	bool power_off_pending;			/* set by disable, queued by post_disable */
	bool powered_down;			/* power-off done, reference clock released */

	/* 26 MHz reference (XO): held for the display and for the NFC output */
	struct clk *xo;
	bool xo_display;
	bool ckbuf_known;			/* CKBUF_CTRL holds the value written last */

	/* monitor of the running bridge and reset of the display path */
	struct delayed_work monitor_work;
	struct work_struct reset_work;
	unsigned int resets;			/* resets in a row without a good check */

	/* RESETB (GPIO32), requested at the first re-initialisation only */
	struct gpio_desc *reset_gpio;
	bool reset_gpio_tried;
	struct mt6382_trace *trace;		/* last re-initialisation, debugfs reinit_trace */

	/* NFC clock output, following the request line; nfc_clk_on under m->lock */
	struct gpio_desc *nfc_clkreq;
	int nfc_clkreq_irq;
	bool nfc_clk_on;
	bool xo_nfc;				/* reference held for the NFC output, bridge off */
	bool nfc_out_open;			/* bridge off, output left enabled */
};

static struct mt6382 *mt6382_dev;		/* single instance, for the "drm" parameter */

static void mt6382_decode_status(u8 s, char *buf, size_t len)
{
	snprintf(buf, len, "0x%02x [%s%s%s%s%s%s%s%s]", s,
		 s & MT6382_SR_SLV_ON ? " SLV_ON" : "",
		 s & MT6382_SR_CFG_SUCCESS ? " CFG_SUCCESS" : "",
		 s & MT6382_SR_TXRX_FIFO_RDY ? " FIFO_RDY" : "",
		 s & MT6382_SR_RD_ERR ? " RD_ERR" : "",
		 s & MT6382_SR_WR_ERR ? " WR_ERR" : "",
		 s & MT6382_SR_RDWR_FINISH ? " RDWR_FINISH" : "",
		 s & MT6382_SR_TIMEOUT_ERR ? " TIMEOUT_ERR" : "",
		 s & MT6382_SR_CMD_ERR ? " CMD_ERR" : "");
}

/*
 * Commands that change the slave state are allowed with allow_writes, or
 * while the vendor init sequence runs (CT, SPISLV_CTRL and DRV_CFG0 only).
 */
static bool mt6382_may_write(struct mt6382 *m, const char *what, u32 addr,
			     bool init_ok)
{
	if (READ_ONCE(allow_writes) || (init_ok && m->init_running) || m->scoped_write ||
	    m->recovering)
		return true;

	m->refused++;
	dev_warn_ratelimited(m->dev, "refusing %s (addr 0x%05x): allow_writes=0\n",
			     what, addr);
	return false;
}

/* apply bit order, CS timing and sample settings; m->lock held */
static int mt6382_apply_spi_settings(struct mt6382 *m)
{
	struct spi_device *spi = m->spi;

	spi->cs_setup.value = m->cs_time_ns;
	spi->cs_setup.unit = SPI_DELAY_UNIT_NSECS;
	spi->cs_hold.value = m->cs_time_ns;
	spi->cs_hold.unit = SPI_DELAY_UNIT_NSECS;
	spi->cs_inactive.value = m->cs_time_ns;
	spi->cs_inactive.unit = SPI_DELAY_UNIT_NSECS;
	spi->bits_per_word = 8;

	return spi_setup(spi);
}

/*
 * SPI controller errors must not look like slave errors (-EIO), which are
 * retried; controller errors are not.
 */
static int mt6382_bus_err(int ret)
{
	return ret == -EIO ? -ECOMM : ret;
}

/* one [RS] transfer, appended to an existing message or sent alone */
static void mt6382_prep_rs(struct mt6382 *m, struct spi_transfer *x)
{
	struct mt6382_bufs *b = m->bufs;

	b->rs_tx[0] = MT6382_CMD_RS;
	b->rs_tx[1] = 0;
	b->rs_rx[0] = 0;
	b->rs_rx[1] = 0;
	x->tx_buf = b->rs_tx;
	x->rx_buf = b->rs_rx;
	x->len = sizeof(b->rs_tx);
	x->speed_hz = m->rx_hz;
}

/* RS alone; m->lock held */
static int mt6382_read_status(struct mt6382 *m, u8 *status)
{
	struct spi_transfer x = { };
	int ret;

	mt6382_prep_rs(m, &x);
	ret = spi_sync_transfer(m->spi, &x, 1);
	if (ret)
		return ret;

	*status = m->bufs->rs_rx[1];
	m->last_status = *status;
	return 0;
}

/* [WS, 0xff]: clear the slave error status; m->lock held */
static int mt6382_clear_status(struct mt6382 *m, u32 addr)
{
	struct mt6382_bufs *b = m->bufs;
	struct spi_transfer x = { };
	int ret;

	/* the vendor init sequence does not cover WS: allow_writes only */
	if (!mt6382_may_write(m, "WS (clear error status)", addr, false))
		return -EPERM;

	b->ws[0] = MT6382_CMD_WS;
	b->ws[1] = MT6382_WS_CLEAR_ALL;
	x.tx_buf = b->ws;
	x.len = sizeof(b->ws);
	x.speed_hz = m->tx_hz;
	ret = spi_sync_transfer(m->spi, &x, 1);
	if (ret)
		m->err_bus++;
	return ret;
}

/* [CT, 0x04]: select 4-byte single-wire transfers; m->lock held */
static int mt6382_config_type(struct mt6382 *m)
{
	struct mt6382_bufs *b = m->bufs;
	struct spi_transfer x = { };

	if (!mt6382_may_write(m, "CT (config type)", 0, true))
		return -EPERM;

	b->ct[0] = MT6382_CMD_CT;
	b->ct[1] = MT6382_CT_4BYTE_SINGLE;
	x.tx_buf = b->ct;
	x.len = sizeof(b->ct);
	x.speed_hz = m->tx_hz;
	return spi_sync_transfer(m->spi, &x, 1);
}

/* one access of at most MT6382_XFER_MAX bytes, no retries; m->lock held */
static int mt6382_xfer_once(struct mt6382 *m, u32 addr, void *val, u32 len,
			    bool read)
{
	struct mt6382_bufs *b = m->bufs;
	struct spi_transfer x[2] = { };
	u8 *tx = b->data_tx, *rx = b->data_rx;
	bool spislv_ctrl_write = !read && addr == MT6382_REG_SPISLV_CTRL;
	unsigned int polls = 0;
	u8 status;
	int ret;

	/* config phase: [CR|CW, addr, len - 1] [RS] */
	b->cmd[0] = read ? MT6382_CMD_CR : MT6382_CMD_CW;
	put_unaligned_le32(addr, &b->cmd[1]);
	put_unaligned_le32(len - 1, &b->cmd[5]);
	x[0].tx_buf = b->cmd;
	x[0].len = sizeof(b->cmd);
	x[0].speed_hz = m->tx_hz;
	x[0].cs_change = 1;
	mt6382_prep_rs(m, &x[1]);

	ret = spi_sync_transfer(m->spi, x, ARRAY_SIZE(x));
	if (ret) {
		m->err_bus++;
		return mt6382_bus_err(ret);
	}

	status = b->rs_rx[1];
	m->last_status = status;
	/* vendor: the status is not valid while the early-transfer bit changes */
	if (spislv_ctrl_write)
		status = MT6382_SR_CFG_READY;
	if ((status & MT6382_SR_CFG_READY) != MT6382_SR_CFG_READY) {
		m->err_cfg++;
		dev_dbg(m->dev, "config %s 0x%05x: status 0x%02x\n",
			read ? "read" : "write", addr, status);
		return -EIO;
	}

	/* data phase: [RD|WD, data] [RS] */
	if (len + 1 > MT6382_SMALL_BUF) {
		tx = kzalloc(2 * (len + 1), GFP_KERNEL);
		if (!tx)
			return -ENOMEM;
		rx = tx + len + 1;
	} else {
		memset(tx, 0, MT6382_SMALL_BUF);
		memset(rx, 0, MT6382_SMALL_BUF);
	}

	memset(x, 0, sizeof(x));
	if (read) {
		tx[0] = MT6382_CMD_RD;
		x[0].rx_buf = rx;
		x[0].speed_hz = m->rx_hz;
	} else {
		tx[0] = MT6382_CMD_WD;
		memcpy(tx + 1, val, len);
		x[0].speed_hz = m->tx_hz;
	}
	x[0].tx_buf = tx;
	x[0].len = len + 1;
	x[0].cs_change = 1;
	mt6382_prep_rs(m, &x[1]);

	ret = spi_sync_transfer(m->spi, x, ARRAY_SIZE(x));
	if (ret) {
		m->err_bus++;
		ret = mt6382_bus_err(ret);
		goto out;
	}

	status = b->rs_rx[1];
	m->last_status = status;
	if (spislv_ctrl_write)
		status = MT6382_SR_CFG_READY | MT6382_SR_RDWR_FINISH;
	if (status & MT6382_SR_ERRORS) {
		m->err_status++;
		dev_dbg(m->dev, "%s 0x%05x: error status 0x%02x\n",
			read ? "read" : "write", addr, status);
		mt6382_clear_status(m, addr);
		ret = -EIO;
		goto out;
	}

	while (!(status & MT6382_SR_RDWR_FINISH)) {
		if (polls++ >= MT6382_FINISH_POLLS) {
			m->err_finish++;
			ret = -EBUSY;
			goto out;
		}
		fsleep(1000);
		ret = mt6382_read_status(m, &status);
		if (ret) {
			m->err_bus++;
			ret = mt6382_bus_err(ret);
			goto out;
		}
	}

	if (read)
		memcpy(val, rx + 1, len);
out:
	if (tx != b->data_tx)
		kfree(tx);
	return ret;
}

/* m->lock held */
static int mt6382_xfer_locked(struct mt6382 *m, u32 addr, void *val,
			      size_t len, bool read)
{
	u8 *p = val;
	unsigned int try;
	int ret = 0;

	if (!read) {
		bool init_reg = addr == MT6382_REG_SPISLV_CTRL ||
				addr == MT6382_REG_IOCFG_DRV_CFG0;

		if (!mt6382_may_write(m, "register write", addr, init_reg && len == 4))
			return -EPERM;
	}

	while (len) {
		u32 chunk = min_t(size_t, len, MT6382_XFER_MAX);

		for (try = 0; ; try++) {
			ret = mt6382_xfer_once(m, addr, p, chunk, read);
			/*
			 * Like the vendor driver, repeat accesses the slave
			 * rejected (-EIO) or did not finish (-EBUSY). Do not
			 * repeat SPI controller errors (e.g. the transfer
			 * timeout of the SPI core), so a dead bus costs one
			 * timeout per access and never stalls for long.
			 */
			if (!ret)
				break;
			if (ret != -EIO && ret != -EBUSY)
				return ret;
			if (try >= MT6382_RETRIES) {
				dev_warn_ratelimited(m->dev,
					"%s 0x%05x failed after %u tries: %d (status 0x%02x)\n",
					read ? "read" : "write", addr, try + 1,
					ret, m->last_status);
				return ret;
			}
		}
		addr += chunk;
		p += chunk;
		len -= chunk;
	}
	return 0;
}

static int mt6382_xfer(struct mt6382 *m, u32 addr, void *val, size_t len,
		       bool read)
{
	int ret;

	if (!len)
		return 0;

	mutex_lock(&m->lock);
	ret = mt6382_xfer_locked(m, addr, val, len, read);
	mutex_unlock(&m->lock);
	return ret;
}

static int mt6382_read32_locked(struct mt6382 *m, u32 addr, u32 *val)
{
	u8 buf[4];
	int ret;

	ret = mt6382_xfer_locked(m, addr, buf, sizeof(buf), true);
	if (!ret)
		*val = get_unaligned_le32(buf);
	return ret;
}

static int mt6382_write32_locked(struct mt6382 *m, u32 addr, u32 val)
{
	u8 buf[4];

	put_unaligned_le32(val, buf);
	return mt6382_xfer_locked(m, addr, buf, sizeof(buf), false);
}

static int mt6382_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	struct mt6382 *m = context;
	u8 buf[4];
	int ret;

	ret = mt6382_xfer(m, reg, buf, sizeof(buf), true);
	if (!ret)
		*val = get_unaligned_le32(buf);
	return ret;
}

static int mt6382_reg_write(void *context, unsigned int reg, unsigned int val)
{
	struct mt6382 *m = context;
	u8 buf[4];

	put_unaligned_le32(val, buf);
	return mt6382_xfer(m, reg, buf, sizeof(buf), false);
}

static bool mt6382_readable_reg(struct device *dev, unsigned int reg)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt6382_known_regs); i++)
		if (mt6382_known_regs[i] == reg)
			return true;
	return false;
}

static bool mt6382_volatile_reg(struct device *dev, unsigned int reg)
{
	return true;
}

static const struct regmap_config mt6382_regmap_config = {
	.name = "mt6382",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = MT6382_MAX_REGISTER,
	.reg_read = mt6382_reg_read,
	.reg_write = mt6382_reg_write,
	.readable_reg = mt6382_readable_reg,
	.volatile_reg = mt6382_volatile_reg,
	.cache_type = REGCACHE_NONE,
};

/* log the raw slave status (RS only, changes nothing); m->lock held */
static void mt6382_log_status_locked(struct mt6382 *m, const char *step)
{
	char sbuf[96];
	u8 status;
	int ret;

	ret = mt6382_read_status(m, &status);
	if (ret) {
		dev_info(m->dev, "%s: RS failed: %d\n", step, ret);
		return;
	}
	mt6382_decode_status(status, sbuf, sizeof(sbuf));
	dev_info(m->dev, "%s: status %s\n", step, sbuf);
}

/*
 * Exactly what the vendor spislv_init() does at every boot: CT {0x10, 0x04}, then SPISLV_CTRL =
 * 0x40 | (low_speed_early_trans << 16) with the status ignored, then DRV_CFG0[23:21] =
 * slave_drive_strength by read-modify-write. The vendor DT of the Moto G60s has
 * low-speed-early-trans = 0, slave-drive-strength = 3. m->lock held.
 */
static int mt6382_vendor_init_locked(struct mt6382 *m)
{
	u32 val, nval;
	int ret;

	m->init_running = true;

	ret = mt6382_config_type(m);
	dev_info(m->dev, "init 1/3: CT {0x10, 0x04}: %d\n", ret);
	mt6382_log_status_locked(m, "init 1/3 after CT");
	if (ret)
		goto out;

	ret = mt6382_write32_locked(m, MT6382_REG_SPISLV_CTRL, MT6382_SPISLV_CTRL_INIT);
	dev_info(m->dev, "init 2/3: SPISLV_CTRL 0x%05x = 0x%08x: %d (raw status 0x%02x, ignored as in the vendor driver)\n",
		 MT6382_REG_SPISLV_CTRL, MT6382_SPISLV_CTRL_INIT, ret, m->last_status);
	mt6382_log_status_locked(m, "init 2/3 after SPISLV_CTRL");
	if (ret)
		goto out;

	ret = mt6382_read32_locked(m, MT6382_REG_IOCFG_DRV_CFG0, &val);
	dev_info(m->dev, "init 3/3: DRV_CFG0 0x%05x read: %d, val 0x%08x (status 0x%02x)\n",
		 MT6382_REG_IOCFG_DRV_CFG0, ret, ret ? 0 : val, m->last_status);
	if (ret)
		goto out;

	nval = (val & ~MT6382_DRV_CFG0_SPIS_SLVO) |
	       FIELD_PREP(MT6382_DRV_CFG0_SPIS_SLVO, MT6382_SLAVE_DRIVE_STRENGTH);
	ret = mt6382_write32_locked(m, MT6382_REG_IOCFG_DRV_CFG0, nval);
	dev_info(m->dev, "init 3/3: DRV_CFG0 0x%05x = 0x%08x: %d (status 0x%02x)\n",
		 MT6382_REG_IOCFG_DRV_CFG0, nval, ret, m->last_status);
	mt6382_log_status_locked(m, "init 3/3 after DRV_CFG0");
out:
	m->init_running = false;
	return ret;
}

static int mt6382_read_chip_id_locked(struct mt6382 *m)
{
	u32 id;
	int ret;

	ret = mt6382_read32_locked(m, MT6382_REG_CHIP_ID, &id);
	if (ret)
		return ret;
	m->chip_id = id;
	if ((id & MT6382_CHIP_ID_MASK) != MT6382_CHIP_ID_VAL)
		return -ENODEV;
	return 0;
}

/* chip ID check, optionally with the vendor init on a config error */
static int mt6382_connect(struct mt6382 *m, bool may_init)
{
	unsigned int cfg_before;
	int ret;

	mutex_lock(&m->lock);
	mt6382_log_status_locked(m, "connect: before first access");

	cfg_before = m->err_cfg;
	ret = mt6382_read_chip_id_locked(m);
	dev_info(m->dev, "connect: chip id read (read-only): %d, id 0x%08x, status 0x%02x, cfg/status/finish errors %u/%u/%u\n",
		 ret, m->chip_id, m->last_status, m->err_cfg, m->err_status, m->err_finish);

	if (ret == -EIO && m->err_cfg > cfg_before && may_init) {
		dev_info(m->dev, "connect: config error, running the vendor spislv_init sequence\n");
		ret = mt6382_vendor_init_locked(m);
		if (!ret) {
			ret = mt6382_read_chip_id_locked(m);
			dev_info(m->dev, "connect: chip id read after init: %d, id 0x%08x, status 0x%02x\n",
				 ret, m->chip_id, m->last_status);
		}
	}

	m->connected = !ret;
	mutex_unlock(&m->lock);
	return ret;
}

/* ------------------------------------------------------------------ debugfs */

/* same format as the register dump of the vendor driver */
static int mt6382_regs_show(struct seq_file *s, void *data)
{
	struct mt6382 *m = s->private;
	unsigned int i, val;
	int ret;

	for (i = 0; i < ARRAY_SIZE(mt6382_known_regs); i++) {
		u32 reg = mt6382_known_regs[i];

		ret = regmap_read(m->regmap, reg, &val);
		if (ret)
			seq_printf(s, "addr:0x%08x, err:%d\n", reg, ret);
		else
			seq_printf(s, "addr:0x%08x, val:0x%08x\n", reg, val);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6382_regs);

static int mt6382_dump_show(struct seq_file *s, void *data)
{
	struct mt6382 *m = s->private;
	unsigned int i, fails = 0;
	u32 addr, val;
	int ret;

	for (i = 0; i < ARRAY_SIZE(mt6382_dump_ranges); i++) {
		for (addr = mt6382_dump_ranges[i].start;
		     addr <= mt6382_dump_ranges[i].end; addr += 4) {
			mutex_lock(&m->lock);
			ret = mt6382_read32_locked(m, addr, &val);
			mutex_unlock(&m->lock);
			if (ret) {
				seq_printf(s, "addr:0x%08x, err:%d\n", addr, ret);
				if (++fails >= MT6382_PROBE_MAX_FAILS)
					return 0;
				continue;
			}
			fails = 0;
			seq_printf(s, "addr:0x%08x, val:0x%08x\n", addr, val);
		}
	}
	return 0;
}
/* one pass over the hardware: a buffer large enough that seq_file never retries */
static int mt6382_dump_open(struct inode *inode, struct file *file)
{
	return single_open_size(file, mt6382_dump_show, inode->i_private, SZ_128K);
}

static const struct file_operations mt6382_dump_fops = {
	.owner = THIS_MODULE,
	.open = mt6382_dump_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int mt6382_status_show(struct seq_file *s, void *data)
{
	struct mt6382 *m = s->private;
	struct spi_device *spi = m->spi;
	char sbuf[96];

	mutex_lock(&m->lock);
	mt6382_decode_status(m->last_status, sbuf, sizeof(sbuf));
	seq_printf(s, "connected: %d\n", m->connected);
	seq_printf(s, "chip_id: 0x%08x\n", m->chip_id);
	seq_printf(s, "spi_tx_hz: %u\nspi_rx_hz: %u\n", m->tx_hz, m->rx_hz);
	seq_printf(s, "spi_mode: %u\nlsb_first: %d\n", (unsigned int)(spi->mode & SPI_MODE_X_MASK),
		   !!(spi->mode & SPI_LSB_FIRST));
	seq_printf(s, "cs_time_ns: %u\n", m->cs_time_ns);
	seq_printf(s, "mtk_controller: %d\ntick_delay: %u\nsample_sel: %u\n",
		   m->mtk_controller, m->chip_cfg.tick_delay, m->chip_cfg.sample_sel);
	seq_printf(s, "allow_writes: %d\ninit_on_cfg_error: %d\n",
		   READ_ONCE(allow_writes), init_on_cfg_error);
	seq_printf(s, "last_status: %s\n", sbuf);
	seq_printf(s, "err_config: %u\nerr_status: %u\nerr_finish_timeout: %u\n",
		   m->err_cfg, m->err_status, m->err_finish);
	seq_printf(s, "err_bus: %u\nrefused_writes: %u\n", m->err_bus, m->refused);
	mutex_unlock(&m->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6382_status);

/* rs: one RS command, nothing else */
static int mt6382_rs_show(struct seq_file *s, void *data)
{
	struct mt6382 *m = s->private;
	char sbuf[96];
	u8 status;
	int ret;

	mutex_lock(&m->lock);
	ret = mt6382_read_status(m, &status);
	mutex_unlock(&m->lock);
	if (ret) {
		seq_printf(s, "error %d\n", ret);
		return 0;
	}
	mt6382_decode_status(status, sbuf, sizeof(sbuf));
	seq_printf(s, "%s\n", sbuf);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6382_rs);

/* reg: read the register at reg_addr (any 4-byte aligned address) */
static int mt6382_reg_show(struct seq_file *s, void *data)
{
	struct mt6382 *m = s->private;
	u32 addr = READ_ONCE(m->dbg_addr);
	u32 val = 0;
	int ret;

	if (addr & 3 || addr > MT6382_MAX_REGISTER) {
		seq_printf(s, "addr:0x%08x, err:%d (unaligned or out of range)\n", addr, -EINVAL);
		return 0;
	}

	mutex_lock(&m->lock);
	ret = mt6382_read32_locked(m, addr, &val);
	mutex_unlock(&m->lock);
	if (ret)
		seq_printf(s, "addr:0x%08x, err:%d, status:0x%02x\n", addr, ret, m->last_status);
	else
		seq_printf(s, "addr:0x%08x, val:0x%08x, status:0x%02x\n",
			   addr, val, m->last_status);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6382_reg);

static int mt6382_set_param(struct mt6382 *m, u32 *field, u64 val, u64 min, u64 max)
{
	int ret;

	if (val < min || val > max)
		return -EINVAL;

	mutex_lock(&m->lock);
	*field = val;
	ret = mt6382_apply_spi_settings(m);
	mutex_unlock(&m->lock);
	return ret;
}

static int mt6382_get_tx_hz(void *data, u64 *val)
{
	*val = ((struct mt6382 *)data)->tx_hz;
	return 0;
}

static int mt6382_set_tx_hz(void *data, u64 val)
{
	struct mt6382 *m = data;

	return mt6382_set_param(m, &m->tx_hz, val, MT6382_SPI_MIN_HZ,
				min_t(u32, MT6382_SPI_TX_MAX_HZ, m->spi->max_speed_hz));
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_tx_hz_fops, mt6382_get_tx_hz, mt6382_set_tx_hz, "%llu\n");

static int mt6382_get_rx_hz(void *data, u64 *val)
{
	*val = ((struct mt6382 *)data)->rx_hz;
	return 0;
}

static int mt6382_set_rx_hz(void *data, u64 val)
{
	struct mt6382 *m = data;

	return mt6382_set_param(m, &m->rx_hz, val, MT6382_SPI_MIN_HZ,
				min_t(u32, MT6382_SPI_RX_MAX_HZ, m->spi->max_speed_hz));
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_rx_hz_fops, mt6382_get_rx_hz, mt6382_set_rx_hz, "%llu\n");

static int mt6382_get_tick(void *data, u64 *val)
{
	*val = ((struct mt6382 *)data)->chip_cfg.tick_delay;
	return 0;
}

static int mt6382_set_tick(void *data, u64 val)
{
	struct mt6382 *m = data;

	return mt6382_set_param(m, &m->chip_cfg.tick_delay, val, 0, 7);
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_tick_fops, mt6382_get_tick, mt6382_set_tick, "%llu\n");

static int mt6382_get_sample(void *data, u64 *val)
{
	*val = ((struct mt6382 *)data)->chip_cfg.sample_sel;
	return 0;
}

static int mt6382_set_sample(void *data, u64 val)
{
	struct mt6382 *m = data;

	return mt6382_set_param(m, &m->chip_cfg.sample_sel, val, 0, 1);
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_sample_fops, mt6382_get_sample, mt6382_set_sample, "%llu\n");

static int mt6382_get_cs_time(void *data, u64 *val)
{
	*val = ((struct mt6382 *)data)->cs_time_ns;
	return 0;
}

static int mt6382_set_cs_time(void *data, u64 val)
{
	struct mt6382 *m = data;

	return mt6382_set_param(m, &m->cs_time_ns, val, 0, 10000);
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_cs_time_fops, mt6382_get_cs_time, mt6382_set_cs_time, "%llu\n");

static int mt6382_get_mode(void *data, u64 *val)
{
	*val = ((struct mt6382 *)data)->spi->mode & SPI_MODE_X_MASK;
	return 0;
}

static int mt6382_set_mode(void *data, u64 val)
{
	struct mt6382 *m = data;
	int ret;

	if (val > 3)
		return -EINVAL;
	mutex_lock(&m->lock);
	m->spi->mode = (m->spi->mode & ~SPI_MODE_X_MASK) | val;
	ret = mt6382_apply_spi_settings(m);
	mutex_unlock(&m->lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_mode_fops, mt6382_get_mode, mt6382_set_mode, "%llu\n");

static int mt6382_get_lsb(void *data, u64 *val)
{
	*val = !!(((struct mt6382 *)data)->spi->mode & SPI_LSB_FIRST);
	return 0;
}

static int mt6382_set_lsb(void *data, u64 val)
{
	struct mt6382 *m = data;
	int ret;

	if (val > 1)
		return -EINVAL;
	mutex_lock(&m->lock);
	if (val)
		m->spi->mode |= SPI_LSB_FIRST;
	else
		m->spi->mode &= ~SPI_LSB_FIRST;
	ret = mt6382_apply_spi_settings(m);
	mutex_unlock(&m->lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_lsb_fops, mt6382_get_lsb, mt6382_set_lsb, "%llu\n");

/* retry: chip ID check again, read-only (writing any value triggers it) */
static int mt6382_set_retry(void *data, u64 val)
{
	struct mt6382 *m = data;

	mt6382_connect(m, false);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_retry_fops, NULL, mt6382_set_retry, "%llu\n");

/* ct / ws / init: state-changing actions, allow_writes only */
static int mt6382_set_ct(void *data, u64 val)
{
	struct mt6382 *m = data;
	int ret;

	if (!READ_ONCE(allow_writes))
		return -EPERM;
	mutex_lock(&m->lock);
	ret = mt6382_config_type(m);
	dev_info(m->dev, "debugfs: CT: %d\n", ret);
	mt6382_log_status_locked(m, "debugfs: after CT");
	mutex_unlock(&m->lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_ct_fops, NULL, mt6382_set_ct, "%llu\n");

static int mt6382_set_ws(void *data, u64 val)
{
	struct mt6382 *m = data;
	int ret;

	if (!READ_ONCE(allow_writes))
		return -EPERM;
	mutex_lock(&m->lock);
	ret = mt6382_clear_status(m, 0);
	dev_info(m->dev, "debugfs: WS 0xff: %d\n", ret);
	mt6382_log_status_locked(m, "debugfs: after WS");
	mutex_unlock(&m->lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_ws_fops, NULL, mt6382_set_ws, "%llu\n");

static int mt6382_set_init(void *data, u64 val)
{
	struct mt6382 *m = data;
	int ret;

	if (!READ_ONCE(allow_writes))
		return -EPERM;
	mutex_lock(&m->lock);
	ret = mt6382_vendor_init_locked(m);
	mutex_unlock(&m->lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_init_fops, NULL, mt6382_set_init, "%llu\n");

/* RESETB (GPIO32) is requested at its first use only: the takeover leaves the pin alone */
static int mt6382_get_reset_gpio(struct mt6382 *m)
{
	struct gpio_desc *g;

	if (m->reset_gpio_tried)
		return 0;
	m->reset_gpio_tried = true;
	/* "as is": requesting switches the pin to GPIO mode (vendor pinmux 0x2000: mode 0) */
	g = devm_gpiod_get_optional(m->dev, "reset", GPIOD_ASIS);
	if (IS_ERR(g))
		return dev_err_probe(m->dev, PTR_ERR(g), "reset gpio\n");
	m->reset_gpio = g;
	return 0;
}

/*
 * Fault injection for the recovery (allow_writes only): writing 1 pulses
 * RESETB, the bridge loses its whole state like after a supply dip.
 */
static int mt6382_set_inject(void *data, u64 val)
{
	struct mt6382 *m = data;
	int ret;

	if (!READ_ONCE(allow_writes))
		return -EPERM;
	if (val != 1)
		return -EINVAL;
	ret = mt6382_get_reset_gpio(m);
	if (ret)
		return ret;
	if (!m->reset_gpio)
		return -ENODEV;
	ret = gpiod_direction_output(m->reset_gpio, 1);
	if (ret)
		return ret;
	usleep_range(100, 200);
	gpiod_set_value_cansleep(m->reset_gpio, 0);
	dev_warn(m->dev, "debugfs: RESETB pulsed (fault injection)\n");
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6382_inject_fops, NULL, mt6382_set_inject, "%llu\n");

static void mt6382_debugfs_init(struct mt6382 *m)
{
	struct dentry *d = debugfs_create_dir("mt6382", NULL);

	m->debugfs = d;
	debugfs_create_file("status", 0444, d, m, &mt6382_status_fops);
	debugfs_create_file("regs", 0444, d, m, &mt6382_regs_fops);
	debugfs_create_file("dump", 0400, d, m, &mt6382_dump_fops);
	debugfs_create_file("rs", 0444, d, m, &mt6382_rs_fops);
	debugfs_create_x32("reg_addr", 0644, d, &m->dbg_addr);
	debugfs_create_file("reg", 0444, d, m, &mt6382_reg_fops);
	debugfs_create_file_unsafe("spi_tx_hz", 0644, d, m, &mt6382_tx_hz_fops);
	debugfs_create_file_unsafe("spi_rx_hz", 0644, d, m, &mt6382_rx_hz_fops);
	debugfs_create_file_unsafe("spi_mode", 0644, d, m, &mt6382_mode_fops);
	debugfs_create_file_unsafe("lsb_first", 0644, d, m, &mt6382_lsb_fops);
	debugfs_create_file_unsafe("cs_time_ns", 0644, d, m, &mt6382_cs_time_fops);
	debugfs_create_file_unsafe("retry", 0200, d, m, &mt6382_retry_fops);
	if (m->mtk_controller) {
		debugfs_create_file_unsafe("tick_delay", 0644, d, m, &mt6382_tick_fops);
		debugfs_create_file_unsafe("sample_sel", 0644, d, m, &mt6382_sample_fops);
	}
	debugfs_create_file_unsafe("ct", 0200, d, m, &mt6382_ct_fops);
	debugfs_create_file_unsafe("ws", 0200, d, m, &mt6382_ws_fops);
	debugfs_create_file_unsafe("init", 0200, d, m, &mt6382_init_fops);
	debugfs_create_file_unsafe("inject", 0200, d, m, &mt6382_inject_fops);
}

/* ---------------------------------------------------------------------- DRM */

#define MT6382_TX_INTSTA		0x2100c
#define MT6382_TX_RD_RDY		BIT(0)
#define MT6382_TX_CMD_DONE		BIT(1)
#define MT6382_TX_BUSY			BIT(31)
#define MT6382_TX_CMDQ_CON		0x21060
#define MT6382_TX_CMDQ_SIZE_SEL		BIT(15)
#define MT6382_TX_RX_DATA0		0x21074
#define MT6382_TX_RACK			0x21084
#define MT6382_TX_RACK_ACK		BIT(0)
#define MT6382_TX_CMDQ			0x21d00
#define MT6382_TX_CMDQ_BTA		BIT(2)		/* config byte: bus turn-around */
#define MT6382_TX_CMDQ_WORDS		32
#define MT6382_RX_IPI_MODE		BIT(0)

/*
 * Host-side timing of the lisbon link. lk drives the SoC DSI at 2.3 Gbit/s per lane (PCW
 * 0x58762762), RGB888 on 4 lanes, i.e. a pixel clock of 2300 * 4 / 24 MHz; the vertical timing
 * equals the panel's, the line time of 3288 ns gives htotal 1260. The DSI driver takes the exact
 * porch and D-PHY registers from the running link ("mediatek,inherit-boot-state"), these numbers
 * only fix size, rate and refresh.
 */
#define MT6382_HOST_CLOCK_KHZ		383333
#define MT6382_HOST_HSYNC		2
#define MT6382_HOST_HBP			30
#define MT6382_HOST_HFP			148

/*
 * Power-down ("power_down", default on): display off (DPMS off, system suspend) switches bridge and
 * panel off completely, as the vendor driver does on every display suspend:
 *  - disable: backlight off, touch to deep sleep (panel follower), TX stop and command mode, panel
 *    display off and sleep in through the TX command queue, panel bias off
 *  - after the host has stopped its link (hw_done of the commit, the CRTC is disabled after the
 *    bridge chain): the vendor bdg_common_deinit sequence (TX lanes to ULPS, analog macros, PLL,
 *    MTCMOS and LDOs off) and the 26 MHz reference clock is released (XO_EXTBUF3 of the PMIC); the
 *    NFC output stays enabled and from then on the reference follows the NFC clock request
 * Display on brings both up again with the vendor sequence: reference clock, host LP-11 (CRTC
 * enable) -> bridge power, TX/DSC/RDMA/MUTEX/MIPI-TX, RX PHY and MAC -> RX stop state -> panel
 * power and init through the TX command queue -> check of the panel power mode -> TX video -> host
 * video with deskew (mtk_dsi enable). The first enable after the takeover always keeps lk's state.
 * With power_down off, display off is the backlight only and bridge and panel keep running.
 *
 * Like the vendor bdg_common_init, the bring-up starts with a reset pulse on RESETB (GPIO32: high,
 * 10 us low, high), then the SPI slave set-up (spislv_init: CT, SPISLV_CTRL, DRV_CFG0) and the NFC
 * clock buffer (0xa0 = 0x02, NFC output as last requested). The vendor power-off leaves the PHY
 * LDOs in low-power mode (set_LDO_off: PHYLDO1_LP_EN = 1, PHYLDO2_EN = 0) and set_LDO_on polls
 * LDO_STATUS & 0x300 before it undoes that; only the reset brings LDO_CTRL1 back to its default.
 * Without the pulse the poll times out (0x000ac reads 0xf24a, bit 8 missing).
 */
static bool power_down = true;
module_param(power_down, bool, 0644);
MODULE_PARM_DESC(power_down,
		 "Display off switches panel and bridge off and releases the bridge reference clock (default: on; off: backlight only)");

static bool reinit_reset = true;
module_param(reinit_reset, bool, 0644);
MODULE_PARM_DESC(reinit_reset,
		 "Re-initialisation starts with a RESETB pulse and the SPI slave set-up, as the vendor bdg_common_init (default: on)");

static bool reinit_ldo_kick = true;
module_param(reinit_ldo_kick, bool, 0644);
MODULE_PARM_DESC(reinit_ldo_kick,
		 "Diagnostic: if LDO_STATUS stays without 0x300, clear PHYLDO1_LP_EN and poll again (the vendor driver clears it right after the poll; default: on)");

static uint reinit_retries = 1;
module_param(reinit_retries, uint, 0644);
MODULE_PARM_DESC(reinit_retries,
		 "Further complete attempts (power-off, reset, bring-up) if the bring-up fails or the panel does not report a running display (default: 1)");

/*
 * Recovery ("recover", default on, independent of allow_writes): a modeset
 * that keeps the CRTC active is a reset of the display path (requested by the
 * bridge monitor below or by the CRTC when its output link stalls). Then the
 * disable/enable pair switches bridge and panel off and brings them up again
 * as after a power-down, also with power_down off. The monitor checks the
 * running bridge every recover_check_ms, read-only: SPI answer with the chip
 * ID, TX started in video mode, RX in IPI mode. A bridge that lost its state
 * (reset, supply dip) fails the check and the path is reset, at most
 * recover_max times in a row without a good check.
 */
static bool recover = true;
module_param(recover, bool, 0644);
MODULE_PARM_DESC(recover,
		 "Re-initialise bridge and panel when the display path is reset or the bridge monitor finds the bridge broken (default: on)");

static uint recover_check_ms = 2000;
module_param(recover_check_ms, uint, 0644);
MODULE_PARM_DESC(recover_check_ms, "Bridge monitor period while the display is on (ms), 0 = off (default: 2000)");

static uint recover_max = 3;
module_param(recover_max, uint, 0644);
MODULE_PARM_DESC(recover_max, "Path resets in a row without a good check before the monitor gives up (default: 3)");

enum mt6382_seq_type {
	MT6382_SEQ_W,
	MT6382_SEQ_M,
	MT6382_SEQ_DELAY,
	MT6382_SEQ_POLL,
	MT6382_SEQ_EFUSE,
};

struct mt6382_seq_op {
	u8 op;
	u8 stable;		/* POLL: matches in a row */
	u16 delay_us;		/* DELAY, POLL interval */
	u16 tries;		/* POLL */
	u32 addr;
	u32 mask;
	u32 val;
};

#define SEQ_W(a, v)	{ .op = MT6382_SEQ_W, .addr = (a), .mask = 0xffffffff, .val = (v) }
#define SEQ_M(a, m, v)	{ .op = MT6382_SEQ_M, .addr = (a), .mask = (m), .val = (v) }
#define SEQ_DELAY(us)	{ .op = MT6382_SEQ_DELAY, .delay_us = (us) }
#define SEQ_POLL(a, m, v, t, d, s) \
	{ .op = MT6382_SEQ_POLL, .addr = (a), .mask = (m), .val = (v), \
	  .tries = (t), .delay_us = (d), .stable = (s) }
#define SEQ_EFUSE()	{ .op = MT6382_SEQ_EFUSE }

#include "mediatek-mt6382-seq.h"

/* eFuse of the LDO trim (set_LDO_on) */
#define MT6382_EFUSE_STATUS		0x09128
#define MT6382_EFUSE_TRIM1		0x098e0
#define MT6382_EFUSE_TRIM2		0x098e4
#define MT6382_LDO_CTRL0		0x000a4
#define MT6382_LDO_TRIM_BY_EFUSE	BIT(30)
#define MT6382_LDO_CTRL1		0x000a8
#define MT6382_PHYLDO1_LP_EN		BIT(29)
#define MT6382_LDO_READY		0x300	/* LDO_STATUS bits set_LDO_on waits for */
#define MT6382_TX_INTSTA_ULPS_POLL	0x2100c	/* power-off: timeout only warns, like the vendor */
#define MT6382_POLL_MAX_MS		2000	/* time cap of one poll step */

/*
 * Diagnostics of the last re-initialisation (debugfs mt6382/reinit_trace):
 * every sequence step with the value read and written, and snapshots of the
 * SYSREG block (0x00-0xac: power, reset, clock buffer, LDOs) plus RESETB.
 */
#define MT6382_TRACE_OPS		1024
#define MT6382_TRACE_SNAPS		10
#define MT6382_SNAP_REGS		(0xac / 4 + 1)

struct mt6382_trace_op {
	const char *seq;
	u16 idx;
	u8 op;
	s16 ret;
	u32 addr;
	u32 rd;		/* value read (M, POLL: last value) */
	u32 wr;		/* value written (W, M), tries used (POLL), us (DELAY) */
};

struct mt6382_trace_snap {
	const char *label;
	int resetb;	/* raw level of RESETB, -1: not requested */
	int ret;
	u32 val[MT6382_SNAP_REGS];
};

struct mt6382_trace {
	unsigned int run;
	unsigned int n_ops, lost_ops, n_snaps;
	int result;
	struct mt6382_trace_op ops[MT6382_TRACE_OPS];
	struct mt6382_trace_snap snaps[MT6382_TRACE_SNAPS];
};

static void mt6382_trace_op(struct mt6382 *m, const char *seq, unsigned int idx,
			    const struct mt6382_seq_op *o, u32 rd, u32 wr, int ret)
{
	struct mt6382_trace *t = m->trace;
	struct mt6382_trace_op *e;

	if (!t)
		return;
	if (t->n_ops >= MT6382_TRACE_OPS) {
		t->lost_ops++;
		return;
	}
	e = &t->ops[t->n_ops++];
	e->seq = seq;
	e->idx = idx;
	e->op = o->op;
	e->ret = ret;
	e->addr = o->addr;
	e->rd = rd;
	e->wr = wr;
}

/* SYSREG snapshot into the trace and the key registers into the log */
static void mt6382_snapshot(struct mt6382 *m, const char *label)
{
	struct mt6382_trace *t = m->trace;
	struct mt6382_trace_snap tmp, *sn = &tmp;
	unsigned int i;
	int ret = 0;

	if (t && t->n_snaps < MT6382_TRACE_SNAPS)
		sn = &t->snaps[t->n_snaps++];
	memset(sn, 0, sizeof(*sn));
	sn->label = label;
	sn->resetb = m->reset_gpio ? gpiod_get_raw_value_cansleep(m->reset_gpio) : -1;

	mutex_lock(&m->lock);
	for (i = 0; i < MT6382_SNAP_REGS && !ret; i++)
		ret = mt6382_read32_locked(m, 4 * i, &sn->val[i]);
	mutex_unlock(&m->lock);
	sn->ret = ret;

	dev_info(m->dev,
		 "reinit [%s]: %s PWR 0x%08x RST 0x%08x CKBUF 0x%02x LDO0 0x%08x LDO1 0x%08x LDO_STATUS 0x%04x RESETB %d\n",
		 label, ret ? "READ ERROR," : "", sn->val[0x08 / 4], sn->val[0x10 / 4],
		 sn->val[0xa0 / 4], sn->val[0xa4 / 4], sn->val[0xa8 / 4], sn->val[0xac / 4],
		 sn->resetb);
}

static int mt6382_trace_show(struct seq_file *sf, void *data)
{
	static const char * const opn[] = { "W", "M", "DELAY", "POLL", "EFUSE" };
	struct mt6382 *m = sf->private;
	struct mt6382_trace *t = m->trace;
	unsigned int i, j;

	if (!t || !t->run) {
		seq_puts(sf, "no re-initialisation yet\n");
		return 0;
	}
	seq_printf(sf, "run %u result %d, %u steps (%u not recorded), %u snapshots\n",
		   t->run, t->result, t->n_ops, t->lost_ops, t->n_snaps);
	for (i = 0; i < t->n_snaps; i++) {
		const struct mt6382_trace_snap *sn = &t->snaps[i];

		seq_printf(sf, "snapshot %u [%s] RESETB %d read %d\n", i, sn->label, sn->resetb, sn->ret);
		for (j = 0; j < MT6382_SNAP_REGS; j++)
			seq_printf(sf, "%s0x%03x:%08x%s", j % 4 ? " " : "  ", 4 * j, sn->val[j],
				   j % 4 == 3 || j == MT6382_SNAP_REGS - 1 ? "\n" : "");
	}
	seq_puts(sf, "seq idx op addr read written|tries|us ret\n");
	for (i = 0; i < t->n_ops; i++) {
		const struct mt6382_trace_op *e = &t->ops[i];

		seq_printf(sf, "%s %u %s 0x%05x 0x%08x 0x%08x %d\n", e->seq, e->idx,
			   e->op < ARRAY_SIZE(opn) ? opn[e->op] : "?", e->addr, e->rd, e->wr, e->ret);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6382_trace);

/* m->lock held */
static int mt6382_seq_efuse_locked(struct mt6382 *m)
{
	u32 st, t1, t2, v;
	int ret;

	ret = mt6382_read32_locked(m, MT6382_EFUSE_STATUS, &st);
	if (ret || !(st & 0x7fffff))
		return ret;
	ret = mt6382_read32_locked(m, MT6382_EFUSE_TRIM1, &t1);
	if (!ret)
		ret = mt6382_read32_locked(m, MT6382_EFUSE_TRIM2, &t2);
	if (ret)
		return ret;
	/* the vendor driver tests TRIM1 and TRIM2 (TRIM3 is read but its test repeats TRIM2) */
	if (!(t1 & 0x3f) && !(t2 & 0xf))
		return 0;
	ret = mt6382_read32_locked(m, MT6382_LDO_CTRL0, &v);
	if (!ret)
		ret = mt6382_write32_locked(m, MT6382_LDO_CTRL0, v | MT6382_LDO_TRIM_BY_EFUSE);
	dev_info(m->dev, "reinit: LDO trim by eFuse (0x%06x, %02x %x)\n", st & 0x7fffff,
		 t1 & 0x3f, t2 & 0xf);
	return ret;
}

/*
 * Diagnostic for a missing LDO ready: clear PHYLDO1_LP_EN, which the vendor power-off set and
 * set_LDO_on clears only after the poll, and poll again. Without a reset this is the only bit of
 * LDO_CTRL1 that differs from lk's running state besides PHYLDO2_EN. m->lock held.
 */
static int mt6382_ldo_kick_locked(struct mt6382 *m, const struct mt6382_seq_op *o, u32 *v)
{
	u32 c0 = 0, c1 = 0;
	unsigned int t;
	int ret;

	ret = mt6382_read32_locked(m, MT6382_LDO_CTRL0, &c0);
	if (!ret)
		ret = mt6382_read32_locked(m, MT6382_LDO_CTRL1, &c1);
	if (ret)
		return ret;
	dev_warn(m->dev,
		 "reinit: LDO_STATUS 0x%04x without 0x300 (LDO_CTRL0 0x%08x LDO_CTRL1 0x%08x); diagnostic: PHYLDO1_LP_EN = 0, poll again\n",
		 *v, c0, c1);
	ret = mt6382_write32_locked(m, MT6382_LDO_CTRL1, c1 & ~MT6382_PHYLDO1_LP_EN);
	for (t = 0; t < o->tries && !ret; t++) {
		ret = mt6382_read32_locked(m, o->addr, v);
		if (ret || (*v & o->mask) == o->val)
			break;
		fsleep(o->delay_us);
	}
	if (ret)
		return ret;
	if ((*v & o->mask) != o->val) {
		dev_warn(m->dev, "reinit: LDO_STATUS 0x%04x after PHYLDO1_LP_EN = 0: still not ready\n", *v);
		return -ETIMEDOUT;
	}
	dev_warn(m->dev, "reinit: LDO_STATUS 0x%04x ready after PHYLDO1_LP_EN = 0 (%u polls); sequence continues (deviation from the vendor sequence)\n",
		 *v, t + 1);
	return 0;
}

static int mt6382_seq_run(struct mt6382 *m, const struct mt6382_seq_op *ops,
			  unsigned int n, const char *name)
{
	unsigned int i, t, hit = 0;
	u32 v = 0, wr = 0;
	ktime_t end;
	int ret = 0;

	mutex_lock(&m->lock);
	for (i = 0; i < n && !ret; i++) {
		const struct mt6382_seq_op *o = &ops[i];

		v = 0;
		wr = 0;
		switch (o->op) {
		case MT6382_SEQ_W:
			wr = o->val;
			ret = mt6382_write32_locked(m, o->addr, o->val);
			break;
		case MT6382_SEQ_M:
			ret = mt6382_read32_locked(m, o->addr, &v);
			wr = (v & ~o->mask) | o->val;
			if (!ret)
				ret = mt6382_write32_locked(m, o->addr, wr);
			break;
		case MT6382_SEQ_DELAY:
			wr = o->delay_us;
			fsleep(o->delay_us);
			break;
		case MT6382_SEQ_POLL:
			/*
			 * The tries count like in the vendor driver; the time
			 * cap only matters for a bridge that answers with
			 * garbage, where every read takes its full time.
			 */
			end = ktime_add_ms(ktime_get(), MT6382_POLL_MAX_MS);
			for (t = 0, hit = 0; t < o->tries; t++) {
				ret = mt6382_read32_locked(m, o->addr, &v);
				if (ret)
					break;
				if ((v & o->mask) == o->val && ++hit >= o->stable)
					break;
				if (ktime_after(ktime_get(), end))
					break;
				fsleep(o->delay_us);
			}
			wr = t;
			if (!ret && hit < o->stable) {
				dev_warn(m->dev, "seq %s: 0x%05x = 0x%08x, waited for 0x%08x/0x%08x\n",
					 name, o->addr, v, o->val, o->mask);
				if (o->addr == MT6382_REG_LDO_STATUS && READ_ONCE(reinit_ldo_kick))
					ret = mt6382_ldo_kick_locked(m, o, &v);
				else if (o->addr != MT6382_TX_INTSTA_ULPS_POLL)
					ret = -ETIMEDOUT;
			}
			break;
		case MT6382_SEQ_EFUSE:
			ret = mt6382_seq_efuse_locked(m);
			break;
		}
		mt6382_trace_op(m, name, i, o, v, wr, ret);
	}
	mutex_unlock(&m->lock);

	if (ret)
		dev_err(m->dev, "seq %s: step %u of %u failed: %d\n", name, i, n, ret);
	else
		dev_dbg(m->dev, "seq %s: %u steps\n", name, n);
	return ret;
}

#define MT6382_SEQ(m, s)	mt6382_seq_run(m, mt6382_seq_##s, ARRAY_SIZE(mt6382_seq_##s), #s)

static inline struct mt6382 *bridge_to_mt6382(struct drm_bridge *b)
{
	return container_of(b, struct mt6382, bridge);
}

static inline struct mt6382 *panel_host_to_mt6382(struct mipi_dsi_host *h)
{
	return container_of(h, struct mt6382, panel_host);
}

static int mt6382_read32(struct mt6382 *m, u32 addr, u32 *val)
{
	int ret;

	mutex_lock(&m->lock);
	ret = mt6382_read32_locked(m, addr, val);
	mutex_unlock(&m->lock);
	return ret;
}

/* the bridge answers over SPI with its chip ID (it may have lost its SPI set-up) */
static bool mt6382_answers(struct mt6382 *m)
{
	int ret;

	mutex_lock(&m->lock);
	ret = mt6382_read_chip_id_locked(m);
	mutex_unlock(&m->lock);
	return !ret;
}

/*
 * 26 MHz reference clock (XO_EXTBUF3 of the PMIC on lisbon), held while the
 * bridge is powered.
 */
/* vendor: 2 ms between switching the clock buffer on and the first bridge access */
#define MT6382_XO_SETTLE_US		2000

static void mt6382_xo_hold(struct mt6382 *m, bool *held, bool on)
{
	int ret;

	if (!m->xo || *held == on)
		return;
	if (on) {
		ret = clk_prepare_enable(m->xo);
		if (ret) {
			dev_err(m->dev, "reference clock on: %d\n", ret);
			return;
		}
	} else {
		clk_disable_unprepare(m->xo);
	}
	*held = on;
}

/* TX interrupt status: writing 0 clears a flag, writing 1 leaves it; m->lock held */
static int mt6382_tx_clear_locked(struct mt6382 *m, u32 mask)
{
	return mt6382_write32_locked(m, MT6382_TX_INTSTA, ~mask & 0xffff);
}

static int mt6382_tx_poll_locked(struct mt6382 *m, u32 mask, u32 *sta, unsigned int timeout_us)
{
	ktime_t end = ktime_add_us(ktime_get(), timeout_us);
	int ret;

	for (;;) {
		ret = mt6382_read32_locked(m, MT6382_TX_INTSTA, sta);
		if (ret)
			return ret;
		if (*sta & mask)
			return 0;
		if (ktime_after(ktime_get(), end))
			return -ETIMEDOUT;
		usleep_range(50, 100);
	}
}

/* one short packet through the TX command queue, TX in command mode; m->lock held */
static int mt6382_tx_short_locked(struct mt6382 *m, u8 config, u8 type, u8 d0, u8 d1, u32 wait)
{
	u32 sta;
	int ret;

	ret = mt6382_tx_clear_locked(m, MT6382_TX_RD_RDY | MT6382_TX_CMD_DONE);
	if (!ret)
		ret = mt6382_write32_locked(m, MT6382_TX_CMDQ,
					    config | type << 8 | d0 << 16 | (u32)d1 << 24);
	if (!ret)
		ret = mt6382_write32_locked(m, MT6382_TX_CMDQ_CON, 1);
	if (!ret)
		ret = mt6382_write32_locked(m, MT6382_REG_DSI_TX_START, 0);
	if (!ret)
		ret = mt6382_write32_locked(m, MT6382_REG_DSI_TX_START, 1);
	if (!ret)
		ret = mt6382_tx_poll_locked(m, wait, &sta, 20000);
	return ret;
}

/* DCS read of one byte from the panel, TX in command mode; m->lock held */
static int mt6382_tx_dcs_read_locked(struct mt6382 *m, u8 cmd, u8 *val)
{
	u32 data = 0, sta;
	int ret, ack;

	ret = mt6382_tx_short_locked(m, 0, MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE, 1, 0,
				     MT6382_TX_CMD_DONE);
	if (ret)
		return ret;
	ret = mt6382_tx_short_locked(m, MT6382_TX_CMDQ_BTA, MIPI_DSI_DCS_READ, cmd, 0,
				     MT6382_TX_RD_RDY);
	if (ret)
		return ret;
	ret = mt6382_read32_locked(m, MT6382_TX_RX_DATA0, &data);
	/* acknowledge the read data, then the command completes */
	ack = mt6382_write32_locked(m, MT6382_TX_RACK, MT6382_TX_RACK_ACK);
	if (!ack)
		ack = mt6382_tx_poll_locked(m, MT6382_TX_CMD_DONE, &sta, 20000);
	mt6382_tx_clear_locked(m, MT6382_TX_RD_RDY | MT6382_TX_CMD_DONE);
	if (ret)
		return ret;
	if (ack)
		return ack;
	switch (data & 0xff) {
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
		*val = (data >> 8) & 0xff;
		return 0;
	default:
		dev_dbg(m->dev, "DCS 0x%02x answered with 0x%08x\n", cmd, data);
		return -EIO;
	}
}

/*
 * After the panel init, before the TX switches to video: a panel that took
 * the init reports booster on, sleep out, normal mode and display on in its
 * power mode. The TX is in command mode, so the read disturbs nothing.
 */
#define MT6382_PANEL_POWER_MODE		0x9c
#define MT6382_PANEL_READ_TRIES		3

static int mt6382_panel_check_power_mode(struct mt6382 *m)
{
	unsigned int i;
	u8 pm = 0;
	int ret;

	mutex_lock(&m->lock);
	for (i = 0; i < MT6382_PANEL_READ_TRIES; i++) {
		ret = mt6382_tx_dcs_read_locked(m, MIPI_DCS_GET_POWER_MODE, &pm);
		if (!ret)
			break;
	}
	mutex_unlock(&m->lock);

	if (ret) {
		dev_warn(m->dev, "enable: panel power mode not readable: %d\n", ret);
		return ret;
	}
	if (pm != MT6382_PANEL_POWER_MODE) {
		dev_warn(m->dev, "enable: panel power mode 0x%02x, expected 0x%02x\n",
			 pm, MT6382_PANEL_POWER_MODE);
		return -EBADMSG;
	}
	dev_dbg(m->dev, "enable: panel power mode 0x%02x\n", pm);
	return 0;
}

/* TX command queue writes, only while the TX is in command mode */
static int mt6382_tx_write32(struct mt6382 *m, u32 addr, u32 val)
{
	int ret;

	if (!m->tx_writes)
		return -EPERM;
	mutex_lock(&m->lock);
	m->scoped_write = true;
	ret = mt6382_write32_locked(m, addr, val);
	m->scoped_write = false;
	mutex_unlock(&m->lock);
	return ret;
}

static bool mt6382_tx_video_running(struct mt6382 *m)
{
	u32 start, mode, rx;

	if (mt6382_read32(m, MT6382_REG_DSI_TX_START, &start) ||
	    mt6382_read32(m, MT6382_REG_DSI_TX_MODE, &mode) ||
	    mt6382_read32(m, MT6382_REG_RX_MODE, &rx))
		return false;
	return (start & 1) && (mode & 3) && (rx & MT6382_RX_IPI_MODE);
}

/* panel DSI host: one packet through the TX command queue (format of mtk_dsi_cmdq) */
static ssize_t mt6382_panel_host_transfer(struct mipi_dsi_host *host,
					  const struct mipi_dsi_msg *msg)
{
	struct mt6382 *m = panel_host_to_mt6382(host);
	struct mipi_dsi_packet pkt;
	u32 words[MT6382_TX_CMDQ_WORDS] = { };
	unsigned int i, n;
	u32 sta, mode;
	int ret, t;

	if (msg->rx_len)
		return -EOPNOTSUPP;
	if (m->bridge_lost)
		return -ENODEV;
	ret = mipi_dsi_create_packet(&pkt, msg);
	if (ret)
		return ret;
	if (pkt.payload_length > (MT6382_TX_CMDQ_WORDS - 1) * 4)
		return -EINVAL;

	/* the TX accepts queued commands only in command mode */
	ret = mt6382_read32(m, MT6382_REG_DSI_TX_MODE, &mode);
	if (ret)
		return ret;
	if (mode & 3) {
		dev_warn_ratelimited(m->dev, "panel command 0x%02x refused: TX in video mode\n",
				     pkt.header[0]);
		return -EBUSY;
	}

	if (mipi_dsi_packet_format_is_long(msg->type)) {
		words[0] = 2 | pkt.header[0] << 8 | pkt.header[1] << 16 | pkt.header[2] << 24;
		for (i = 0; i < pkt.payload_length; i++)
			words[1 + i / 4] |= (u32)pkt.payload[i] << (8 * (i % 4));
		n = 1 + DIV_ROUND_UP(pkt.payload_length, 4);
	} else {
		words[0] = pkt.header[0] << 8 | pkt.header[1] << 16 | pkt.header[2] << 24;
		n = 1;
	}

	for (i = 0; i < n && !ret; i++)
		ret = mt6382_tx_write32(m, MT6382_TX_CMDQ + 4 * i, words[i]);
	if (!ret)
		ret = mt6382_tx_write32(m, MT6382_TX_CMDQ_CON,
					n > 1 ? MT6382_TX_CMDQ_SIZE_SEL | n : 1);
	if (!ret)
		ret = mt6382_tx_write32(m, MT6382_REG_DSI_TX_START, 0);
	if (!ret)
		ret = mt6382_tx_write32(m, MT6382_REG_DSI_TX_START, 1);
	if (ret)
		return ret;

	for (t = 0; t < 100; t++) {
		ret = mt6382_read32(m, MT6382_TX_INTSTA, &sta);
		if (ret)
			return ret;
		if (sta & MT6382_TX_CMD_DONE)
			break;
		usleep_range(500, 1000);
	}
	/* vendor: write 0 to clear CMD_DONE */
	mt6382_tx_write32(m, MT6382_TX_INTSTA, ~MT6382_TX_CMD_DONE & 0xffff);
	if (!(sta & MT6382_TX_CMD_DONE))
		return -ETIMEDOUT;
	return pkt.payload_length;
}

static int mt6382_panel_host_attach(struct mipi_dsi_host *host,
				    struct mipi_dsi_device *dsi)
{
	struct mt6382 *m = panel_host_to_mt6382(host);

	if (dsi->lanes != 4 || dsi->format != MIPI_DSI_FMT_RGB888)
		dev_warn(m->dev, "panel: %u lanes, format %d (expected 4, RGB888)\n",
			 dsi->lanes, dsi->format);
	m->panel_dsi = dsi;
	dev_info(m->dev, "panel %s attached (DSC %s)\n", dev_name(&dsi->dev),
		 dsi->dsc ? "yes" : "no");
	return 0;
}

static int mt6382_panel_host_detach(struct mipi_dsi_host *host,
				    struct mipi_dsi_device *dsi)
{
	struct mt6382 *m = panel_host_to_mt6382(host);

	m->panel_dsi = NULL;
	return 0;
}

static const struct mipi_dsi_host_ops mt6382_panel_host_ops = {
	.attach = mt6382_panel_host_attach,
	.detach = mt6382_panel_host_detach,
	.transfer = mt6382_panel_host_transfer,
};

static int mt6382_bridge_attach(struct drm_bridge *bridge,
				struct drm_encoder *encoder,
				enum drm_bridge_attach_flags flags)
{
	struct mt6382 *m = bridge_to_mt6382(bridge);

	if (!(flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR))
		return -EINVAL;
	if (!m->panel)
		return -EPROBE_DEFER;
	return 0;
}

static int mt6382_bridge_get_modes(struct drm_bridge *bridge,
				   struct drm_connector *connector)
{
	struct mt6382 *m = bridge_to_mt6382(bridge);

	return drm_panel_get_modes(m->panel, connector);
}

/* the panel mode in, the RX (SoC host) timing out */
static bool mt6382_bridge_mode_fixup(struct drm_bridge *bridge,
				     const struct drm_display_mode *mode,
				     struct drm_display_mode *adj)
{
	adj->clock = MT6382_HOST_CLOCK_KHZ;
	adj->hsync_start = mode->hdisplay + MT6382_HOST_HFP;
	adj->hsync_end = adj->hsync_start + MT6382_HOST_HSYNC;
	adj->htotal = adj->hsync_end + MT6382_HOST_HBP;
	/* vertical timing as the panel (TX and RX run line-locked) */
	return true;
}

static enum drm_mode_status
mt6382_bridge_mode_valid(struct drm_bridge *bridge,
			 const struct drm_display_info *info,
			 const struct drm_display_mode *mode)
{
	/* the RX side is set up for one picture size only */
	if (mode->hdisplay != 1080 || mode->vdisplay != 2460)
		return MODE_BAD;
	return MODE_OK;
}

/*
 * Prologue of the vendor bdg_common_init: reset pulse, spislv_init at low speed, NFC clock buffer.
 * The reference clock is on (pre_enable).
 */
static int mt6382_reinit_reset(struct mt6382 *m)
{
	int ret, dir;
	u32 id = 0;

	if (!READ_ONCE(reinit_reset)) {
		dev_info(m->dev, "reinit: no reset pulse (reinit_reset=0)\n");
		return 0;
	}
	ret = mt6382_get_reset_gpio(m);
	if (ret)
		return ret;
	if (!m->reset_gpio) {
		dev_warn(m->dev, "reinit: no reset-gpios in DT, bring-up without reset\n");
		return 0;
	}

	dir = gpiod_get_direction(m->reset_gpio);
	dev_info(m->dev, "reinit: RESETB before the pulse: %s, raw level %d (1 = released)\n",
		 dir == GPIO_LINE_DIRECTION_OUT ? "output" :
		 dir == GPIO_LINE_DIRECTION_IN ? "input" : "direction unknown",
		 gpiod_get_raw_value_cansleep(m->reset_gpio));

	/* bdg_tx_pull_6382_reset_pin: high, 10 us, low, 10 us, high (active low line) */
	ret = gpiod_direction_output(m->reset_gpio, 0);
	if (ret)
		return ret;
	udelay(10);
	gpiod_set_value_cansleep(m->reset_gpio, 1);
	udelay(10);
	gpiod_set_value_cansleep(m->reset_gpio, 0);
	/* the vendor goes straight on to spislv_init; 1 ms margin (assumption, no datasheet) */
	fsleep(1000);

	mutex_lock(&m->lock);
	ret = mt6382_vendor_init_locked(m);
	if (!ret)
		ret = mt6382_read_chip_id_locked(m);
	id = m->chip_id;
	/* the reset cleared the clock buffer: set the NFC output as requested now */
	if (!ret) {
		m->nfc_clk_on = m->nfc_clkreq && gpiod_get_value_cansleep(m->nfc_clkreq) > 0;
		ret = mt6382_write32_locked(m, MT6382_REG_CKBUF_CTRL, MT6382_CKBUF_INIT |
					    (m->nfc_clk_on ? MT6382_CKBUF_NFC_CK_OUT_EN : 0));
		m->ckbuf_known = !ret;
	}
	/* the display holds the reference clock again */
	m->nfc_out_open = false;
	mt6382_xo_hold(m, &m->xo_nfc, false);
	mutex_unlock(&m->lock);

	if (ret)
		dev_err(m->dev, "reinit: after the reset pulse: SPI slave set-up/chip id/NFC clock: %d (id 0x%08x, status 0x%02x)\n",
			ret, id, m->last_status);
	else
		dev_info(m->dev, "reinit: reset pulse, SPI slave set up, chip id 0x%08x, NFC clock %s\n",
			 id, m->nfc_clk_on ? "on" : "off");
	return ret;
}

/*
 * One complete bring-up. *panel_touched tells whether the panel was powered
 * (a retry switches it off first). A panel that does not report a running
 * display fails the attempt, except in the last one: then the TX starts all
 * the same, the read may be what failed.
 */
static int mt6382_reinit_once(struct mt6382 *m, bool *panel_touched, bool last)
{
	int ret;

	*panel_touched = false;
	mt6382_snapshot(m, "before power-off");
	/* host lanes are in LP-11 now: CRTC enable powered the SoC DSI on */
	if (m->powered_down)
		dev_dbg(m->dev, "enable: bridge was powered down\n");
	else if (!mt6382_answers(m))
		dev_warn(m->dev, "enable: bridge does not answer, power-off skipped, the reset follows\n");
	else if (MT6382_SEQ(m, power_off))
		dev_warn(m->dev, "enable: bridge power-off before the init incomplete\n");
	mutex_lock(&m->lock);
	m->powered_down = false;
	mutex_unlock(&m->lock);
	m->bridge_lost = false;
	mt6382_snapshot(m, "after power-off");
	ret = mt6382_reinit_reset(m);
	if (!ret) {
		mt6382_snapshot(m, "after reset");
		ret = MT6382_SEQ(m, power_on);
		mt6382_snapshot(m, "after power_on");
	}
	if (!ret)
		ret = MT6382_SEQ(m, config);
	if (!ret)
		ret = MT6382_SEQ(m, rx_mac);
	if (!ret)
		ret = MT6382_SEQ(m, stopstate);
	if (!ret) {
		*panel_touched = true;
		m->tx_writes = true;
		drm_panel_prepare(m->panel);
		m->tx_writes = false;
		if (!m->panel->prepared)
			ret = -EIO;
	}
	if (!ret) {
		ret = mt6382_panel_check_power_mode(m);
		if (ret && last) {
			dev_err(m->dev, "enable: panel state unconfirmed, starting the TX all the same\n");
			ret = 0;
		}
	}
	if (!ret)
		ret = MT6382_SEQ(m, tx_video);
	if (ret)
		mt6382_snapshot(m, "after the failure");
	return ret;
}

static void mt6382_reset_work(struct work_struct *work)
{
	struct mt6382 *m = container_of(work, struct mt6382, reset_work);
	struct drm_modeset_acquire_ctx ctx;
	int ret, idx;

	if (!drm_bridge_enter(&m->bridge, &idx))
		return;

	drm_modeset_acquire_init(&ctx, 0);
retry:
	ret = drm_bridge_helper_reset_crtc(&m->bridge, &ctx);
	if (ret == -EDEADLK) {
		drm_modeset_backoff(&ctx);
		goto retry;
	}
	drm_modeset_drop_locks(&ctx);
	drm_modeset_acquire_fini(&ctx);
	if (ret)
		dev_err(m->dev, "monitor: resetting the display path failed: %d\n", ret);

	drm_bridge_exit(idx);
}

static void mt6382_monitor_work(struct work_struct *work)
{
	struct mt6382 *m = container_of(to_delayed_work(work), struct mt6382, monitor_work);
	unsigned int period = READ_ONCE(recover_check_ms);
	unsigned int max = READ_ONCE(recover_max);
	const char *why = NULL;

	if (m->bridge_off)
		why = "bridge not initialised";
	else if (!mt6382_answers(m))
		why = "no answer over SPI";
	else if (!mt6382_tx_video_running(m))
		why = "TX or RX not in video mode";

	if (!why) {
		m->resets = 0;
		if (period)
			queue_delayed_work(system_freezable_wq, &m->monitor_work,
					   msecs_to_jiffies(period));
		return;
	}

	if (!READ_ONCE(recover))
		return;
	if (m->resets >= max) {
		dev_err(m->dev, "monitor: %s after %u path resets, giving up\n", why, m->resets);
		return;
	}
	m->resets++;
	dev_warn(m->dev, "monitor: %s, resetting the display path (%u of %u)\n",
		 why, m->resets, max);
	queue_work(system_freezable_wq, &m->reset_work);
}

static void mt6382_monitor_start(struct mt6382 *m)
{
	unsigned int period = READ_ONCE(recover_check_ms);

	if (READ_ONCE(recover) && period)
		queue_delayed_work(system_freezable_wq, &m->monitor_work,
				   msecs_to_jiffies(period));
}

static void mt6382_monitor_stop(struct mt6382 *m)
{
	cancel_delayed_work_sync(&m->monitor_work);
}

/*
 * Power-down after display off: the CRTC stops the host link after the bridge
 * chain is disabled, so wait for the commit to reach the hardware before the
 * RX side of the bridge loses its supplies.
 */
#define MT6382_OFF_WAIT_MS		1000

/*
 * Leave the NFC output enabled in the powered-down bridge, while the reference
 * clock still runs: the SPI slave does not work without it.
 */
static void mt6382_nfc_output_open_locked(struct mt6382 *m)
{
	int ret;

	if (!m->nfc_clkreq || m->bridge_lost)
		return;

	m->scoped_write = true;
	ret = mt6382_write32_locked(m, MT6382_REG_CKBUF_CTRL,
				    MT6382_CKBUF_INIT | MT6382_CKBUF_NFC_CK_OUT_EN);
	m->scoped_write = false;
	if (ret) {
		dev_warn(m->dev, "power-down: no NFC clock while the display is off: %d\n", ret);
		return;
	}
	m->nfc_out_open = true;
	mt6382_xo_hold(m, &m->xo_nfc, m->nfc_clk_on);
}

static void mt6382_power_off_work(struct work_struct *work)
{
	struct mt6382 *m = container_of(work, struct mt6382, power_off_work);
	struct drm_crtc_commit *commit = m->off_commit;
	ktime_t t0 = ktime_get();
	int ret = 0;

	m->off_commit = NULL;
	if (commit) {
		if (!wait_for_completion_timeout(&commit->hw_done,
						 msecs_to_jiffies(MT6382_OFF_WAIT_MS)))
			dev_warn(m->dev, "power-down: display off commit not done after %u ms\n",
				 MT6382_OFF_WAIT_MS);
		drm_crtc_commit_put(commit);
	}

	if (!m->bridge_off || m->powered_down)
		return;

	m->recovering = true;
	if (m->bridge_lost || !mt6382_answers(m))
		dev_warn(m->dev, "power-down: bridge does not answer, power-off skipped\n");
	else
		ret = MT6382_SEQ(m, power_off);
	m->recovering = false;
	mutex_lock(&m->lock);
	m->powered_down = true;
	mt6382_nfc_output_open_locked(m);
	mt6382_xo_hold(m, &m->xo_display, false);
	mutex_unlock(&m->lock);
	dev_info(m->dev, "power-down: bridge off%s, reference clock released (%lld us)\n",
		 ret ? " (sequence incomplete)" : "", ktime_us_delta(ktime_get(), t0));
}

static void mt6382_bridge_pre_enable(struct drm_bridge *bridge,
				     struct drm_atomic_commit *state)
{
	struct mt6382 *m = bridge_to_mt6382(bridge);

	/* a power-down still running from the last display off ends first */
	flush_work(&m->power_off_work);

	if (m->takeover_pending) {
		/*
		 * Takeover: lk left RX, DSC, TX and the panel running; the
		 * SoC host keeps its link (inherit-boot-state). Nothing to do.
		 */
		dev_info(m->dev, "enable: takeover, bridge left as lk set it up\n");
		return;
	}

	if (m->bridge_off) {
		unsigned int attempt, retries = READ_ONCE(reinit_retries);
		bool panel_touched = false;
		ktime_t t0 = ktime_get();
		int ret = -EINVAL;

		if (!m->xo_display) {
			mt6382_xo_hold(m, &m->xo_display, true);
			fsleep(MT6382_XO_SETTLE_US);
		}
		if (m->trace) {
			unsigned int run = m->trace->run + 1;

			memset(m->trace, 0, sizeof(*m->trace));
			m->trace->run = run;
		}
		m->recovering = true;
		for (attempt = 0; attempt <= retries; attempt++) {
			if (attempt) {
				dev_warn(m->dev, "enable: re-initialisation attempt %u of %u\n",
					 attempt + 1, retries + 1);
				if (panel_touched) {
					m->tx_writes = true;
					drm_panel_unprepare(m->panel);
					m->tx_writes = false;
				}
			}
			ret = mt6382_reinit_once(m, &panel_touched, attempt == retries);
			if (!ret)
				break;
		}
		m->recovering = false;
		if (m->trace)
			m->trace->result = ret;
		if (ret) {
			dev_err(m->dev,
				"enable: re-initialisation failed (%d), the panel stays dark; blank/unblank tries again, details in debugfs mt6382/reinit_trace\n",
				ret);
			return;
		}
		m->bridge_off = false;
		dev_info(m->dev, "enable: bridge and panel re-initialised, TX in video mode (%lld ms)\n",
			 ktime_ms_delta(ktime_get(), t0));
		return;
	}

	if (!mt6382_tx_video_running(m))
		dev_err(m->dev, "enable: bridge not running, the panel stays dark\n");
	else
		dev_info(m->dev, "enable: bridge still running, link restarted by the host\n");
}

static void mt6382_bridge_enable(struct drm_bridge *bridge,
				 struct drm_atomic_commit *state)
{
	struct mt6382 *m = bridge_to_mt6382(bridge);

	m->takeover_pending = false;
	mt6382_monitor_start(m);
	if (m->bridge_off) {
		/*
		 * The re-initialisation failed: do not power and reset the panel
		 * half-way (that also resets the touch part of the TDDI chip)
		 * and keep the backlight off. The monitor tries again.
		 */
		dev_warn(m->dev, "enable: bridge not initialised, panel and backlight stay off\n");
		return;
	}
	/*
	 * Takeover: the panel driver keeps the running panel in prepare.
	 * After a backlight-only off the panel stays prepared; enable switches
	 * the backlight and tells the panel followers (touch).
	 */
	if (!m->panel->prepared)
		drm_panel_prepare(m->panel);
	drm_panel_enable(m->panel);
}

/* a modeset that keeps the CRTC active: a reset of the display path */
static bool mt6382_path_reset(struct mt6382 *m, struct drm_atomic_commit *state)
{
	struct drm_connector_state *conn_state;
	struct drm_connector *conn;
	struct drm_crtc_state *crtc_state;

	conn = drm_atomic_get_old_connector_for_encoder(state, m->bridge.encoder);
	if (!conn)
		return false;
	conn_state = drm_atomic_get_old_connector_state(state, conn);
	if (!conn_state || !conn_state->crtc)
		return false;
	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	return crtc_state && crtc_state->active;
}

static void mt6382_bridge_disable(struct drm_bridge *bridge,
				  struct drm_atomic_commit *state)
{
	struct mt6382 *m = bridge_to_mt6382(bridge);
	bool path_reset = READ_ONCE(recover) && mt6382_path_reset(m, state);

	/*
	 * With power_down off, "off" is the backlight only: panel and bridge
	 * stay powered, the host link stops. Otherwise the TX stops and goes
	 * to command mode while the host still sends video, then the panel
	 * gets display off / sleep in through the TX command queue and loses
	 * its bias. A display off powers the bridge down after the host has
	 * stopped (post_disable); a path reset powers it down right before it
	 * is brought up again at the next enable, the host lanes are in LP-11
	 * then.
	 */
	mt6382_monitor_stop(m);
	drm_panel_disable(m->panel);
	m->power_off_pending = false;
	if (!path_reset && !READ_ONCE(power_down))
		return;

	m->recovering = true;
	m->bridge_lost = path_reset ? !mt6382_answers(m) : false;
	if (m->bridge_lost)
		dev_warn(m->dev, "disable: bridge does not answer, panel off without commands\n");
	else if (!m->bridge_off && MT6382_SEQ(m, tx_command))
		dev_warn(m->dev, "disable: TX stop failed, switching the panel off anyway\n");
	m->tx_writes = true;
	drm_panel_unprepare(m->panel);
	m->tx_writes = false;
	m->recovering = false;
	m->bridge_off = true;
	m->power_off_pending = !path_reset;
	dev_info(m->dev, "disable: TX stopped, panel off (%s)\n",
		 path_reset ? "path reset, bridge and panel are set up again" :
			      "power-down follows");
}

static void mt6382_bridge_post_disable(struct drm_bridge *bridge,
				       struct drm_atomic_commit *state)
{
	struct mt6382 *m = bridge_to_mt6382(bridge);
	struct drm_connector_state *conn_state;
	struct drm_crtc_state *crtc_state;
	struct drm_connector *conn;

	if (!m->power_off_pending)
		return;
	m->power_off_pending = false;

	/* the work of an earlier display off has ended: pre_enable flushed it */
	conn = drm_atomic_get_old_connector_for_encoder(state, m->bridge.encoder);
	conn_state = conn ? drm_atomic_get_old_connector_state(state, conn) : NULL;
	crtc_state = conn_state && conn_state->crtc ?
		     drm_atomic_get_new_crtc_state(state, conn_state->crtc) : NULL;
	if (crtc_state && crtc_state->commit)
		m->off_commit = drm_crtc_commit_get(crtc_state->commit);
	/* not freezable: system suspend switches the display off after the freezer */
	queue_work(system_wq, &m->power_off_work);
}

static const struct drm_bridge_funcs mt6382_bridge_funcs = {
	.attach = mt6382_bridge_attach,
	.get_modes = mt6382_bridge_get_modes,
	.mode_fixup = mt6382_bridge_mode_fixup,
	.mode_valid = mt6382_bridge_mode_valid,
	.atomic_pre_enable = mt6382_bridge_pre_enable,
	.atomic_enable = mt6382_bridge_enable,
	.atomic_disable = mt6382_bridge_disable,
	.atomic_post_disable = mt6382_bridge_post_disable,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
};

static void mt6382_drm_work(struct work_struct *work)
{
	struct mt6382 *m = container_of(to_delayed_work(work), struct mt6382, drm_work);
	struct device *dev = m->dev;
	const struct mipi_dsi_device_info info = {
		.type = "mt6382",
		.channel = 0,
		.node = NULL,
	};
	struct mipi_dsi_host *host;
	struct drm_panel *panel;
	int ret;

	if (m->drm_done || !READ_ONCE(drm))
		return;

	if (!m->connected) {
		dev_err(dev, "drm: bridge not connected over SPI, not starting\n");
		return;
	}

	if (!m->drm_host_registered) {
		m->tx_running = mt6382_tx_video_running(m);
		if (m->tx_running) {
			m->takeover_pending = true;
		} else if (READ_ONCE(recover) || READ_ONCE(power_down)) {
			/* e.g. the MM power domain was cycled: full bring-up at the first enable */
			dev_info(dev, "drm: bridge not running as lk leaves it, first enable re-initialises it\n");
			m->bridge_off = true;
		} else {
			dev_err(dev, "drm: bridge TX/RX not running as lk leaves it; takeover impossible, not starting\n");
			return;
		}

		m->panel_host.dev = dev;
		m->panel_host.ops = &mt6382_panel_host_ops;
		ret = mipi_dsi_host_register(&m->panel_host);
		if (ret) {
			dev_err(dev, "drm: panel DSI host: %d\n", ret);
			return;
		}
		m->drm_host_registered = true;
	}

	panel = of_drm_find_panel(m->panel_node);
	if (IS_ERR(panel)) {
		if (PTR_ERR(panel) == -EPROBE_DEFER && ++m->drm_tries < 20) {
			schedule_delayed_work(&m->drm_work, msecs_to_jiffies(500));
			return;
		}
		dev_err(dev, "drm: panel not found: %ld\n", PTR_ERR(panel));
		return;
	}
	m->panel = panel;

	host = of_find_mipi_dsi_host_by_node(m->soc_host_node);
	if (!host) {
		if (++m->drm_tries < 20) {
			schedule_delayed_work(&m->drm_work, msecs_to_jiffies(500));
			return;
		}
		dev_err(dev, "drm: SoC DSI host not found\n");
		return;
	}

	if (!m->drm_bridge_added) {
		m->bridge.of_node = dev->of_node;
		m->bridge.type = DRM_MODE_CONNECTOR_DSI;
		m->bridge.ops = DRM_BRIDGE_OP_MODES;
		m->bridge.pre_enable_prev_first = true;
		drm_bridge_add(&m->bridge);
		m->drm_bridge_added = true;
	}

	m->dsi = mipi_dsi_device_register_full(host, &info);
	if (IS_ERR(m->dsi)) {
		dev_err(dev, "drm: DSI device: %ld\n", PTR_ERR(m->dsi));
		m->dsi = NULL;
		return;
	}
	m->dsi->lanes = 4;
	m->dsi->format = MIPI_DSI_FMT_RGB888;
	m->dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			     MIPI_DSI_CLOCK_NON_CONTINUOUS;
	ret = mipi_dsi_attach(m->dsi);
	if (ret) {
		dev_err(dev, "drm: attach to the SoC DSI host: %d\n", ret);
		mipi_dsi_device_unregister(m->dsi);
		m->dsi = NULL;
		return;
	}
	m->drm_done = true;
	dev_info(dev, "drm: DSI device attached to %pOF, takeover of the running bridge\n",
		 m->soc_host_node);
}

static int mt6382_drm_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (!ret && READ_ONCE(drm) && READ_ONCE(mt6382_dev))
		schedule_delayed_work(&mt6382_dev->drm_work,
				      msecs_to_jiffies(READ_ONCE(drm_delay_ms)));
	return ret;
}

static int mt6382_drm_init(struct mt6382 *m)
{
	struct device_node *np = m->dev->of_node;

	INIT_DELAYED_WORK(&m->drm_work, mt6382_drm_work);
	INIT_DELAYED_WORK(&m->monitor_work, mt6382_monitor_work);
	INIT_WORK(&m->reset_work, mt6382_reset_work);
	INIT_WORK(&m->power_off_work, mt6382_power_off_work);

	m->soc_host_node = of_graph_get_remote_node(np, 0, -1);
	m->panel_node = of_get_child_by_name(np, "panel");
	if (!m->soc_host_node || !m->panel_node) {
		dev_info(m->dev, "drm: no DSI graph/panel in DT, DRM support off\n");
		of_node_put(m->soc_host_node);
		of_node_put(m->panel_node);
		m->soc_host_node = NULL;
		m->panel_node = NULL;
		return 0;
	}

	m->trace = devm_kzalloc(m->dev, sizeof(*m->trace), GFP_KERNEL);
	if (m->trace && m->debugfs)
		debugfs_create_file("reinit_trace", 0400, m->debugfs, m, &mt6382_trace_fops);

	WRITE_ONCE(mt6382_dev, m);
	if (READ_ONCE(drm))
		schedule_delayed_work(&m->drm_work, msecs_to_jiffies(READ_ONCE(drm_delay_ms)));
	dev_info(m->dev, "drm: %s (switch: /sys/module/mediatek_mt6382/parameters/drm, delay %u ms)\n",
		 READ_ONCE(drm) ? "scheduled" : "off", READ_ONCE(drm_delay_ms));
	return 0;
}

static void mt6382_drm_remove(void *data)
{
	struct mt6382 *m = data;

	WRITE_ONCE(mt6382_dev, NULL);
	if (!m->soc_host_node)
		return;
	/* the trace buffer is devm memory freed right after this action */
	debugfs_lookup_and_remove("reinit_trace", m->debugfs);
	cancel_delayed_work_sync(&m->drm_work);
	cancel_delayed_work_sync(&m->monitor_work);
	cancel_work_sync(&m->reset_work);
	cancel_work_sync(&m->power_off_work);
	if (m->off_commit) {
		drm_crtc_commit_put(m->off_commit);
		m->off_commit = NULL;
	}
	if (m->dsi) {
		mipi_dsi_detach(m->dsi);
		mipi_dsi_device_unregister(m->dsi);
	}
	if (m->drm_bridge_added)
		drm_bridge_remove(&m->bridge);
	if (m->drm_host_registered)
		mipi_dsi_host_unregister(&m->panel_host);
	of_node_put(m->soc_host_node);
	of_node_put(m->panel_node);
}

/* -------------------------------------------------------------------- probe */

static void mt6382_restore_controller_data(void *data)
{
	struct mt6382 *m = data;

	m->spi->controller_data = m->orig_controller_data;
}

static void mt6382_xo_release(void *data)
{
	struct mt6382 *m = data;

	mt6382_xo_hold(m, &m->xo_display, false);
	mt6382_xo_hold(m, &m->xo_nfc, false);
}

static void mt6382_debugfs_remove(void *data)
{
	struct mt6382 *m = data;

	debugfs_remove_recursive(m->debugfs);
}

static void mt6382_dump_regs(struct mt6382 *m)
{
	unsigned int i, val, ldo = 0, tx_start = 0, tx_mode = 0, rx_mode = 0;
	unsigned int fails = 0;
	int ret;

	for (i = 0; i < ARRAY_SIZE(mt6382_known_regs); i++) {
		u32 reg = mt6382_known_regs[i];

		ret = regmap_read(m->regmap, reg, &val);
		if (ret) {
			dev_warn(m->dev, "addr:0x%08x, err:%d\n", reg, ret);
			if (++fails >= MT6382_PROBE_MAX_FAILS) {
				dev_warn(m->dev, "%u read errors in a row, register list skipped\n",
					 fails);
				return;
			}
			continue;
		}
		fails = 0;
		dev_info(m->dev, "addr:0x%08x, val:0x%08x\n", reg, val);

		switch (reg) {
		case MT6382_REG_LDO_STATUS:
			ldo = val;
			break;
		case MT6382_REG_DSI_TX_START:
			tx_start = val;
			break;
		case MT6382_REG_DSI_TX_MODE:
			tx_mode = val;
			break;
		case MT6382_REG_RX_MODE:
			rx_mode = val;
			break;
		}
	}

	dev_info(m->dev,
		 "MT6382 chip id 0x%08x, LDO_STATUS 0x%04x, DSI-TX start %u mode %u, RX mode %u; taken over (allow_writes=%d, SPI %u Hz)\n",
		 m->chip_id, ldo, tx_start, tx_mode, rx_mode,
		 READ_ONCE(allow_writes), m->rx_hz);
}

/*
 * NFC clock output. The bridge forwards its 26 MHz reference to an NFC
 * controller while NFC_CK_OUT_EN is set; the controller requests the clock on
 * a GPIO. CKBUF_CTRL is written as a whole like the vendor driver does
 * (0x02 or 0x22), under m->lock.
 *
 * With the bridge powered down (display off) the output stays enabled and the
 * reference clock itself follows the request: the SPI slave needs that clock,
 * so CKBUF_CTRL is out of reach while it is off. The bring-up sets the output
 * from the request line again.
 *
 * The request line is a level interrupt whose polarity is the opposite of the
 * level followed last. A change during the update, while the interrupt is
 * masked or while interrupts are suspended stays pending instead of being
 * lost, as an edge could be.
 */
static int mt6382_nfc_clk_follow_locked(struct mt6382 *m, int *raw)
{
	bool on;
	u32 v, want;
	int ret;

	*raw = gpiod_get_raw_value_cansleep(m->nfc_clkreq);
	if (*raw < 0)
		return *raw;
	on = *raw ^ gpiod_is_active_low(m->nfc_clkreq);
	want = MT6382_CKBUF_INIT | (on ? MT6382_CKBUF_NFC_CK_OUT_EN : 0);

	if (m->powered_down) {
		if (m->nfc_out_open)
			mt6382_xo_hold(m, &m->xo_nfc, on);
		goto done;
	}
	if (m->ckbuf_known) {
		if (on == m->nfc_clk_on)
			goto done;
	} else {
		/* first call at probe: the register as the bootloader left it */
		ret = mt6382_read32_locked(m, MT6382_REG_CKBUF_CTRL, &v);
		if (!ret && v == want) {
			m->ckbuf_known = true;
			goto done;
		}
	}
	m->scoped_write = true;
	ret = mt6382_write32_locked(m, MT6382_REG_CKBUF_CTRL, want);
	m->scoped_write = false;
	if (ret)
		return ret;
	m->ckbuf_known = true;
done:
	m->nfc_clk_on = on;
	return 0;
}

static irqreturn_t mt6382_nfc_clkreq_thread(int irq, void *data)
{
	struct mt6382 *m = data;
	int raw, ret;

	mutex_lock(&m->lock);
	ret = mt6382_nfc_clk_follow_locked(m, &raw);
	mutex_unlock(&m->lock);

	if (ret)
		dev_err_ratelimited(m->dev, "NFC clock request: %d\n", ret);
	if (raw < 0)
		return IRQ_HANDLED;

	/* wait for the next change of the line, after an error as well */
	irq_set_irq_type(irq, raw ? IRQ_TYPE_LEVEL_LOW : IRQ_TYPE_LEVEL_HIGH);
	return IRQ_HANDLED;
}

/*
 * The NFC clock is an addition to the display path: apart from a deferral,
 * a missing request line or interrupt leaves the bridge working without it.
 */
static int mt6382_nfc_clk_init(struct mt6382 *m)
{
	struct gpio_desc *gpio;
	int irq, ret;

	gpio = devm_gpiod_get_optional(m->dev, "mediatek,nfc-clkreq", GPIOD_IN);
	if (IS_ERR(gpio)) {
		ret = PTR_ERR(gpio);
		goto err;
	}
	if (!gpio)
		return 0;

	irq = gpiod_to_irq(gpio);
	if (irq < 0) {
		ret = irq;
		goto err;
	}

	m->nfc_clkreq = gpio;
	ret = devm_request_threaded_irq(m->dev, irq, NULL, mt6382_nfc_clkreq_thread,
					IRQF_TRIGGER_HIGH | IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"mt6382-nfc-clkreq", m);
	if (ret) {
		m->nfc_clkreq = NULL;
		goto err;
	}

	/* take over the current request and set the polarity, then follow it */
	mt6382_nfc_clkreq_thread(irq, m);
	m->nfc_clkreq_irq = irq;
	enable_irq(irq);
	return 0;

err:
	if (ret == -EPROBE_DEFER)
		return dev_err_probe(m->dev, ret, "NFC clock request\n");
	dev_warn(m->dev, "NFC clock request not followed: %d\n", ret);
	return 0;
}

/*
 * The SPI controller is suspended after and resumed before the bridge. Keep
 * the clock request interrupt off in between, so that its thread does not
 * access a suspended controller; a change in the meantime stays pending at
 * the level interrupt and is followed on resume. The display was switched off
 * in the prepare phase (DRM); its power-down ends here at the latest. A
 * reference clock held for the NFC output is released during the sleep.
 */
static int mt6382_suspend(struct device *dev)
{
	struct mt6382 *m = dev_get_drvdata(dev);

	if (m->soc_host_node)
		flush_work(&m->power_off_work);
	if (m->nfc_clkreq_irq)
		disable_irq(m->nfc_clkreq_irq);
	mutex_lock(&m->lock);
	mt6382_xo_hold(m, &m->xo_nfc, false);
	mutex_unlock(&m->lock);
	return 0;
}

static int mt6382_resume(struct device *dev)
{
	struct mt6382 *m = dev_get_drvdata(dev);

	if (m->nfc_clkreq_irq) {
		/* a request that lasted through the sleep raises no interrupt */
		mt6382_nfc_clkreq_thread(m->nfc_clkreq_irq, m);
		enable_irq(m->nfc_clkreq_irq);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6382_pm_ops, mt6382_suspend, mt6382_resume);

static int mt6382_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct mt6382 *m;
	int ret;

	m = devm_drm_bridge_alloc(dev, struct mt6382, bridge, &mt6382_bridge_funcs);
	if (IS_ERR(m))
		return PTR_ERR(m);
	m->bufs = devm_kzalloc(dev, sizeof(*m->bufs), GFP_KERNEL);
	if (!m->bufs)
		return -ENOMEM;

	m->dev = dev;
	m->spi = spi;
	mutex_init(&m->lock);
	spi_set_drvdata(spi, m);

	/* stay at the vendor's power-on speed; never above the DT limit */
	m->tx_hz = min_t(u32, MT6382_SPI_LOW_HZ, spi->max_speed_hz);
	m->rx_hz = min_t(u32, MT6382_SPI_LOW_HZ, spi->max_speed_hz);
	m->cs_time_ns = MT6382_CS_TIME_NS;

	/*
	 * The vendor driver hands its settings to spi-mt65xx through
	 * controller_data (spi_slave.c spislv_chip_info): rx_mlsb = tx_mlsb = 0,
	 * i.e. LSB first, sample_sel 0, low-speed tick delay. Do the same, but
	 * only on that controller.
	 */
	m->orig_controller_data = spi->controller_data;
	m->chip_cfg.sample_sel = 0;
	m->chip_cfg.tick_delay = MT6382_MTK_TICK_DELAY_LOW;
	if (of_device_is_compatible(spi->controller->dev.of_node, "mediatek,mt6765-spi")) {
		spi->controller_data = &m->chip_cfg;
		m->mtk_controller = true;
		ret = devm_add_action_or_reset(dev, mt6382_restore_controller_data, m);
		if (ret)
			return ret;
	}

	spi->mode = (spi->mode & ~SPI_MODE_X_MASK) | SPI_MODE_0 | SPI_LSB_FIRST;
	ret = mt6382_apply_spi_settings(m);
	if (ret)
		return dev_err_probe(dev, ret, "spi_setup failed\n");

	/*
	 * Reference clock: on as the bootloader left it for the running
	 * bridge; the display reference is only dropped by a power-down.
	 */
	m->xo = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(m->xo))
		return dev_err_probe(dev, PTR_ERR(m->xo), "reference clock\n");
	mt6382_xo_hold(m, &m->xo_display, true);
	ret = devm_add_action_or_reset(dev, mt6382_xo_release, m);
	if (ret)
		return ret;

	m->regmap = devm_regmap_init(dev, NULL, m, &mt6382_regmap_config);
	if (IS_ERR(m->regmap))
		return dev_err_probe(dev, PTR_ERR(m->regmap), "regmap init failed\n");

	mt6382_debugfs_init(m);
	ret = devm_add_action_or_reset(dev, mt6382_debugfs_remove, m);
	if (ret)
		return ret;

	dev_info(dev, "SPI mode %u, %s first, tx/rx %u/%u Hz, tick delay %u%s, CS time %u ns, allow_writes=%d, init_on_cfg_error=%d\n",
		 (unsigned int)(spi->mode & SPI_MODE_X_MASK),
		 spi->mode & SPI_LSB_FIRST ? "LSB" : "MSB",
		 m->tx_hz, m->rx_hz, m->chip_cfg.tick_delay,
		 m->mtk_controller ? "" : " (not applied)", m->cs_time_ns,
		 READ_ONCE(allow_writes), init_on_cfg_error);

	ret = mt6382_connect(m, init_on_cfg_error);
	if (ret) {
		/* stay bound: debugfs remains available */
		dev_warn(dev, "bridge not connected (%d, id 0x%08x, last status 0x%02x); debugfs stays available\n",
			 ret, m->chip_id, m->last_status);
		return 0;
	}

	mt6382_dump_regs(m);

	ret = mt6382_nfc_clk_init(m);
	if (ret)
		return ret;

	ret = mt6382_drm_init(m);
	if (ret)
		return ret;
	return devm_add_action_or_reset(dev, mt6382_drm_remove, m);
}

static const struct of_device_id mt6382_of_match[] = {
	{ .compatible = "mediatek,mt6382" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6382_of_match);

static const struct spi_device_id mt6382_spi_ids[] = {
	{ "mt6382" },
	{ }
};
MODULE_DEVICE_TABLE(spi, mt6382_spi_ids);

static struct spi_driver mt6382_driver = {
	.driver = {
		.name = "mediatek-mt6382",
		.of_match_table = mt6382_of_match,
		.pm = pm_sleep_ptr(&mt6382_pm_ops),
		/* never hold up the boot on the bridge */
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = mt6382_probe,
	.id_table = mt6382_spi_ids,
};
module_spi_driver(mt6382_driver);

MODULE_DESCRIPTION("MediaTek MT6382 MIPI-DSI bridge, SPI control (takeover)");
MODULE_LICENSE("GPL");
