// SPDX-License-Identifier: GPL-2.0
/*
 * lisbon: stand-ins for vendor parts that this build leaves out.
 *
 * The port table (port_cfg.c) stays as in the vendor tree; the network ports
 * (ccmni, DPMAIF, stage M5) and the UDC port get operations that register
 * nothing and drop what arrives. M5 replaces net_port_ops with port_net.c.
 */

#include <linux/kernel.h>
#include <linux/power_supply.h>
#include <linux/skbuff.h>

#include "ccci_config.h"
#include "ccci_core.h"
#include "ccci_bm.h"
#include "port_t.h"
#include "port_proxy.h"
#include "ccci_hif.h"
#include "ccci_fsm_internal.h"
#include "ccmni.h"
#include "mach/mtk_pbm.h"

static int lisbon_port_dummy_init(struct port_t *port)
{
	/* no device node, no net device; flags keep the vendor values */
	return 0;
}

static int lisbon_port_drop_skb(struct port_t *port, struct sk_buff *skb)
{
	ccci_free_skb(skb);
	return 0;
}

/*
 * port_net.c (ccmni0..20, ccmni-lan): M5. The table gives the net ports the
 * same minor numbers as the char ports (ccmni4 and ccci_fs are both 4);
 * port_net_init() moves them up by CCCI_NET_MINOR_BASE, and the stub must
 * do the same, otherwise port_get_by_node() hands the first match, the
 * net port, to whoever opens /dev/ccci_fs, ttyC0, ccci_rpc or ccci_ioctl0.
 */
static int lisbon_port_net_init(struct port_t *port)
{
	port->minor += CCCI_NET_MINOR_BASE;
	return 0;
}

struct port_ops net_port_ops = {
	.init = &lisbon_port_net_init,
	.recv_skb = &lisbon_port_drop_skb,
};

/* port_udc.c (uplink data compression): not used on lisbon */
struct port_ops ccci_udc_port_ops = {
	.init = &lisbon_port_dummy_init,
	.recv_skb = &lisbon_port_drop_skb,
};

/* port_net.c: no CLDMA net data without the data path */
int ccci_get_ccmni_channel(int md_id, int ccmni_idx, struct ccmni_ch *channel)
{
	return -1;
}

/*
 * base/power/mdpm_v1: the MD power meter is not used on MT6785
 * (no mdpm platform header, the vendor stub only prints
 * "MD_POWER_METER_ENABLE:0").
 */
void init_md_section_level(enum pbm_kicker kicker)
{
}

/*
 * Battery voltage in mV for MD_GET_BATTERY_INFO (vendor: battery driver).
 * Linux: power supply "battery" (generic-adc-battery on lisbon).
 */
signed int battery_get_bat_voltage(void)
{
	struct power_supply *psy = power_supply_get_by_name("battery");
	union power_supply_propval val = { 0 };
	int ret;

	if (!psy)
		return 0;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
					&val);
	power_supply_put(psy);
	if (ret)
		return 0;
	return val.intval / 1000;
}

/*
 * HIF entry points of CLDMA (not used on MT6785: mdhif_type 6 = CCIF +
 * DPMAIF) and DPMAIF (data path, M5). The vendor calls them only when the
 * matching bit is set in md->hif_flag; this build sets CCIF only, see
 * lisbon_hif_flag() in modem_sys1.c.
 */
int ccci_cldma_hif_init(unsigned char hif_id, unsigned char md_id)
{
	return -ENODEV;
}

int md_cd_late_init(unsigned char hif_id)
{
	return 0;
}

void cldma_start(unsigned char hif_id)
{
}

void cldma_stop(unsigned char hif_id)
{
}

void cldma_stop_for_ee(unsigned char hif_id)
{
}

void md_cldma_clear(unsigned char hif_id)
{
}

void cldma_reset(unsigned char hif_id)
{
}

void md_cd_clear_all_queue(unsigned char hif_id, enum DIRECTION dir)
{
}

void md_cd_ccif_allQreset_work(unsigned char hif_id)
{
}

int ccci_dpmaif_hif_init(unsigned char hif_id, unsigned char md_id)
{
	return -ENODEV;
}

int dpmaif_start(unsigned char hif_id)
{
	return 0;
}

int dpmaif_stop(unsigned char hif_id)
{
	return 0;
}

void dpmaif_stop_hw(void)
{
}

int mtk_ccci_toggle_net_speed_log(void)
{
	return 0;
}

/* fsm_scp.c: SCP is not run by Linux (FEATURE_SCP_CCCI_SUPPORT off) */
int fsm_ccism_init_ack_handler(int md_id, int data)
{
	return 0;
}

/* EE dumper v1 (MD generation < 6291), never selected on MT6785 */
int mdee_dumper_v1_alloc(struct ccci_fsm_ee *mdee)
{
	return -ENODEV;
}

/* aee mrdump: no AEE in Linux 7.1 */
int mrdump_mini_add_misc(unsigned long addr, unsigned long size,
	unsigned long start, char *name)
{
	return 0;
}

/*
 * ccci_swtp.c (SAR: transmit power by GPIO13 of the SAR sensor) is not built
 * in M1/M2; the modem stays in flight mode. Needed before M3, see the
 * report.
 */
int swtp_init(int md_id)
{
	lisbon_diag_event("swtp (SAR) not built: no tx power reduction state sent");
	return 0;
}
