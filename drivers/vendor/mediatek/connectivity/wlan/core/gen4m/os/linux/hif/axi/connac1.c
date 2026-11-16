// SPDX-License-Identifier: GPL-2.0-only
/*
 * gen4m on Linux 7.1 without wmt_drv: the CONNAC1 consys driver (drivers/soc/mediatek/
 * mtk-connac1-*.c, linux/soc/mediatek/mtk-connac1.h) powers the subsystem and runs the WMT
 * start-up. This file provides the few wmt_drv symbols gen4m uses and switches the WLAN
 * function on and off through the consys interface.
 *
 * Switching on only happens on request: echo 1 > /sys/bus/platform/devices/18000000.wifi/wifi_on
 * (consys on if needed, then gen4m wlanFuncOn(): firmware download, wlan0). "0" switches off.
 */

#include <linux/device.h>
#include <linux/etherdevice.h>
#include <linux/printk.h>
#include <linux/firmware.h>
#include <linux/hex.h>
#include <linux/jhash.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mtk-connac1.h>

#include "wmt_exp.h"
#include "connsys_debug_utility.h"
#include "gl_emi.h"
#include "gl_os.h"
#include "gl_rst.h"
#include "cpu_ctrl.h"
#include "topo_ctrl.h"

#include "connac1_glue.h"

#define CONNAC1_NVRAM_DEFAULT	"mediatek/lisbon/WIFI_NVRAM"

/* gen4m reads these in emi_mem_init() (EMI_ALLOC_TYPE_WMT) */
phys_addr_t gConEmiPhyBase;
unsigned long long gConEmiSize;

static DEFINE_MUTEX(connac1_glue_lock);

/* lisbon: decisions that are not settled yet, as module parameters */
bool connac1_csum_offload = true;
module_param_named(csum_offload, connac1_csum_offload, bool, 0444);
MODULE_PARM_DESC(csum_offload, "lisbon: TCP/UDP/IP checksum offload if the firmware offers it (read at wifi_on)");
static int mac_src;
module_param(mac_src, int, 0444);
MODULE_PARM_DESC(mac_src, "lisbon: MAC source: 0 bootloader (androidboot.wifimacaddr), else NVRAM, else stable local; 1 NVRAM as gen4m; 2 stable local");

void connac1_glue_mutex_lock(void)
{
	mutex_lock(&connac1_glue_lock);
}

void connac1_glue_mutex_unlock(void)
{
	mutex_unlock(&connac1_glue_lock);
}

/* value of "key" (e.g. "androidboot.serialno=") in the kernel command line the bootloader put in /chosen */
static bool connac1_bootarg(const char *key, char *val, size_t len)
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
 * The address itself is never logged, only where it came from. Returns false to let gen4m use
 * its own path (mac_src=1).
 */
bool connac1_glue_get_mac(u8 *mac, const u8 *nvram_mac)
{
	char buf[64];
	u32 h1, h2;

	if (mac_src == 1)
		return false;
	if (mac_src == 0 && connac1_bootarg("androidboot.wifimacaddr=", buf, sizeof(buf))) {
		buf[17] = 0;		/* first of "aa:bb:..:ff,aa:bb:..:fe" */
		if (strlen(buf) == 17 && mac_pton(buf, mac) && is_valid_ether_addr(mac)) {
			pr_info("connac1: WLAN MAC from the bootloader (androidboot.wifimacaddr)\n");
			return true;
		}
	}
	if (mac_src == 0 && nvram_mac && is_valid_ether_addr(nvram_mac)) {
		ether_addr_copy(mac, nvram_mac);
		pr_info("connac1: WLAN MAC from the NVRAM\n");
		return true;
	}
	if (!connac1_bootarg("androidboot.serialno=", buf, sizeof(buf)))
		return false;
	/* stable locally administered unicast address derived from the serial number */
	h1 = jhash(buf, strlen(buf), 0x6c697362);
	h2 = jhash(buf, strlen(buf), 0x6f6e3630);
	mac[0] = 0x02;
	mac[1] = h1 >> 24;
	mac[2] = h1 >> 16;
	mac[3] = h1 >> 8;
	mac[4] = h1;
	mac[5] = h2;
	pr_info("connac1: WLAN MAC: stable locally administered address\n");
	return true;
}
static struct consys *connac1_cs;
static MTK_WCN_WMT_WLAN_CB_INFO connac1_wlan_cb;
static bool connac1_wlan_cb_valid, connac1_wifi_is_on;
static PF_WMT_CB connac1_msgcb;
static struct connac1_wifi_info connac1_info;

/* ---------------------------------------------------------------- wmt_drv replacements */

INT32 mtk_wcn_wmt_wlan_reg(P_MTK_WCN_WMT_WLAN_CB_INFO pWmtWlanCbInfo)
{
	if (!pWmtWlanCbInfo)
		return -EINVAL;
	mutex_lock(&connac1_glue_lock);
	connac1_wlan_cb = *pWmtWlanCbInfo;
	connac1_wlan_cb_valid = true;
	mutex_unlock(&connac1_glue_lock);
	return 0;
}

static void connac1_glue_func_off(void);

INT32 mtk_wcn_wmt_wlan_unreg(VOID)
{
	mutex_lock(&connac1_glue_lock);
	/* module exit: switch the function off while gen4m can still do it */
	connac1_glue_func_off();
	connac1_wlan_cb_valid = false;
	memset(&connac1_wlan_cb, 0, sizeof(connac1_wlan_cb));
	mutex_unlock(&connac1_glue_lock);
	return 0;
}

/* reset/assert notifications: kept, but the consys driver has no chip reset path yet */
INT32 mtk_wcn_wmt_msgcb_reg(ENUM_WMTDRV_TYPE_T eType, PF_WMT_CB pCb)
{
	if (eType == WMTDRV_TYPE_WIFI)
		connac1_msgcb = pCb;
	return 0;
}

INT32 mtk_wcn_wmt_msgcb_unreg(ENUM_WMTDRV_TYPE_T eType)
{
	if (eType == WMTDRV_TYPE_WIFI)
		connac1_msgcb = NULL;
	return 0;
}

MTK_WCN_BOOL mtk_wcn_wmt_assert_keyword(ENUM_WMTDRV_TYPE_T type, PUINT8 keyword)
{
	pr_err("connac1: gen4m requests a consys assert (%s); not supported, WLAN needs off/on\n",
	       keyword ? (const char *)keyword : "");
	return MTK_WCN_BOOL_FALSE;
}

MTK_WCN_BOOL mtk_wcn_set_connsys_power_off_flag(MTK_WCN_BOOL value)
{
	return MTK_WCN_BOOL_TRUE;
}

/*
 * Vendor: consys_ic_hw_wifi_vcn33_ctrl(). On lisbon VCN33_1 (WIFI enable) is switched with the
 * consys power-on already and the 4.14 trace shows no PMIC access at WLAN on: nothing to do.
 */
int mtk_wcn_consys_hw_wifi_paldo_ctrl(unsigned int enable)
{
	return 0;
}

/* consys firmware log over EMI (dedicated log path): not provided */
int connsys_log_init(int conn_type)
{
	return -ENODEV;
}

int connsys_log_deinit(int conn_type)
{
	return 0;
}

unsigned int connsys_log_get_buf_size(int conn_type)
{
	return 0;
}

int connsys_log_register_event_cb(int conn_type, CONNLOG_EVENT_CB func)
{
	return 0;
}

ssize_t connsys_log_read_to_user(int conn_type, char __user *buf, size_t count)
{
	return 0;
}

/* vendor platform helpers referenced by gen4m */
void aee_kernel_warning_api_func(const char *file, const int line, const int db_opt,
				 const char *module, const char *msg, ...)
{
	pr_warn("connac1: gen4m AEE warning %s:%d %s\n", file, line, module ? module : "");
}

void connectivity_export_show_stack(struct task_struct *tsk, unsigned long *sp)
{
	dump_stack();
}

/* wmt_cdev_wifi replacements (the /dev/wmtWifi character device is not provided) */
void register_file_buf_handler(file_buf_handler handler, void *ctx, uint8_t ucType)
{
}

void register_set_p2p_mode_handler(set_p2p_mode handler)
{
}

uint32_t get_low_latency_mode(void)
{
	return 0;
}

void update_driver_loaded_status(uint8_t loaded)
{
}

int wifi_reset_start(void)
{
	return 0;
}

int wifi_reset_end(enum ENUM_RESET_STATUS status)
{
	return 0;
}

/* MTK CPU frequency boost (kalBoostCpu): not available, gen4m runs with the normal governor */
int topo_ctrl_get_nr_clusters(void)
{
	return 0;
}

int update_userlimit_cpu_freq(int kicker, int num_cluster, struct cpu_ctrl_data *freq_limit)
{
	return 0;
}

/* ---------------------------------------------------------------- function on/off */

/* gen4m registers its WMT callbacks only once the NVRAM is there */
static int connac1_glue_load_nvram(struct device *dev)
{
	const char *name = gprifnamenvram && *gprifnamenvram ? gprifnamenvram :
			   CONNAC1_NVRAM_DEFAULT;
	const struct firmware *fw;
	int ret;

	if (connac1_wlan_cb_valid)
		return 0;
	ret = request_firmware(&fw, name, dev);
	if (ret) {
		dev_err(dev, "NVRAM %s: %d\n", name, ret);
		return ret;
	}
	if (fw->size > U16_MAX)
		ret = -EFBIG;
	else
		ret = wlanNvramSetFromKernel(fw->data, fw->size);
	dev_info(dev, "NVRAM %s: %zu bytes, %d\n", name, fw->size, ret);
	release_firmware(fw);
	if (!ret && !connac1_wlan_cb_valid)
		ret = -EAGAIN;
	return ret;
}

static int connac1_glue_func_on(void)
{
	int ret;

	if (connac1_wifi_is_on)
		return 0;
	if (!connac1_wlan_cb_valid || !connac1_wlan_cb.wlan_probe_cb)
		return -EAGAIN;
	ret = connac1_wifi_on(connac1_cs, &connac1_info);
	if (ret)
		return ret;
	ret = connac1_wlan_cb.wlan_probe_cb();
	if (ret) {
		struct mt66xx_chip_info *chip = NULL;

		pr_err("connac1: gen4m wlanFuncOn failed: %d\n", ret);
		/* consys still on; ownership unknown: always-on CONN_HIF_ON part only */
		glGetChipInfo((void **)&chip);
		if (chip)
			connac1_diag_snapshot(chip->CSRBaseAddress, "wifi_on failed", false);
		connac1_wifi_off(connac1_cs);
		return -EIO;
	}
	connac1_wifi_is_on = true;
	return 0;
}

static void connac1_glue_func_off(void)
{
	if (!connac1_wifi_is_on)
		return;
	if (connac1_wlan_cb_valid && connac1_wlan_cb.wlan_remove_cb)
		connac1_wlan_cb.wlan_remove_cb();
	connac1_wifi_off(connac1_cs);
	connac1_wifi_is_on = false;
}

static ssize_t wifi_on_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", connac1_wifi_is_on);
}

static ssize_t wifi_on_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	if (on) {
		ret = connac1_glue_load_nvram(dev);
		if (ret)
			return ret;
	}
	mutex_lock(&connac1_glue_lock);
	if (on) {
		if (!connac1_wifi_is_on)
			connac1_diag_wifi_on_start();
		ret = connac1_glue_func_on();
	} else {
		connac1_glue_func_off();
		ret = 0;
	}
	mutex_unlock(&connac1_glue_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(wifi_on);

/* called first in mtk_axi_probe(): find the consys (defer until it has probed) */
int connac1_glue_probe(struct platform_device *pdev)
{
	struct consys *cs;
	phys_addr_t base;
	size_t size;
	int ret;

	cs = connac1_get(&pdev->dev);
	if (IS_ERR(cs))
		return dev_err_probe(&pdev->dev, PTR_ERR(cs), "no consys\n");
	ret = connac1_get_emi(cs, &base, &size);
	if (ret) {
		connac1_put(cs);
		return ret;
	}
	gConEmiPhyBase = base;
	gConEmiSize = size;
	ret = device_create_file(&pdev->dev, &dev_attr_wifi_on);
	if (ret) {
		connac1_put(cs);
		return ret;
	}
	connac1_cs = cs;
	connac1_diag_probe(pdev);
	dev_info(&pdev->dev, "consys EMI %pa size 0x%zx; WLAN on with: echo 1 > /sys/bus/platform/devices/%s/wifi_on\n",
		 &base, size, dev_name(&pdev->dev));
	return 0;
}

void connac1_glue_remove(struct platform_device *pdev)
{
	device_remove_file(&pdev->dev, &dev_attr_wifi_on);
	mutex_lock(&connac1_glue_lock);
	connac1_glue_func_off();
	mutex_unlock(&connac1_glue_lock);
	connac1_diag_remove();
	connac1_put(connac1_cs);
	connac1_cs = NULL;
}
