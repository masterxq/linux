// SPDX-License-Identifier: GPL-2.0-only
/*
 * gen4m on Linux 7.1 without wmt_drv: the CONNAC1 consys driver (drivers/soc/mediatek/
 * mtk-connac1-*.c, linux/soc/mediatek/mtk-connac1.h) powers the subsystem and runs the WMT
 * start-up. This file provides the few wmt_drv symbols gen4m uses and switches the WLAN
 * function on and off through the consys interface.
 *
 * Power follows the network interfaces, as with other WLAN drivers: the WLAN function is on while
 * one of its interfaces (wlan0) is up and goes off CONNAC1_AUTOSUSPEND_MS after the last one went
 * down (ip link set down, NetworkManager switching WLAN off, an rfkill block, which makes cfg80211
 * close all interfaces). This is runtime PM of the platform device: the interfaces are its
 * children and gen4m detaches them while the function is off, so opening one runtime-resumes the
 * device (__dev_open()), as does ethtool. gen4m creates wlan0 only in its first function-on;
 * that one runs once after probe, then the function goes off again unless wlan0 is brought up.
 *
 * wifi_on in sysfs (diagnosis): 1 keeps the function on, 0 releases it again.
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
#include <linux/pm_runtime.h>
#include <linux/rtnetlink.h>
#include <linux/netdevice.h>
#include <linux/workqueue.h>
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
/* function off this long after the last interface went down (absorbs down/up sequences) */
#define CONNAC1_AUTOSUSPEND_MS	3000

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
/*
 * gl_init.c: the WLAN on/off paths take the RTNL lock themselves unless this is set. Vendor flag
 * of the test-mode firmware download, used here for on/off from runtime PM (RTNL held).
 */
#if (CFG_TESTMODE_FWDL_SUPPORT != 1)
u_int8_t g_fgWlanOnOffHoldRtnlLock;
#endif

static struct consys *connac1_cs;
static struct device *connac1_dev;
static MTK_WCN_WMT_WLAN_CB_INFO connac1_wlan_cb;
static bool connac1_wlan_cb_valid, connac1_wifi_is_on;
/* runtime PM in charge (after the first function-on); wifi_on=1 holds a reference */
static bool connac1_rpm, connac1_held;
static DEFINE_MUTEX(connac1_sysfs_lock);
static struct work_struct connac1_first_on_work;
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

static void connac1_rpm_stop(void);
static void connac1_first_on_cancel(void);

INT32 mtk_wcn_wmt_wlan_unreg(VOID)
{
	/*
	 * Module exit (first step of exitWlan()): stop runtime PM, then switch the function off the
	 * way gen4m does it without a caller holding RTNL (it locks RTNL itself where needed). Nothing
	 * else switches any more, so neither RTNL nor the glue mutex is held here.
	 */
	connac1_first_on_cancel();
	mutex_lock(&connac1_sysfs_lock);
	connac1_rpm_stop();
	connac1_glue_func_off();
	kalWlanUeventExit();
	connac1_wlan_cb_valid = false;
	memset(&connac1_wlan_cb, 0, sizeof(connac1_wlan_cb));
	mutex_unlock(&connac1_sysfs_lock);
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

/* on/off with the RTNL lock held by the caller (runtime PM callbacks); lock order RTNL -> glue */
static int connac1_func_on_rtnl(struct device *dev)
{
	int ret;

	ASSERT_RTNL();
	ret = connac1_glue_load_nvram(dev);
	if (ret)
		return ret;
	mutex_lock(&connac1_glue_lock);
	if (!connac1_wifi_is_on)
		connac1_diag_wifi_on_start();
	g_fgWlanOnOffHoldRtnlLock = TRUE;
	ret = connac1_glue_func_on();
	g_fgWlanOnOffHoldRtnlLock = FALSE;
	mutex_unlock(&connac1_glue_lock);
	return ret;
}

static void connac1_func_off_rtnl(void)
{
	ASSERT_RTNL();
	mutex_lock(&connac1_glue_lock);
	g_fgWlanOnOffHoldRtnlLock = TRUE;
	connac1_glue_func_off();
	g_fgWlanOnOffHoldRtnlLock = FALSE;
	mutex_unlock(&connac1_glue_lock);
}

/* any of our interfaces up? (they are children of the platform device) */
static bool connac1_netdev_running(struct device *dev)
{
	struct net_device *nd;

	ASSERT_RTNL();
	for_each_netdev(&init_net, nd)
		if (nd->dev.parent == dev && netif_running(nd))
			return true;
	return false;
}

/*
 * Resume: from __dev_open() or ethtool, both with RTNL held, or from wifi_on (takes RTNL first).
 * An error is not passed on: the PM core would refuse all later transitions. A failed function-on
 * leaves the interfaces detached, so "ip link set up" fails with -ENODEV and can be retried.
 */
static int connac1_runtime_resume(struct device *dev)
{
	int ret = connac1_func_on_rtnl(dev);

	if (ret)
		dev_err(dev, "WLAN on failed: %d\n", ret);
	return 0;
}

static int connac1_runtime_suspend(struct device *dev)
{
	/*
	 * Not waiting for RTNL: __dev_open() may hold it while it waits for this callback. Retry
	 * after the autosuspend delay instead.
	 */
	if (!rtnl_trylock()) {
		pm_runtime_mark_last_busy(dev);
		return -EBUSY;
	}
	if (connac1_netdev_running(dev) || READ_ONCE(connac1_held)) {
		rtnl_unlock();
		return -EBUSY;
	}
	connac1_func_off_rtnl();
	rtnl_unlock();
	dev_dbg(dev, "WLAN off (no interface up)\n");
	return 0;
}

/*
 * Between the noirq suspend and the early resume phase the WLAN interrupt is
 * suspended; it can only fire as the wakeup interrupt, replayed at the end of
 * the noirq resume phase. Interrupts before (firmware events while the suspend
 * mode is set up) are no wakeups and must not count as such.
 */
static bool connac1_sleeping;

bool connac1_glue_sleeping(void)
{
	return READ_ONCE(connac1_sleeping);
}

static int connac1_suspend_noirq(struct device *dev)
{
	WRITE_ONCE(connac1_sleeping, true);
	return 0;
}

static int connac1_resume_early(struct device *dev)
{
	WRITE_ONCE(connac1_sleeping, false);
	return 0;
}

const struct dev_pm_ops connac1_pm_ops = {
	SET_RUNTIME_PM_OPS(connac1_runtime_suspend, connac1_runtime_resume, NULL)
	SET_NOIRQ_SYSTEM_SLEEP_PM_OPS(connac1_suspend_noirq, NULL)
	SET_LATE_SYSTEM_SLEEP_PM_OPS(NULL, connac1_resume_early)
};

/* interfaces up hold the function on; the last one down starts the autosuspend delay */
static int connac1_netdev_event(struct notifier_block *nb, unsigned long event, void *ptr)
{
	struct net_device *nd = netdev_notifier_info_to_dev(ptr);
	struct device *dev = READ_ONCE(connac1_dev);

	if (!dev || nd->dev.parent != dev)
		return NOTIFY_DONE;
	switch (event) {
	case NETDEV_UP:
		pm_runtime_get_noresume(dev);
		break;
	case NETDEV_DOWN:
		pm_runtime_mark_last_busy(dev);
		pm_runtime_put_autosuspend(dev);
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block connac1_netdev_nb = {
	.notifier_call = connac1_netdev_event,
};

/*
 * First function-on, outside runtime PM (gen4m registers wlan0 here), then runtime PM takes over and switches off after the delay unless an
 * interface came up.
 */
static int connac1_first_on(struct device *dev)
{
	int ret;

	if (connac1_rpm)
		return 0;
	/*
	 * Runtime PM is not enabled yet, nothing else switches: no RTNL and no glue mutex, gen4m
	 * registers wlan0 and its misc device and takes RTNL itself.
	 */
	ret = connac1_glue_load_nvram(dev);
	if (ret)
		return ret;
	connac1_diag_wifi_on_start();
	ret = connac1_glue_func_on();
	if (ret)
		return ret;
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	connac1_rpm = true;
	pm_runtime_mark_last_busy(dev);
	pm_request_autosuspend(dev);
	dev_info(dev, "WLAN function ready; on while an interface is up\n");
	return 0;
}

static void connac1_first_on_fn(struct work_struct *work)
{
	struct device *dev = READ_ONCE(connac1_dev);
	int ret;

	if (!dev)
		return;
	mutex_lock(&connac1_sysfs_lock);
	ret = connac1_first_on(dev);
	mutex_unlock(&connac1_sysfs_lock);
	if (ret)
		dev_err(dev, "first WLAN on failed: %d; retry with echo 1 > wifi_on\n", ret);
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
	mutex_lock(&connac1_sysfs_lock);
	if (on && !connac1_rpm)
		ret = connac1_first_on(dev);
	if (!ret && on && !connac1_held) {
		rtnl_lock();
		ret = pm_runtime_resume_and_get(dev);
		rtnl_unlock();
		if (!ret)
			connac1_held = true;
	} else if (!ret && !on && connac1_held) {
		connac1_held = false;
		pm_runtime_mark_last_busy(dev);
		pm_runtime_put_autosuspend(dev);
	}
	if (!ret && on && !connac1_wifi_is_on)
		ret = -EIO;
	mutex_unlock(&connac1_sysfs_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(wifi_on);

/*
 * Called first in mtk_axi_probe(): find the consys (defer until it has probed). Undone by
 * connac1_glue_remove(), also on a later probe error.
 */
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
	dev_info(&pdev->dev, "consys EMI %pa size 0x%zx\n", &base, size);

	/* WoWLAN: the WLAN interrupt reports system wakeups of this device */
	device_init_wakeup(&pdev->dev, true);
	pm_runtime_set_autosuspend_delay(&pdev->dev, CONNAC1_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(&pdev->dev);
	WRITE_ONCE(connac1_dev, &pdev->dev);
	ret = register_netdevice_notifier(&connac1_netdev_nb);
	if (ret)
		dev_warn(&pdev->dev, "no netdev notifier (%d): WLAN stays on once switched on\n", ret);
	INIT_WORK(&connac1_first_on_work, connac1_first_on_fn);
	return 0;
}

/* last step of mtk_axi_probe(), once registers and DMA memory are set up: first WLAN function-on */
void connac1_glue_start(struct platform_device *pdev)
{
	schedule_work(&connac1_first_on_work);
}

/*
 * Before the sysfs lock: the first-on work takes that lock itself, so waiting for a running instance
 * with the lock held would never end. Only connac1_glue_start() queues the work, nothing re-queues
 * it.
 */
static void connac1_first_on_cancel(void)
{
	if (READ_ONCE(connac1_dev))
		cancel_work_sync(&connac1_first_on_work);
}

/* no switching after this: notifier and runtime PM off (sysfs lock held, first-on work cancelled) */
static void connac1_rpm_stop(void)
{
	struct device *dev = READ_ONCE(connac1_dev);

	if (!dev)
		return;
	unregister_netdevice_notifier(&connac1_netdev_nb);
	WRITE_ONCE(connac1_dev, NULL);
	if (connac1_rpm) {
		pm_runtime_disable(dev);
		pm_runtime_set_suspended(dev);
		connac1_rpm = false;
	}
	pm_runtime_dont_use_autosuspend(dev);
	connac1_held = false;
}

void connac1_glue_remove(struct platform_device *pdev)
{
	device_remove_file(&pdev->dev, &dev_attr_wifi_on);
	connac1_first_on_cancel();
	mutex_lock(&connac1_sysfs_lock);
	connac1_rpm_stop();
	/* normally off already (mtk_wcn_wmt_wlan_unreg()); same locking as there */
	connac1_glue_func_off();
	mutex_unlock(&connac1_sysfs_lock);
	connac1_diag_remove();
	device_init_wakeup(&pdev->dev, false);
	connac1_put(connac1_cs);
	connac1_cs = NULL;
}
