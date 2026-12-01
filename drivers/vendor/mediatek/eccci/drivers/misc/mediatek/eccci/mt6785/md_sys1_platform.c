/*
 * Copyright (C) 2015 MediaTek Inc.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

#include <linux/platform_device.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_address.h>
#include <linux/delay.h>
#include "ccci_config.h"
#include <mach/mtk_pbm.h>

#include "ccci_core.h"
#include "ccci_platform.h"

#include "md_sys1_platform.h"
#include "ccci_fsm.h"
#include "ccci_hif.h"
#include "modem_reg_base.h"
/* lisbon: no secure (SMC) register access, modem_secure_base.h not used */

/*
 * lisbon: the mt-plat services of the 4.14 tree (clk-mt6785-pg, pmic_api,
 * clkbuf, spm, pg callbacks) are replaced by the platform layer in
 * lisbon/lisbon_plat.c. The functions below keep the vendor call order and
 * values; what changed is noted at each function.
 *
 * Vendor clk_table (DT clock-names of the mddriver node):
 *   0 scp-sys-md1-main  MTCMOS MD1     -> lisbon_md_mtcmos_on/off()
 *   1 infra-dpmaif-clk  DPMAIF         -> lisbon_dpmaif_clk()
 *   2..8 infra-ccif*                   -> lisbon_clk_enable/disable()
 * lisbon adds the infracfg AES gate ("aes") to the clocks switched with the
 * MD power (lisbon_clk_enable/disable()).
 */

unsigned int devapc_check_flag;
#define TAG "mcd"

#define ROr2W(a, b, c)  ccci_write32(a, b, (ccci_read32(a, b)|c))
#define RAnd2W(a, b, c)  ccci_write32(a, b, (ccci_read32(a, b)&c))
#define RabIsc(a, b, c) ((ccci_read32(a, b)&c) != c)

void md_cldma_hw_reset(unsigned char md_id)
{
}

void ccci_dump(void)
{
	struct ccci_modem *md = ccci_md_get_modem_by_id(0);

	if (md == NULL)
		return;
	md->ops->dump_info(md, DUMP_FLAG_CCIF_REG | DUMP_FLAG_CCIF |
		DUMP_FLAG_REG | DUMP_FLAG_QUEUE_0_1 |
		DUMP_MD_BOOTUP_STATUS, NULL, 0);
}

int md_cd_get_modem_hw_info(struct platform_device *dev_ptr,
	struct ccci_dev_cfg *dev_cfg, struct md_hw_info *hw_info)
{
	int ret;

	if (dev_ptr->dev.of_node == NULL) {
		CCCI_ERROR_LOG(0, TAG, "modem OF node NULL\n");
		return -1;
	}

	memset(dev_cfg, 0, sizeof(struct ccci_dev_cfg));
	/* lisbon: one modem (MD1), md_id 0 */
	dev_cfg->index = MD_SYS1;
	if (!get_modem_is_enabled(dev_cfg->index)) {
		CCCI_ERROR_LOG(dev_cfg->index, TAG,
			"modem %d not enable, exit\n", dev_cfg->index + 1);
		lisbon_diag_set_error("lk handover: modem not enabled (see /sys/kernel/ccci/lk_md)");
		return -1;
	}

	/* lisbon: resources from the modem DT node, see lisbon_plat.c */
	ret = lisbon_plat_probe(dev_ptr);
	if (ret)
		return ret;
	/* vendor ccci_auxadc.c probe: AUXADC channel for the RPC answer */
	lisbon_md_adc_probe();

	dev_cfg->major = 0;
	dev_cfg->minor_base = 0;
	/* vendor DT: mediatek,cldma_capability = <6> */
	dev_cfg->capability = 6;

	hw_info->ap_ccif_base = (unsigned long)lisbon_plat_ap_ccif();
	hw_info->md_ccif_base = (unsigned long)lisbon_plat_md_ccif();
	/* interrupts in the vendor order: MDWDT, CCIF0 data, CCIF0 exception */
	hw_info->md_wdt_irq_id = platform_get_irq(dev_ptr, 0);
	hw_info->ap_ccif_irq0_id = platform_get_irq(dev_ptr, 1);
	hw_info->ap_ccif_irq1_id = platform_get_irq(dev_ptr, 2);
	/*
	 * lisbon: MD_PCORE_PCCIF_BASE (MD side, 0x20510000) is only written by
	 * md_cd_pccif_send() under the SPM clock request, which is not
	 * available here; it is not mapped.
	 */
	hw_info->md_pcore_pccif_base = NULL;

	/* Device tree using none flag to register irq,
	 * sensitivity has set at "irq_of_parse_and_map"
	 */
	hw_info->ap_ccif_irq0_flags = IRQF_TRIGGER_NONE;
	hw_info->ap_ccif_irq1_flags = IRQF_TRIGGER_NONE;
	hw_info->md_wdt_irq_flags = IRQF_TRIGGER_NONE;

	hw_info->sram_size = CCIF_SRAM_SIZE;
	hw_info->md_boot_slave_En = MD_BOOT_VECTOR_EN;
	hw_info->md_ccif4_base = lisbon_plat_md_ccif4();

	if (hw_info->ap_ccif_base == 0 ||
		hw_info->md_ccif_base == 0) {
		CCCI_ERROR_LOG(dev_cfg->index, TAG,
			"ap_ccif_base:0x%p, md_ccif_base:0x%p\n",
			(void *)hw_info->ap_ccif_base,
			(void *)hw_info->md_ccif_base);
		return -1;
	}
	if ((int)hw_info->ap_ccif_irq0_id <= 0 ||
		(int)hw_info->ap_ccif_irq1_id <= 0 ||
		(int)hw_info->md_wdt_irq_id <= 0) {
		CCCI_ERROR_LOG(dev_cfg->index, TAG,
			"ccif_irq0:%d,ccif_irq0:%d,md_wdt_irq:%d\n",
			hw_info->ap_ccif_irq0_id, hw_info->ap_ccif_irq1_id,
			hw_info->md_wdt_irq_id);
		lisbon_diag_set_error("modem node: interrupts missing");
		return -1;
	}
	CCCI_DEBUG_LOG(dev_cfg->index, TAG,
		"ccif_irq0:%d,ccif_irq1:%d,md_wdt_irq:%d\n",
		hw_info->ap_ccif_irq0_id, hw_info->ap_ccif_irq1_id,
		hw_info->md_wdt_irq_id);
	return 0;
}

/* md1 sys_clk_cg no need set in this API*/
void ccci_set_clk_cg(struct ccci_modem *md, unsigned int on)
{
	struct md_hw_info *hw_info = md->hw_info;
	int idx = 0;
	int ret = 0;

	CCCI_NORMAL_LOG(md->index, TAG, "%s: on=%d\n", __func__, on);

	/* Clean MD_PCCIF4_SW_READY and MD_PCCIF4_PWR_ON */
	if (!on)
		lisbon_infra_write(0x22C, 0x0);

	for (idx = 0; idx < LISBON_CLK_NUM; idx++) {
		if (!lisbon_clk_present(idx))
			continue;
		if (on) {
			ret = lisbon_clk_enable(idx);
			if (ret)
				CCCI_ERROR_LOG(md->index, TAG,
					"%s: on=%d,ret=%d\n",
					__func__, on, ret);
			devapc_check_flag = 1;
			if (idx == LISBON_CLK_CCIF_AP)
				ccif_set_irq_on_poweron(CCIF_HIF_ID);
		} else {
			if (idx == LISBON_CLK_CCIF4_MD &&
			    hw_info->md_ccif4_base) {
				udelay(1000);
				CCCI_NORMAL_LOG(md->index, TAG,
					"ccif4 %s: after 1ms, set 0x%p + 0x14 = 0xFF\n",
					__func__, hw_info->md_ccif4_base);
				ccci_write32(hw_info->md_ccif4_base, 0x14,
					0xFF); /* special use ccci_write32 */
			}
			if (idx == LISBON_CLK_CCIF_AP)
				ccif_set_irq_on_poweroff(CCIF_HIF_ID);
			devapc_check_flag = 0;
			lisbon_clk_disable(idx);
		}
	}
	/* Set MD_PCCIF4_PWR_ON */
	if (on) {
		CCCI_NORMAL_LOG(md->index, TAG,
			"ccif4 %s:  set infra_ao + 0x22C = 0x1\n", __func__);
		lisbon_infra_write(0x22C, 0x1);
	}
}

void ccci_set_clk_by_id(int idx, unsigned int on)
{
	/* lisbon: only used by the DPMAIF HIF, vendor clk_table index 1 and 2 */
	int ret = 0;

	if (idx == 1) {
		ret = lisbon_dpmaif_clk(on);
	} else if (idx == 2) {
		if (on)
			ret = lisbon_clk_enable(LISBON_CLK_CCIF_AP);
		else
			lisbon_clk_disable(LISBON_CLK_CCIF_AP);
	}
	if (ret)
		CCCI_ERROR_LOG(-1, TAG, "%s: idx = %d, on=%d,ret=%d\n",
			__func__, idx, on, ret);
}

int md_cd_io_remap_md_side_register(struct ccci_modem *md)
{
	struct md_pll_reg *md_reg;
	struct md_sys1_info *md_info = (struct md_sys1_info *)md->private_data;

	/* lisbon: boot slave and boot status go through lisbon_plat.c */
	md_info->md_boot_slave_En = NULL;

	md_reg = kzalloc(sizeof(struct md_pll_reg), GFP_KERNEL);
	if (md_reg == NULL) {
		CCCI_ERROR_LOG(-1, TAG,
		 "md_sw_init:alloc md reg map mem fail\n");
		return -1;
	}
	md_info->md_pll_base = md_reg;
	return 0;
}

void md_cd_lock_cldma_clock_src(int locked)
{
	/* spm_ap_mdsrc_req(locked); */
}

void md_cd_lock_modem_clock_src(int locked)
{
	/*
	 * lisbon: the vendor calls spm_ap_mdsrc_req() (an SPM SMC). There is
	 * no SPM driver; every caller that needs the lock (MD side register
	 * dumps, PCCIF send) is disabled instead, see md_cd_pccif_send().
	 */
}

void md_cd_dump_md_bootup_status(struct ccci_modem *md)
{
	u32 stat0 = 0, stat1 = 0;

	if (lisbon_md_boot_status(&stat0, &stat1)) {
		CCCI_NOTICE_LOG(md->index, TAG,
			"md_boot_stats: MD powered off, not read\n");
		return;
	}
	CCCI_NOTICE_LOG(md->index, TAG, "md_boot_stats0:0x%X\n", stat0);
	CCCI_NOTICE_LOG(md->index, TAG, "md_boot_stats1:0x%X\n", stat1);
}

void md_cd_get_md_bootup_status(
	struct ccci_modem *md, unsigned int *buff, int length)
{
	CCCI_NOTICE_LOG(md->index, TAG, "md_boot_stats len %d\n", length);

	if (length < 2 || buff == NULL) {
		md_cd_dump_md_bootup_status(md);
		return;
	}
	if (lisbon_md_boot_status(&buff[0], &buff[1])) {
		buff[0] = 0;
		buff[1] = 0;
	}
	CCCI_NOTICE_LOG(md->index, TAG,
		"md_boot_stats0 / 1:0x%X / 0x%X\n", buff[0], buff[1]);
}

void __weak dump_emi_outstanding(void)
{
	CCCI_DEBUG_LOG(-1, TAG, "No %s\n", __func__);
}

void md_cd_dump_debug_register(struct ccci_modem *md)
{
	unsigned int reg_value[2] = { 0 };
	unsigned int ccif_sram[
		CCCI_EE_SIZE_CCIF_SRAM/sizeof(unsigned int)] = { 0 };

	md_cd_get_md_bootup_status(md, reg_value, 2);
	md->ops->dump_info(md, DUMP_FLAG_CCIF, ccif_sram, 0);
	/*
	 * lisbon: internal_md_dump_debug_register() (ap_md_reg_dump.c) reads
	 * MD side registers under the SPM clock request; not available, the
	 * dump stops here.
	 */
}

int md_cd_pccif_send(struct ccci_modem *md, int channel_id)
{
	/*
	 * lisbon: MD_PCORE_PCCIF is an MD side register that the vendor only
	 * writes under the SPM clock request (CCB tx notify for MD logging);
	 * not supported in this build.
	 */
	lisbon_diag_event("pccif send ch %d skipped (no SPM clock request)",
		channel_id);
	return -1;
}

void md_cd_dump_pccif_reg(struct ccci_modem *md)
{
}

void md_cd_check_emi_state(struct ccci_modem *md, int polling)
{
}

void md1_pmic_setting_on(void)
{
	/* vendor: vmd1_pmic_setting_on() of the MT6359 PMIC driver */
	lisbon_pmic_md_setting_on();
}

/* callback for system power off*/
void ccci_power_off(void)
{
	md1_pmic_setting_on();
}

void __attribute__((weak)) kicker_pbm_by_md(enum pbm_kicker kicker,
	bool status)
{
}

int md_cd_soft_power_off(struct ccci_modem *md, unsigned int mode)
{
	/* FEATURE_CLK_BUF: clk_buf_set_by_flightmode(true) */
	lisbon_clkbuf_set_flightmode(true);
	return 0;
}

int md_cd_soft_power_on(struct ccci_modem *md, unsigned int mode)
{
	/* FEATURE_CLK_BUF: clk_buf_set_by_flightmode(false) */
	lisbon_clkbuf_set_flightmode(false);
	return 0;
}

int md_start_platform(struct ccci_modem *md)
{
	int timeout = 100; /* 100 * 20ms = 2s */
	int ret = -1;
	u32 brom[4] = { 0 };

	if ((md->per_md_data.config.setting&MD_SETTING_FIRST_BOOT) == 0)
		return 0;

	while (timeout > 0) {
		if (lisbon_brom_flags(brom) == 0 &&
			brom[0] == 0x01 && brom[1] == 0x01 &&
			brom[2] == 0x01 && brom[3] == 0x01) {
			CCCI_BOOTUP_LOG(md->index, TAG, "BROM Pass\n");
			ret = 0;
			break;
		}
		timeout--;
		msleep(20);
	}
	lisbon_diag_event("BROM flags %x %x %x %x (%s)", brom[0], brom[1],
		brom[2], brom[3], ret ? "fail" : "pass");

	/*
	 * vendor: clk_prepare_enable(scp-sys-md1-main) "match lk on", dump
	 * the boot status, then md_cd_power_off(): lk left MD1 powered after
	 * the BROM stage, the kernel switches it off once before the real
	 * start.
	 */
	CCCI_BOOTUP_LOG(md->index, TAG, "md1 mtcmos at first start: %s\n",
		lisbon_md_powered() ? "on (lk)" : "off");
	md_cd_dump_md_bootup_status(md);

	md_cd_power_off(md, 0);

	if (ret != 0) {
		/* BROM */
		CCCI_ERROR_LOG(md->index, TAG,
			"BROM Failed: 0x%x, 0x%x, 0x%x, 0x%x\n",
			brom[0], brom[1], brom[2], brom[3]);
		lisbon_diag_set_error("BROM pass flags missing: %x %x %x %x",
			brom[0], brom[1], brom[2], brom[3]);
	}

	return ret;
}

int md_cd_power_on(struct ccci_modem *md)
{
	int ret = 0;
	unsigned int reg_value;

	/* step 1: PMIC setting */
	md1_pmic_setting_on();

	/* step 2: MD srcclkena setting */
	reg_value = lisbon_infra_read(INFRA_AO_MD_SRCCLKENA);
	reg_value &= ~(0xFF);
	reg_value |= 0x21;
	lisbon_infra_write(INFRA_AO_MD_SRCCLKENA, reg_value);
	CCCI_BOOTUP_LOG(md->index, CORE,
		"%s: set md1_srcclkena bit(0x1000_0F0C)=0x%x\n",
		__func__, lisbon_infra_read(INFRA_AO_MD_SRCCLKENA));

	/* steip 3: power on MD_INFRA and MODEM_TOP */
	switch (md->index) {
	case MD_SYS1:
		/* FEATURE_CLK_BUF */
		lisbon_clkbuf_set_flightmode(false);
		CCCI_BOOTUP_LOG(md->index, TAG, "enable md sys clk\n");
		ret = lisbon_md_mtcmos_on();
		CCCI_BOOTUP_LOG(md->index, TAG,
			"enable md sys clk done,ret = %d\n", ret);
		kicker_pbm_by_md(KR_MD1, true);
		break;
	}
	lisbon_diag_event("md power on: srcclkena 0x%x mtcmos %d",
		lisbon_infra_read(INFRA_AO_MD_SRCCLKENA), ret);
	if (ret)
		return ret;

	return 0;
}

int md_cd_bootup_cleanup(struct ccci_modem *md, int success)
{
	return 0;
}

int md_cd_let_md_go(struct ccci_modem *md)
{
	int ret;

	if (MD_IN_DEBUG(md))
		return -1;
	CCCI_BOOTUP_LOG(md->index, TAG, "set MD boot slave\n");

	/* make boot vector take effect */
	ret = lisbon_md_boot_slave_go();
	lisbon_diag_event("md boot slave set (%d)", ret);
	return ret;
}

int md_cd_power_off(struct ccci_modem *md, unsigned int timeout)
{
	int ret = 0;
	unsigned int reg_value;

	/* power off MD_INFRA and MODEM_TOP */
	switch (md->index) {
	case MD_SYS1:
		/* 1. power off MD MTCMOS */
		ret = lisbon_md_mtcmos_off();
		/* 2. disable srcclkena */
		CCCI_BOOTUP_LOG(md->index, TAG, "disable md1 clk\n");
		reg_value = lisbon_infra_read(INFRA_AO_MD_SRCCLKENA);
		reg_value &= ~(0xFF);
		lisbon_infra_write(INFRA_AO_MD_SRCCLKENA, reg_value);
		CCCI_BOOTUP_LOG(md->index, CORE,
			"%s: set md1_srcclkena=0x%x\n", __func__,
			lisbon_infra_read(INFRA_AO_MD_SRCCLKENA));
		CCCI_BOOTUP_LOG(md->index, TAG, "Call md1_pmic_setting_off\n");
		/* FEATURE_CLK_BUF */
		lisbon_clkbuf_set_flightmode(true);
		/* 5. DLPT */
		kicker_pbm_by_md(KR_MD1, false);
		break;
	}
	lisbon_diag_event("md power off: mtcmos %d", ret);
	return ret;
}

void ccci_modem_remove(struct platform_device *dev)
{
	device_init_wakeup(&dev->dev, false);
}

void ccci_modem_shutdown(struct platform_device *dev)
{
}

int ccci_modem_suspend(struct platform_device *dev, pm_message_t state)
{
	return 0;
}

int ccci_modem_resume(struct platform_device *dev)
{
	return 0;
}

/*
 * lisbon: a running modem may stay up across a system suspend (s2idle), as on
 * the vendor kernel: the MD sleeps on its own, CCIF and DPMAIF stay clocked
 * and their interrupts are wakeup sources, so every message of the MD wakes
 * the AP. Around the suspend the DPMAIF interrupt mask is saved and the
 * queues are restored if the block lost its state (vendor
 * ccci_modem_syssuspend() and ccci_modem_restore_reg(), done there from
 * syscore ops). This is the default; with eccci.md_suspend=0 the system
 * suspend is refused while the modem runs. Hibernation always refuses it.
 */
static bool md_suspend = true;
module_param(md_suspend, bool, 0644);
MODULE_PARM_DESC(md_suspend, "keep a running modem up across system suspend (default: on)");

static bool md_hif_suspended;

static int ccci_modem_check_stopped(struct device *device, bool allow_ready)
{
	struct ccci_modem *md = (struct ccci_modem *)device->platform_data;
	enum MD_STATE state;

	if (!md)
		return 0;
	state = ccci_fsm_get_md_state(md->index);
	if (state == INVALID || state == GATED)
		return 0;
	if (allow_ready && state == READY)
		return 0;
	dev_warn(device, "modem is running (state %d), stop it before suspend\n",
		 state);
	return -EBUSY;
}

/* freeze and poweroff (hibernation) */
int ccci_modem_pm_suspend(struct device *device)
{
	return ccci_modem_check_stopped(device, false);
}

int ccci_modem_pm_resume(struct device *device)
{
	return 0;
}

/* system suspend */
int ccci_modem_pm_sleep(struct device *device)
{
	return ccci_modem_check_stopped(device, READ_ONCE(md_suspend));
}

int ccci_modem_pm_suspend_noirq(struct device *device)
{
	struct ccci_modem *md = (struct ccci_modem *)device->platform_data;

	if (!md || ccci_fsm_get_md_state(md->index) != READY)
		return 0;
	ccci_hif_suspend(md->index, md->hif_flag);
	md_hif_suspended = true;
	return 0;
}

int ccci_modem_pm_resume_noirq(struct device *device)
{
	struct ccci_modem *md = (struct ccci_modem *)device->platform_data;

	if (!md || !md_hif_suspended)
		return 0;
	md_hif_suspended = false;
	ccci_hif_resume(md->index, md->hif_flag);
	return 0;
}

int ccci_modem_pm_restore_noirq(struct device *device)
{
	struct ccci_modem *md = (struct ccci_modem *)device->platform_data;

	/* set flag for next md_start */
	md->per_md_data.config.setting |= MD_SETTING_RELOAD;
	md->per_md_data.config.setting |= MD_SETTING_FIRST_BOOT;
	return 0;
}

void ccci_hif_cldma_restore_reg(struct ccci_modem *md)
{
}

void ccci_modem_restore_reg(struct ccci_modem *md)
{
}

int ccci_modem_syssuspend(void)
{
	return 0;
}

void ccci_modem_sysresume(void)
{
}

/* no support atf-1.4, so write scp smem addr to scp reg direct */
void ccci_notify_set_scpmem(void)
{
	/*
	 * lisbon: the SCP is not run by Linux (FEATURE_SCP_CCCI_SUPPORT is
	 * off); its CCIF2 mailbox is left alone.
	 */
}
