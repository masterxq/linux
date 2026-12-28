// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016-2019 The Linux Foundation. All rights reserved.
 * Copyright (c) 2023, Linaro Ltd.
 * Author: Casey Connolly <casey.connolly@linaro.org>
 *
 * This driver is for the switch-mode battery charger and boost
 * hardware found in pmi8998 and related PMICs.
 */

#include <linux/alarmtimer.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/cleanup.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/of.h>
#include <linux/power/qcom_smbx.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <linux/types.h>
#include <linux/workqueue.h>

/* clang-format off */
#define BATTERY_CHARGER_STATUS_1			0x06
#define BVR_INITIAL_RAMP_BIT				BIT(7)
#define CC_SOFT_TERMINATE_BIT				BIT(6)
#define STEP_CHARGING_STATUS_SHIFT			3
#define STEP_CHARGING_STATUS_MASK			GENMASK(5, 3)
#define BATTERY_CHARGER_STATUS_MASK			GENMASK(2, 0)

#define BATTERY_CHARGER_STATUS_2			0x07
#define INPUT_CURRENT_LIMITED_BIT			BIT(7)
#define CHARGER_ERROR_STATUS_SFT_EXPIRE_BIT		BIT(6)
#define CHARGER_ERROR_STATUS_BAT_OV_BIT			BIT(5)
#define CHARGER_ERROR_STATUS_BAT_TERM_MISSING_BIT	BIT(4)
#define BAT_TEMP_STATUS_MASK				GENMASK(3, 0)
#define BAT_TEMP_STATUS_SOFT_LIMIT_MASK			GENMASK(3, 2)
#define BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT		BIT(3)
#define BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT		BIT(2)
#define BAT_TEMP_STATUS_TOO_HOT_BIT			BIT(1)
#define BAT_TEMP_STATUS_TOO_COLD_BIT			BIT(0)

#define BATTERY_CHARGER_STATUS_4			0x0A
#define CHARGE_CURRENT_POST_JEITA_MASK			GENMASK(7, 0)

#define BATTERY_CHARGER_STATUS_7			0x0D
#define ENABLE_TRICKLE_BIT				BIT(7)
#define ENABLE_PRE_CHARGING_BIT				BIT(6)
#define ENABLE_FAST_CHARGING_BIT			BIT(5)
#define ENABLE_FULLON_MODE_BIT				BIT(4)
#define TOO_COLD_ADC_BIT				BIT(3)
#define TOO_HOT_ADC_BIT					BIT(2)
#define HOT_SL_ADC_BIT					BIT(1)
#define COLD_SL_ADC_BIT					BIT(0)

#define CHARGING_ENABLE_CMD				0x42
#define CHARGING_ENABLE_CMD_BIT				BIT(0)

#define CHGR_CFG2					0x51
#define CHG_EN_SRC_BIT					BIT(7)
#define CHG_EN_POLARITY_BIT				BIT(6)
#define PRETOFAST_TRANSITION_CFG_BIT			BIT(5)
#define BAT_OV_ECC_BIT					BIT(4)
#define I_TERM_BIT					BIT(3)
#define AUTO_RECHG_BIT					BIT(2)
#define EN_ANALOG_DROP_IN_VBATT_BIT			BIT(1)
#define CHARGER_INHIBIT_BIT				BIT(0)

#define PRE_CHARGE_CURRENT_CFG				0x60
#define PRE_CHARGE_CURRENT_SETTING_MASK			GENMASK(5, 0)

#define FAST_CHARGE_CURRENT_CFG				0x61
#define FAST_CHARGE_CURRENT_SETTING_MASK		GENMASK(7, 0)

#define FLOAT_VOLTAGE_CFG				0x70
#define FLOAT_VOLTAGE_SETTING_MASK			GENMASK(7, 0)

#define FG_UPDATE_CFG_2_SEL				0x7D
#define SOC_LT_OTG_THRESH_SEL_BIT			BIT(3)
#define SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(2)
#define VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(1)
#define IBT_LT_CHG_TERM_THRESH_SEL_BIT			BIT(0)

#define JEITA_EN_CFG					0x90
#define JEITA_EN_HARDLIMIT_BIT				BIT(4)
#define JEITA_EN_HOT_SL_FCV_BIT				BIT(3)
#define JEITA_EN_COLD_SL_FCV_BIT			BIT(2)
#define JEITA_EN_HOT_SL_CCC_BIT				BIT(1)
#define JEITA_EN_COLD_SL_CCC_BIT			BIT(0)

#define CMD_OTG						0x140
#define OTG_EN_BIT					BIT(0)

#define INT_RT_STS					0x310
#define TYPE_C_CHANGE_RT_STS_BIT			BIT(7)
#define USBIN_ICL_CHANGE_RT_STS_BIT			BIT(6)
#define USBIN_SOURCE_CHANGE_RT_STS_BIT			BIT(5)
#define USBIN_PLUGIN_RT_STS_BIT				BIT(4)
#define USBIN_OV_RT_STS_BIT				BIT(3)
#define USBIN_UV_RT_STS_BIT				BIT(2)
#define USBIN_LT_3P6V_RT_STS_BIT			BIT(1)
#define USBIN_COLLAPSE_RT_STS_BIT			BIT(0)

#define APSD_STATUS					0x307
#define APSD_STATUS_7_BIT				BIT(7)
#define HVDCP_CHECK_TIMEOUT_BIT				BIT(6)
#define SLOW_PLUGIN_TIMEOUT_BIT				BIT(5)
#define ENUMERATION_DONE_BIT				BIT(4)
#define VADP_CHANGE_DONE_AFTER_AUTH_BIT			BIT(3)
#define QC_AUTH_DONE_STATUS_BIT				BIT(2)
#define QC_CHARGER_BIT					BIT(1)
#define APSD_DTC_STATUS_DONE_BIT			BIT(0)

#define APSD_RESULT_STATUS				0x308
#define ICL_OVERRIDE_LATCH_BIT				BIT(7)
#define APSD_RESULT_STATUS_MASK				GENMASK(6, 0)
#define QC_3P0_BIT					BIT(6)
#define QC_2P0_BIT					BIT(5)
#define FLOAT_CHARGER_BIT				BIT(4)
#define DCP_CHARGER_BIT					BIT(3)
#define CDP_CHARGER_BIT					BIT(2)
#define OCP_CHARGER_BIT					BIT(1)
#define SDP_CHARGER_BIT					BIT(0)

#define USBIN_CMD_IL					0x340
#define USBIN_SUSPEND_BIT				BIT(0)

#define TYPE_C_STATUS_1					0x30B
#define UFP_TYPEC_MASK					GENMASK(7, 5)
#define UFP_TYPEC_RDSTD_BIT				BIT(7)
#define UFP_TYPEC_RD1P5_BIT				BIT(6)
#define UFP_TYPEC_RD3P0_BIT				BIT(5)
#define UFP_TYPEC_FMB_255K_BIT				BIT(4)
#define UFP_TYPEC_FMB_301K_BIT				BIT(3)
#define UFP_TYPEC_FMB_523K_BIT				BIT(2)
#define UFP_TYPEC_FMB_619K_BIT				BIT(1)
#define UFP_TYPEC_OPEN_OPEN_BIT				BIT(0)

#define TYPE_C_STATUS_2					0x30C
#define DFP_RA_OPEN_BIT					BIT(7)
#define TIMER_STAGE_BIT					BIT(6)
#define EXIT_UFP_MODE_BIT				BIT(5)
#define EXIT_DFP_MODE_BIT				BIT(4)
#define DFP_TYPEC_MASK					GENMASK(3, 0)
#define DFP_RD_OPEN_BIT					BIT(3)
#define DFP_RD_RA_VCONN_BIT				BIT(2)
#define DFP_RD_RD_BIT					BIT(1)
#define DFP_RA_RA_BIT					BIT(0)

#define TYPE_C_STATUS_3					0x30D
#define ENABLE_BANDGAP_BIT				BIT(7)
#define U_USB_GND_NOVBUS_BIT				BIT(6)
#define U_USB_FLOAT_NOVBUS_BIT				BIT(5)
#define U_USB_GND_BIT					BIT(4)
#define U_USB_FMB1_BIT					BIT(3)
#define U_USB_FLOAT1_BIT				BIT(2)
#define U_USB_FMB2_BIT					BIT(1)
#define U_USB_FLOAT2_BIT				BIT(0)

#define TYPE_C_STATUS_4					0x30E
#define UFP_DFP_MODE_STATUS_BIT				BIT(7)
#define TYPEC_VBUS_STATUS_BIT				BIT(6)
#define TYPEC_VBUS_ERROR_STATUS_BIT			BIT(5)
#define TYPEC_DEBOUNCE_DONE_STATUS_BIT			BIT(4)
#define TYPEC_UFP_AUDIO_ADAPT_STATUS_BIT		BIT(3)
#define TYPEC_VCONN_OVERCURR_STATUS_BIT			BIT(2)
#define CC_ORIENTATION_BIT				BIT(1)
#define CC_ATTACHED_BIT					BIT(0)

#define TYPE_C_STATUS_5					0x30F
#define TRY_SOURCE_FAILED_BIT				BIT(6)
#define TRY_SINK_FAILED_BIT				BIT(5)
#define TIMER_STAGE_2_BIT				BIT(4)
#define TYPEC_LEGACY_CABLE_STATUS_BIT			BIT(3)
#define TYPEC_NONCOMP_LEGACY_CABLE_STATUS_BIT		BIT(2)
#define TYPEC_TRYSOURCE_DETECT_STATUS_BIT		BIT(1)
#define TYPEC_TRYSINK_DETECT_STATUS_BIT			BIT(0)

#define CMD_APSD					0x341
#define ICL_OVERRIDE_BIT				BIT(1)
#define APSD_RERUN_BIT					BIT(0)

#define TYPE_C_CFG					0x358
#define APSD_START_ON_CC_BIT				BIT(7)
#define WAIT_FOR_APSD_BIT				BIT(6)
#define FACTORY_MODE_DETECTION_EN_BIT			BIT(5)
#define FACTORY_MODE_ICL_3A_4A_BIT			BIT(4)
#define FACTORY_MODE_DIS_CHGING_CFG_BIT			BIT(3)
#define SUSPEND_NON_COMPLIANT_CFG_BIT			BIT(2)
#define VCONN_OC_CFG_BIT				BIT(1)
#define TYPE_C_OR_U_USB_BIT				BIT(0)

#define TYPE_C_CFG_2					0x359
#define TYPE_C_DFP_CURRSRC_MODE_BIT			BIT(7)
#define DFP_CC_1P4V_OR_1P6V_BIT				BIT(6)
#define VCONN_SOFTSTART_CFG_MASK			GENMASK(5, 4)
#define EN_TRY_SOURCE_MODE_BIT				BIT(3)
#define USB_FACTORY_MODE_ENABLE_BIT			BIT(2)
#define TYPE_C_UFP_MODE_BIT				BIT(1)
#define EN_80UA_180UA_CUR_SOURCE_BIT			BIT(0)

#define TYPE_C_CFG_3					0x35A
#define TVBUS_DEBOUNCE_BIT				BIT(7)
#define TYPEC_LEGACY_CABLE_INT_EN_BIT			BIT(6)
#define TYPEC_NONCOMPLIANT_LEGACY_CABLE_INT_EN_B	BIT(5)
#define TYPEC_TRYSOURCE_DETECT_INT_EN_BIT		BIT(4)
#define TYPEC_TRYSINK_DETECT_INT_EN_BIT			BIT(3)
#define EN_TRYSINK_MODE_BIT				BIT(2)
#define EN_LEGACY_CABLE_DETECTION_BIT			BIT(1)
#define ALLOW_PD_DRING_UFP_TCCDB_BIT			BIT(0)

#define USBIN_OPTIONS_1_CFG				0x362
#define CABLE_R_SEL_BIT					BIT(7)
#define HVDCP_AUTH_ALG_EN_CFG_BIT			BIT(6)
#define HVDCP_AUTONOMOUS_MODE_EN_CFG_BIT		BIT(5)
#define INPUT_PRIORITY_BIT				BIT(4)
#define AUTO_SRC_DETECT_BIT				BIT(3)
#define HVDCP_EN_BIT					BIT(2)
#define VADP_INCREMENT_VOLTAGE_LIMIT_BIT		BIT(1)
#define VADP_TAPER_TIMER_EN_BIT				BIT(0)

#define USBIN_OPTIONS_2_CFG				0x363
#define WIPWR_RST_EUD_CFG_BIT				BIT(7)
#define SWITCHER_START_CFG_BIT				BIT(6)
#define DCD_TIMEOUT_SEL_BIT				BIT(5)
#define OCD_CURRENT_SEL_BIT				BIT(4)
#define SLOW_PLUGIN_TIMER_EN_CFG_BIT			BIT(3)
#define FLOAT_OPTIONS_MASK				GENMASK(2, 0)
#define FLOAT_DIS_CHGING_CFG_BIT			BIT(2)
#define SUSPEND_FLOAT_CFG_BIT				BIT(1)
#define FORCE_FLOAT_SDP_CFG_BIT				BIT(0)

#define TAPER_TIMER_SEL_CFG				0x364
#define TYPEC_SPARE_CFG_BIT				BIT(7)
#define TYPEC_DRP_DFP_TIME_CFG_BIT			BIT(5)
#define TAPER_TIMER_SEL_MASK				GENMASK(1, 0)

#define USBIN_LOAD_CFG					0x365
#define USBIN_OV_CH_LOAD_OPTION_BIT			BIT(7)
#define ICL_OVERRIDE_AFTER_APSD_BIT			BIT(4)
/* Undocumented, set together with the collapse response */
#define USBIN_LOAD_COLLAPSE_CFG_MASK			GENMASK(1, 0)

#define USBIN_ICL_OPTIONS				0x366
#define CFG_USB3P0_SEL_BIT				BIT(2)
#define USB51_MODE_BIT					BIT(1)
#define USBIN_MODE_CHG_BIT				BIT(0)

#define TYPE_C_INTRPT_ENB_SOFTWARE_CTRL			0x368
#define EXIT_SNK_BASED_ON_CC_BIT			BIT(7)
#define VCONN_EN_ORIENTATION_BIT			BIT(6)
#define TYPEC_VCONN_OVERCURR_INT_EN_BIT			BIT(5)
#define VCONN_EN_SRC_BIT				BIT(4)
#define VCONN_EN_VALUE_BIT				BIT(3)
#define TYPEC_POWER_ROLE_CMD_MASK			GENMASK(2, 0)
#define UFP_EN_CMD_BIT					BIT(2)
#define DFP_EN_CMD_BIT					BIT(1)
#define TYPEC_DISABLE_CMD_BIT				BIT(0)

#define USBIN_CURRENT_LIMIT_CFG				0x370
#define USBIN_CURRENT_LIMIT_MASK			GENMASK(7, 0)

#define USBIN_AICL_OPTIONS_CFG				0x380
#define SUSPEND_ON_COLLAPSE_USBIN_BIT			BIT(7)
#define USBIN_AICL_HDC_EN_BIT				BIT(6)
#define USBIN_AICL_START_AT_MAX_BIT			BIT(5)
#define USBIN_AICL_RERUN_EN_BIT				BIT(4)
#define USBIN_AICL_ADC_EN_BIT				BIT(3)
#define USBIN_AICL_EN_BIT				BIT(2)
#define USBIN_HV_COLLAPSE_RESPONSE_BIT			BIT(1)
#define USBIN_LV_COLLAPSE_RESPONSE_BIT			BIT(0)

#define USBIN_5V_AICL_THRESHOLD_CFG			0x381
#define USBIN_5V_AICL_THRESHOLD_CFG_MASK		GENMASK(2, 0)

#define USBIN_CONT_AICL_THRESHOLD_CFG			0x384
#define USBIN_CONT_AICL_THRESHOLD_CFG_MASK		GENMASK(5, 0)

#define DC_ENG_SSUPPLY_CFG2				0x4C1
#define ENG_SSUPPLY_IVREF_OTG_SS_MASK			GENMASK(2, 0)
#define OTG_SS_SLOW					0x3

#define DCIN_AICL_REF_SEL_CFG				0x481
#define DCIN_CONT_AICL_THRESHOLD_CFG_MASK		GENMASK(5, 0)

#define WI_PWR_OPTIONS					0x495
#define CHG_OK_BIT					BIT(7)
#define WIPWR_UVLO_IRQ_OPT_BIT				BIT(6)
#define BUCK_HOLDOFF_ENABLE_BIT				BIT(5)
#define CHG_OK_HW_SW_SELECT_BIT				BIT(4)
#define WIPWR_RST_ENABLE_BIT				BIT(3)
#define DCIN_WIPWR_IRQ_SELECT_BIT			BIT(2)
#define AICL_SWITCH_ENABLE_BIT				BIT(1)
#define ZIN_ICL_ENABLE_BIT				BIT(0)

#define ICL_STATUS					0x607
#define INPUT_CURRENT_LIMIT_MASK			GENMASK(7, 0)

#define POWER_PATH_STATUS				0x60B
#define P_PATH_INPUT_SS_DONE_BIT			BIT(7)
#define P_PATH_USBIN_SUSPEND_STS_BIT			BIT(6)
#define P_PATH_DCIN_SUSPEND_STS_BIT			BIT(5)
#define P_PATH_USE_USBIN_BIT				BIT(4)
#define P_PATH_USE_DCIN_BIT				BIT(3)
#define P_PATH_POWER_PATH_MASK				GENMASK(2, 1)
#define P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT		BIT(0)

#define BARK_BITE_WDOG_PET				0x643
#define BARK_BITE_WDOG_PET_BIT				BIT(0)

#define WD_CFG						0x651
#define WATCHDOG_TRIGGER_AFP_EN_BIT			BIT(7)
#define BARK_WDOG_INT_EN_BIT				BIT(6)
#define BITE_WDOG_INT_EN_BIT				BIT(5)
#define SFT_AFTER_WDOG_IRQ_MASK				GENMASK(4, 3)
#define WDOG_IRQ_SFT_BIT				BIT(2)
#define WDOG_TIMER_EN_ON_PLUGIN_BIT			BIT(1)
#define WDOG_TIMER_EN_BIT				BIT(0)

#define SNARL_BARK_BITE_WD_CFG				0x653
#define BITE_WDOG_DISABLE_CHARGING_CFG_BIT		BIT(7)
#define SNARL_WDOG_TIMEOUT_MASK				GENMASK(6, 4)
#define BARK_WDOG_TIMEOUT_MASK				GENMASK(3, 2)
#define BITE_WDOG_TIMEOUT_MASK				GENMASK(1, 0)

#define AICL_RERUN_TIME_CFG				0x661
#define AICL_RERUN_TIME_MASK				GENMASK(1, 0)

#define STAT_CFG					0x690
#define STAT_SW_OVERRIDE_VALUE_BIT			BIT(7)
#define STAT_SW_OVERRIDE_CFG_BIT			BIT(6)
#define STAT_PARALLEL_OFF_DG_CFG_MASK			GENMASK(5, 4)
#define STAT_POLARITY_CFG_BIT				BIT(3)
#define STAT_PARALLEL_CFG_BIT				BIT(2)
#define STAT_FUNCTION_CFG_BIT				BIT(1)
#define STAT_IRQ_PULSING_EN_BIT				BIT(0)

/*
 * APSD runs by itself on every plug-in and needs about a second. Poll for
 * its result and restart it once if it has not finished in time.
 */
#define APSD_POLL_MS					250
#define APSD_TIMEOUT_MS					5000

#define SDP_CURRENT_UA					500000
#define CDP_CURRENT_UA					1500000
#define DCP_CURRENT_UA					1500000
/* Type-C Rp 3.0 A advertisement */
#define TYPEC_3A_CURRENT_UA				3000000
/* Highest current a Type-C or USB PD source provides at 5 V */
#define USBIN_CURRENT_MAX_UA				3000000

/* pmi8998 registers represent current in increments of 1/40th of an amp */
#define CURRENT_SCALE_FACTOR				25000
#define SMB2_FLOAT_VOLTAGE_MIN_UV			3487500
#define SMB2_FLOAT_VOLTAGE_MAX_UV			4920000
#define SMB2_FLOAT_VOLTAGE_STEP_UV			7500

/* Battery temperature guard, temperatures in 0.1 degree Celsius */
#define SMB_GUARD_PERIOD_MS				10000
#define SMB_GUARD_HYST					20
#define SMB_GUARD_SLEEP_MARGIN				10
/* Anything outside is a broken gauge, not a battery temperature */
#define SMB_GUARD_TEMP_MIN				(-400)
#define SMB_GUARD_TEMP_MAX				1000
/* Checks during system sleep, while charging and while charging is off */
#define SMB_GUARD_SLEEP_CHARGING_S			60
#define SMB_GUARD_SLEEP_IDLE_S				900
/* Battery voltage above the charge voltage of its zone, and back */
#define SMB_GUARD_VBAT_OVER_UV				18000
#define SMB_GUARD_VBAT_UNDER_UV				100000
#define SMB_GUARD_VBAT_COUNT				3
/* Input voltage a 5 V source never reaches, and back */
#define SMB_GUARD_VBUS_MAX_UV				5800000
#define SMB_GUARD_VBUS_OK_UV				5700000
/* Capacity in percent charging starts again below the end threshold */
#define SMB_THRESHOLD_HYST				5
#define SMB_GUARD_CHARGE_TIME_S				(10 * 3600)
/* Charge current taken away per cooling state, and what is always left */
#define SMB_COOLING_STEP_UA				250000
#define SMB_COOLING_MIN_UA				500000
/* Time to detect the source before the system may sleep again */
#define SMB_PLUGIN_AWAKE_MS				5000

/* Direct charging: input voltage at which it ends */
#define DIRECT_VBUS_MAX_UV				5500000
/* ... and below which the port is taken as unplugged after it */
#define DIRECT_VBUS_PRESENT_UV				2500000
#define DIRECT_REVERSE_BOOST_SUSPEND_MS			1000
/* ... and how often and when to look again for a source found to be an SDP */
#define DIRECT_APSD_RETRIES				5
#define DIRECT_APSD_RETRY_MS				3000
/* clang-format on */

enum smb_apsd_state {
	SMB_APSD_WAIT,		/* waiting for the run started by the plug-in */
	SMB_APSD_RERUN,		/* waiting for our restart */
	SMB_APSD_TIMEOUT,	/* no result, using the SDP limit */
};

/* chip->events */
#define SMB_EVENT_PLUGIN				0
#define SMB_EVENT_DIRECT_END				1

enum charger_status {
	TRICKLE_CHARGE = 0,
	PRE_CHARGE,
	FAST_CHARGE,
	FULLON_CHARGE,
	TAPER_CHARGE,
	TERMINATE_CHARGE,
	INHIBIT_CHARGE,
	DISABLE_CHARGE,
};

/*
 * Reasons to keep the battery from being charged. The input stays on and
 * supplies the system.
 */
enum smb_hold {
	SMB_HOLD_TEMP,		/* temperature unknown, or not in a charging zone */
	SMB_HOLD_VBAT,		/* battery voltage above the limit of the zone */
	SMB_HOLD_VBUS,		/* input voltage too high */
	SMB_HOLD_TIMEOUT,	/* charging took too long, until the next plug-in */
	SMB_HOLD_THRESHOLD,	/* charged up to the end threshold */
	SMB_HOLD_SLEEP,		/* nothing to charge or no way to wake up */
	SMB_HOLD_COUNT
};

static const char * const smb_hold_name[SMB_HOLD_COUNT] = {
	[SMB_HOLD_TEMP] = "battery temperature",
	[SMB_HOLD_VBAT] = "battery voltage",
	[SMB_HOLD_VBUS] = "input voltage",
	[SMB_HOLD_TIMEOUT] = "charging time",
	[SMB_HOLD_THRESHOLD] = "charge threshold",
	[SMB_HOLD_SLEEP] = "system sleep",
};

/**
 * struct smb_zone - charge limits of a battery temperature zone
 * @temp_min:	Lower boundary in 0.1 degree Celsius, the upper one is the next zone
 * @current_ua:	Charge current, 0 if the battery must not be charged
 * @voltage_uv:	Charge voltage
 */
struct smb_zone {
	int temp_min;
	u32 current_ua;
	u32 voltage_uv;
};

/* What the guard decides on; taken without the guard lock held */
struct smb_guard_sample {
	bool present;
	bool gauge_ok;
	int temp;
	int capacity;
	int vbat_uv;
	int vbus_uv;
};

struct smb_init_register {
	u16 addr;
	u8 mask;
	u8 val;
};

/*
 * While a source charges the battery directly, VBUS follows the battery
 * voltage. Suspend the input on this collapse instead of searching for a new
 * input current limit again and again.
 */
static const struct smb_init_register smb_direct_charge_seq[] = {
	{ .addr = USBIN_5V_AICL_THRESHOLD_CFG,
	  .mask = USBIN_5V_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	{ .addr = USBIN_CONT_AICL_THRESHOLD_CFG,
	  .mask = USBIN_CONT_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	{ .addr = USBIN_AICL_OPTIONS_CFG,
	  .mask = SUSPEND_ON_COLLAPSE_USBIN_BIT | USBIN_AICL_RERUN_EN_BIT |
		  USBIN_HV_COLLAPSE_RESPONSE_BIT |
		  USBIN_LV_COLLAPSE_RESPONSE_BIT,
	  .val = SUSPEND_ON_COLLAPSE_USBIN_BIT |
		 USBIN_HV_COLLAPSE_RESPONSE_BIT |
		 USBIN_LV_COLLAPSE_RESPONSE_BIT },
	{ .addr = USBIN_LOAD_CFG,
	  .mask = USBIN_LOAD_COLLAPSE_CFG_MASK,
	  .val = USBIN_LOAD_COLLAPSE_CFG_MASK },
	/* Last: the battery is no longer charged from here on */
	{ .addr = CHARGING_ENABLE_CMD,
	  .mask = CHARGING_ENABLE_CMD_BIT,
	  .val = 0 },
};

/**
 * struct smb_chip - smb chip structure
 * @dev:		Device reference for power_supply
 * @name:		The platform device name
 * @base:		Base address for smb registers
 * @regmap:		Register map
 * @batt_info:		Battery data from DT
 * @initial_charge_enable: Charging enable state before hardware setup
 * @status_change_work: Worker to handle plug/unplug events
 * @events:		Events for the worker (SMB_EVENT_*)
 * @apsd_state:		APSD progress since the last plug event
 * @apsd_start:		Start of the current APSD wait, in jiffies
 * @apsd_retries:	Further APSD runs for a source found to be an SDP
 * @cable_irq:		USB plugin IRQ
 * @wakeup_enabled:	If the cable IRQ will cause a wakeup
 * @usb_in_i_chan:	USB_IN current measurement channel
 * @usb_in_v_chan:	USB_IN voltage measurement channel
 * @chg_psy:		Charger power supply instance
 * @typec_port:		A Type-C port driver owns the Type-C block
 * @dcp_current_ua:	Input current limit at a dedicated charger
 * @gauge:		Battery gauge the temperature is read from
 * @zones:		Charge limits by battery temperature, NULL without a guard
 * @num_zones:		Number of @zones, the first one is below all boundaries
 * @idle_limits:	Lowest limits of all zones, for a battery nobody watches
 * @guard_ready:	The guard may touch the hardware
 * @guard_work:		Periodic run of the guard
 * @guard_alarm:	Next check while the system sleeps
 * @guard_lock:		Protects the members below and the registers they set
 * @zone:		Current zone, -1 if the battery temperature is unknown
 * @holds:		Reasons not to charge, BIT(enum smb_hold)
 * @charging:		Charging is enabled
 * @vbat_over:		Checks in a row that found the battery voltage too high
 * @charge_start:	Boot time when charging started, 0 if not charging
 * @start_threshold:	Charge below this capacity in percent, 0 to follow
 *			@end_threshold
 * @end_threshold:	Charge up to this capacity in percent
 * @max_current_ua:	Highest charge current of all zones
 * @cooling_state:	State set by the thermal framework
 * @direct_charge:	The battery is charged past this charger, which leaves the
 *			registers of smb_direct_charge_seq, the charge limits and
 *			the input current limit alone. Written under @guard_lock.
 * @direct_saved:	Registers of smb_direct_charge_seq before direct charging
 */
struct smb_chip {
	struct device *dev;
	const char *name;
	unsigned int base;
	struct regmap *regmap;
	struct power_supply_battery_info *batt_info;
	u8 initial_charge_enable;

	struct delayed_work status_change_work;
	unsigned long events;
	enum smb_apsd_state apsd_state;
	unsigned long apsd_start;
	unsigned int apsd_retries;
	int cable_irq;
	bool wakeup_enabled;

	struct iio_channel *usb_in_i_chan;
	struct iio_channel *usb_in_v_chan;

	struct power_supply *chg_psy;

	bool typec_port;
	u32 dcp_current_ua;

	struct power_supply *gauge;
	struct smb_zone *zones;
	int num_zones;
	struct smb_zone idle_limits;
	bool guard_ready;
	struct delayed_work guard_work;
	struct alarm guard_alarm;
	struct mutex guard_lock;
	int zone;
	unsigned long holds;
	bool charging;
	unsigned int vbat_over;
	time64_t charge_start;
	int start_threshold;
	int end_threshold;
	u32 max_current_ua;
	unsigned long cooling_state;

	bool direct_charge;
	u8 direct_saved[ARRAY_SIZE(smb_direct_charge_seq)];
};

static enum power_supply_property smb_properties[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static int smb_get_prop_usb_online(struct smb_chip *chip, int *val)
{
	unsigned int stat;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + POWER_PATH_STATUS, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read power path status: %d\n", rc);
		return rc;
	}

	*val = (stat & P_PATH_USE_USBIN_BIT) &&
	       (stat & P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT);
	return 0;
}

/* VBUS is there, also while the input is suspended */
static int smb_get_prop_usb_present(struct smb_chip *chip, int *val)
{
	unsigned int stat;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + INT_RT_STS, &stat);
	if (rc < 0)
		return rc;

	*val = !!(stat & USBIN_PLUGIN_RT_STS_BIT);
	return 0;
}

/*
 * Qualcomm "automatic power source detection" aka APSD
 * tells us what type of charger we're connected to.
 */
static int smb_apsd_get_charger_type(struct smb_chip *chip, int *val)
{
	unsigned int apsd_stat, stat;
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		return rc;
	}

	rc = regmap_read(chip->regmap, chip->base + APSD_STATUS, &apsd_stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd status, rc = %d", rc);
		return rc;
	}
	if (!(apsd_stat & APSD_DTC_STATUS_DONE_BIT)) {
		dev_dbg(chip->dev, "Apsd not ready");
		return -EAGAIN;
	}

	rc = regmap_read(chip->regmap, chip->base + APSD_RESULT_STATUS, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd result, rc = %d", rc);
		return rc;
	}

	stat &= APSD_RESULT_STATUS_MASK;

	if (stat & CDP_CHARGER_BIT)
		*val = POWER_SUPPLY_USB_TYPE_CDP;
	else if (stat & (DCP_CHARGER_BIT | OCP_CHARGER_BIT | FLOAT_CHARGER_BIT))
		*val = POWER_SUPPLY_USB_TYPE_DCP;
	else /* SDP_CHARGER_BIT (or others) */
		*val = POWER_SUPPLY_USB_TYPE_SDP;

	return 0;
}

static int smb_get_prop_status(struct smb_chip *chip, int *val)
{
	unsigned char stat[2];
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return rc;
	}

	rc = regmap_bulk_read(chip->regmap,
			      chip->base + BATTERY_CHARGER_STATUS_1, &stat, 2);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read charging status ret=%d\n",
			rc);
		return rc;
	}

	if (stat[1] & CHARGER_ERROR_STATUS_BAT_OV_BIT) {
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}

	stat[0] = stat[0] & BATTERY_CHARGER_STATUS_MASK;

	switch (stat[0]) {
	case TRICKLE_CHARGE:
	case PRE_CHARGE:
	case FAST_CHARGE:
	case FULLON_CHARGE:
	case TAPER_CHARGE:
		*val = POWER_SUPPLY_STATUS_CHARGING;
		return rc;
	case DISABLE_CHARGE:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return rc;
	case TERMINATE_CHARGE:
	case INHIBIT_CHARGE:
		*val = POWER_SUPPLY_STATUS_FULL;
		return rc;
	default:
		*val = POWER_SUPPLY_STATUS_UNKNOWN;
		return rc;
	}
}

/*
 * The input current limit set for the attached source. ICL_STATUS holds what
 * AICL currently allows below it; with the periodic AICL rerun it restarts
 * from 0 every few seconds on a source that cannot deliver the full limit.
 */
static inline int smb_get_current_limit(struct smb_chip *chip,
					 unsigned int *val)
{
	int rc = regmap_read(chip->regmap,
			     chip->base + USBIN_CURRENT_LIMIT_CFG, val);

	if (rc >= 0)
		*val *= CURRENT_SCALE_FACTOR;
	return rc;
}

static int smb_set_current_limit(struct smb_chip *chip, unsigned int val)
{
	unsigned char val_raw;

	if (val > 4800000) {
		dev_err(chip->dev,
			"Can't set current limit higher than 4800000uA");
		return -EINVAL;
	}
	val_raw = val / CURRENT_SCALE_FACTOR;

	return regmap_write(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			    val_raw);
}

/*
 * Returns true while the worker keeps waiting for APSD. Restarting APSD on
 * every poll would keep it from ever finishing, so it is restarted once per
 * plug-in, after APSD_TIMEOUT_MS without a result.
 */
static bool smb_apsd_wait(struct smb_chip *chip)
{
	unsigned long timeout = chip->apsd_start +
				msecs_to_jiffies(APSD_TIMEOUT_MS);

	switch (chip->apsd_state) {
	case SMB_APSD_WAIT:
		if (time_before(jiffies, timeout))
			break;

		dev_dbg(chip->dev, "APSD has no result, rerunning it\n");
		regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
				   APSD_RERUN_BIT, APSD_RERUN_BIT);
		chip->apsd_state = SMB_APSD_RERUN;
		chip->apsd_start = jiffies;
		break;
	case SMB_APSD_RERUN:
		if (time_before(jiffies, timeout))
			break;

		dev_warn(chip->dev, "APSD has no result, using the SDP limit\n");
		chip->apsd_state = SMB_APSD_TIMEOUT;
		return false;
	case SMB_APSD_TIMEOUT:
		return false;
	}

	schedule_delayed_work(&chip->status_change_work,
			      msecs_to_jiffies(APSD_POLL_MS));
	return true;
}

/*
 * An adapter that has just charged the battery directly is no SDP, but it can
 * take some time to look like a dedicated charger again. Returns true if APSD
 * has been restarted.
 */
static bool smb_apsd_retry(struct smb_chip *chip, int charger_type)
{
	unsigned long next = chip->apsd_start +
			     msecs_to_jiffies(DIRECT_APSD_RETRY_MS);

	if (charger_type != POWER_SUPPLY_USB_TYPE_SDP)
		chip->apsd_retries = 0;
	if (!chip->apsd_retries)
		return false;

	if (time_before(jiffies, next)) {
		schedule_delayed_work(&chip->status_change_work, next - jiffies);
		return false;
	}

	dev_dbg(chip->dev, "SDP after direct charging, rerunning APSD\n");
	chip->apsd_retries--;
	chip->apsd_state = SMB_APSD_WAIT;
	chip->apsd_start = jiffies;
	regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
			   APSD_RERUN_BIT, APSD_RERUN_BIT);
	schedule_delayed_work(&chip->status_change_work,
			      msecs_to_jiffies(APSD_POLL_MS));

	return true;
}

/*
 * A Type-C port linked through "power-supplies" reports the current its
 * partner offers: the USB PD contract current, or the Rp advertisement
 * (0 for USB default power) when there is no contract.
 */
static void smb_get_typec_current(struct smb_chip *chip, int *current_ua,
				  bool *pd_contract)
{
	union power_supply_propval val;

	*current_ua = 0;
	*pd_contract = false;

	if (power_supply_get_property_from_supplier(chip->chg_psy,
						    POWER_SUPPLY_PROP_ONLINE,
						    &val) || !val.intval)
		return;

	if (!power_supply_get_property_from_supplier(chip->chg_psy,
						     POWER_SUPPLY_PROP_CURRENT_MAX,
						     &val))
		*current_ua = val.intval;

	if (!power_supply_get_property_from_supplier(chip->chg_psy,
						     POWER_SUPPLY_PROP_USB_TYPE,
						     &val))
		*pd_contract = val.intval == POWER_SUPPLY_USB_TYPE_PD ||
			       val.intval == POWER_SUPPLY_USB_TYPE_PD_PPS ||
			       val.intval == POWER_SUPPLY_USB_TYPE_PD_SPR_AVS ||
			       val.intval == POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS;
}

/*
 * Input current limit for the attached source:
 *  - USB PD contract: the contract current,
 *  - SDP: USB 2.0 default; CDP: 1.5 A (BC 1.2),
 *  - DCP: the limit of the board (1.5 A by default); proprietary and floating
 *    data lines, which also count as DCP: 1.5 A,
 *  - either of them: 3 A when the Type-C source advertises 3 A with Rp.
 * Rp is not taken for SDP and CDP: a USB-A host port behind a legacy cable
 * cannot provide more than BC 1.2 allows. Behind a legacy cable (USB-A to
 * USB-C) the Rp comes from the cable, not from the source, so it is not taken
 * for a DCP either.
 */
static unsigned int smb_input_current_limit(struct smb_chip *chip,
					    int charger_type)
{
	unsigned int stat5 = 0, apsd = 0;
	bool pd_contract;
	bool legacy;
	int typec_ua;

	smb_get_typec_current(chip, &typec_ua, &pd_contract);

	regmap_read(chip->regmap, chip->base + TYPE_C_STATUS_5, &stat5);
	legacy = stat5 & (TYPEC_LEGACY_CABLE_STATUS_BIT |
			  TYPEC_NONCOMP_LEGACY_CABLE_STATUS_BIT);

	dev_dbg(chip->dev, "usb type %d, Type-C %d uA%s%s\n", charger_type,
		typec_ua, pd_contract ? " (PD contract)" : "",
		legacy ? " (legacy cable)" : "");

	if (pd_contract && typec_ua > 0)
		return min(typec_ua, USBIN_CURRENT_MAX_UA);

	switch (charger_type) {
	case POWER_SUPPLY_USB_TYPE_CDP:
		return CDP_CURRENT_UA;
	case POWER_SUPPLY_USB_TYPE_DCP:
		if (!legacy && typec_ua >= TYPEC_3A_CURRENT_UA)
			return TYPEC_3A_CURRENT_UA;
		regmap_read(chip->regmap, chip->base + APSD_RESULT_STATUS, &apsd);
		return apsd & DCP_CHARGER_BIT ? chip->dcp_current_ua :
						DCP_CURRENT_UA;
	case POWER_SUPPLY_USB_TYPE_SDP:
	default:
		return SDP_CURRENT_UA;
	}
}

/*
 * Battery temperature guard
 *
 * The charge current and voltage follow the battery temperature reported by
 * the gauge. The battery is only charged while the guard has a valid
 * temperature inside a zone that allows it: charging is off without a gauge,
 * without a cable and until the first check.
 */
static bool smb_usb_present(struct smb_chip *chip)
{
	int present;

	/* VBUS can drop below the plug-in threshold then */
	if (READ_ONCE(chip->direct_charge))
		return true;

	return !smb_get_prop_usb_present(chip, &present) && present;
}

static void smb_guard_sample(struct smb_chip *chip,
			     struct smb_guard_sample *s)
{
	union power_supply_propval temp, vbat, capacity;

	memset(s, 0, sizeof(*s));

	s->present = smb_usb_present(chip);
	if (!s->present)
		return;

	if (!power_supply_get_property(chip->gauge, POWER_SUPPLY_PROP_TEMP,
				       &temp) &&
	    !power_supply_get_property(chip->gauge,
				       POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbat) &&
	    !power_supply_get_property(chip->gauge, POWER_SUPPLY_PROP_CAPACITY,
				       &capacity) &&
	    temp.intval >= SMB_GUARD_TEMP_MIN &&
	    temp.intval <= SMB_GUARD_TEMP_MAX) {
		s->gauge_ok = true;
		s->temp = temp.intval;
		s->vbat_uv = vbat.intval;
		s->capacity = capacity.intval;
	}

	/* The hardware has its own overvoltage lockout, so a failure is fine */
	if (iio_read_channel_processed(chip->usb_in_v_chan, &s->vbus_uv) < 0)
		s->vbus_uv = 0;
}

static int smb_guard_find_zone(struct smb_chip *chip, int temp)
{
	int i = chip->num_zones - 1;

	while (i > 0 && temp < chip->zones[i].temp_min)
		i--;

	return i;
}

static bool smb_zone_allows_more(const struct smb_zone *a,
				 const struct smb_zone *b)
{
	return a->current_ua > b->current_ua || a->voltage_uv > b->voltage_uv;
}

/*
 * A zone that allows less is entered at once, one that allows more only when
 * the temperature is SMB_GUARD_HYST inside it. Before system sleep the zone
 * across a close boundary counts if it allows less, as the next check is far
 * away.
 */
static int smb_guard_next_zone(struct smb_chip *chip, int temp, bool sleep)
{
	int zone = smb_guard_find_zone(chip, temp);
	int near, i;

	if (sleep) {
		for (i = -1; i <= 1; i += 2) {
			near = smb_guard_find_zone(chip, temp +
						   i * SMB_GUARD_SLEEP_MARGIN);
			if (smb_zone_allows_more(&chip->zones[zone],
						 &chip->zones[near]))
				zone = near;
		}
	}

	if (chip->zone < 0 || zone == chip->zone ||
	    !smb_zone_allows_more(&chip->zones[zone], &chip->zones[chip->zone]))
		return zone;

	/* What the temperature came through, but not beyond where it started */
	if (zone > chip->zone)
		near = max(smb_guard_find_zone(chip, temp - SMB_GUARD_HYST),
			   chip->zone);
	else
		near = min(smb_guard_find_zone(chip, temp + SMB_GUARD_HYST),
			   chip->zone);

	return smb_zone_allows_more(&chip->zones[zone], &chip->zones[near]) ?
	       near : zone;
}

static void smb_guard_set_hold(struct smb_chip *chip, enum smb_hold hold,
			       bool on)
{
	__assign_bit(hold, &chip->holds, on);
}

/*
 * Charging stops at the end threshold and starts again below the start
 * threshold, or SMB_THRESHOLD_HYST below the end if none is set. A cable that
 * is plugged in between the two does not start charging if a start threshold
 * is set.
 */
static void smb_guard_check_thresholds(struct smb_chip *chip, int capacity)
{
	int start = chip->start_threshold ?:
		    max(chip->end_threshold - SMB_THRESHOLD_HYST, 1);

	if (chip->end_threshold >= 100 || capacity < start)
		smb_guard_set_hold(chip, SMB_HOLD_THRESHOLD, false);
	else if (capacity >= chip->end_threshold)
		smb_guard_set_hold(chip, SMB_HOLD_THRESHOLD, true);
}

static void smb_guard_check_holds(struct smb_chip *chip,
				  const struct smb_guard_sample *s, bool sleep)
{
	int status = POWER_SUPPLY_STATUS_UNKNOWN;
	time64_t now = ktime_get_boottime_seconds();
	const struct smb_zone *zone;
	int old_zone = chip->zone;

	if (!s->present) {
		chip->zone = -1;
		/* Until the first check with a cable */
		chip->holds = chip->start_threshold ? BIT(SMB_HOLD_THRESHOLD) : 0;
		chip->vbat_over = 0;
		chip->charge_start = 0;
		return;
	}

	chip->zone = s->gauge_ok ? smb_guard_next_zone(chip, s->temp, sleep) : -1;
	zone = chip->zone < 0 ? &chip->zones[0] : &chip->zones[chip->zone];
	smb_guard_set_hold(chip, SMB_HOLD_TEMP, !zone->current_ua);

	if (chip->zone != old_zone) {
		chip->vbat_over = 0;
		smb_guard_set_hold(chip, SMB_HOLD_VBAT, false);
	}
	if (zone->current_ua) {
		if (s->vbat_uv < zone->voltage_uv + SMB_GUARD_VBAT_OVER_UV)
			chip->vbat_over = 0;
		else if (chip->vbat_over < SMB_GUARD_VBAT_COUNT)
			chip->vbat_over++;

		if (chip->vbat_over == SMB_GUARD_VBAT_COUNT)
			smb_guard_set_hold(chip, SMB_HOLD_VBAT, true);
		else if (s->vbat_uv < zone->voltage_uv - SMB_GUARD_VBAT_UNDER_UV)
			smb_guard_set_hold(chip, SMB_HOLD_VBAT, false);
	}

	if (s->gauge_ok)
		smb_guard_check_thresholds(chip, s->capacity);

	if (s->vbus_uv > SMB_GUARD_VBUS_MAX_UV)
		smb_guard_set_hold(chip, SMB_HOLD_VBUS, true);
	else if (s->vbus_uv < SMB_GUARD_VBUS_OK_UV)
		smb_guard_set_hold(chip, SMB_HOLD_VBUS, false);

	smb_get_prop_status(chip, &status);
	if (status != POWER_SUPPLY_STATUS_CHARGING)
		chip->charge_start = 0;
	else if (!chip->charge_start)
		chip->charge_start = now;
	else if (now - chip->charge_start >= SMB_GUARD_CHARGE_TIME_S)
		smb_guard_set_hold(chip, SMB_HOLD_TIMEOUT, true);

	/* A full battery would start to recharge unwatched */
	smb_guard_set_hold(chip, SMB_HOLD_SLEEP,
			   sleep && (status == POWER_SUPPLY_STATUS_FULL ||
				     !alarmtimer_get_rtcdev()));
}

/* Returns 1 if the register had to be changed */
static int smb_guard_write(struct smb_chip *chip, u16 reg, u8 mask, u8 val)
{
	bool changed;
	int rc;

	rc = regmap_update_bits_check(chip->regmap, chip->base + reg, mask, val,
				      &changed);
	return rc < 0 ? rc : changed;
}

static int smb_guard_set_charging(struct smb_chip *chip, bool on)
{
	return smb_guard_write(chip, CHARGING_ENABLE_CMD,
			       CHARGING_ENABLE_CMD_BIT,
			       on ? CHARGING_ENABLE_CMD_BIT : 0);
}

static int smb_guard_set_limits(struct smb_chip *chip,
				const struct smb_zone *limits)
{
	int current_rc, voltage_rc;

	current_rc = smb_guard_write(chip, FAST_CHARGE_CURRENT_CFG,
				     FAST_CHARGE_CURRENT_SETTING_MASK,
				     limits->current_ua / CURRENT_SCALE_FACTOR);
	voltage_rc = smb_guard_write(chip, FLOAT_VOLTAGE_CFG,
				     FLOAT_VOLTAGE_SETTING_MASK,
				     (limits->voltage_uv -
				      SMB2_FLOAT_VOLTAGE_MIN_UV) /
				     SMB2_FLOAT_VOLTAGE_STEP_UV);
	if (current_rc < 0)
		return current_rc;
	if (voltage_rc < 0)
		return voltage_rc;
	return current_rc || voltage_rc;
}

/* The limits of the current zone, with the charge current the cooling leaves */
static struct smb_zone smb_guard_limits(struct smb_chip *chip)
{
	struct smb_zone limits = chip->zones[chip->zone];
	u32 cooled_ua = chip->max_current_ua -
			chip->cooling_state * SMB_COOLING_STEP_UA;

	limits.current_ua = min(limits.current_ua, cooled_ua);

	return limits;
}

/*
 * Bring the hardware in line with the zone and the holds. This runs on every
 * check, so a register that changed behind the driver is restored. During
 * direct charging the holds only count for smb_direct_charge_check().
 */
static int smb_guard_apply(struct smb_chip *chip, bool present, bool expected)
{
	bool on = present && !chip->holds;
	int src, limits, enable;
	struct smb_zone want;

	lockdep_assert_held(&chip->guard_lock);

	if (chip->direct_charge)
		return 0;

	if (!on) {
		enable = smb_guard_set_charging(chip, false);
		if (enable < 0)
			goto err;
		chip->charging = false;
		return 0;
	}

	/* The command bit only counts under software control */
	src = smb_guard_write(chip, CHGR_CFG2,
			      CHG_EN_SRC_BIT | CHG_EN_POLARITY_BIT, 0);
	if (src < 0) {
		enable = src;
		goto err;
	}

	want = smb_guard_limits(chip);
	limits = smb_guard_set_limits(chip, &want);
	if (limits < 0) {
		enable = limits;
		goto err;
	}

	enable = smb_guard_set_charging(chip, true);
	if (enable < 0)
		goto err;

	if (!expected && (src || limits || enable))
		dev_warn(chip->dev, "charge settings changed outside the driver, restored\n");

	chip->charging = true;
	return 0;

err:
	dev_err(chip->dev, "cannot set up charging: %d\n", enable);
	if (smb_guard_set_charging(chip, false) < 0)
		dev_err(chip->dev, "cannot disable charging\n");
	chip->charging = false;
	return enable;
}

static void smb_guard_log(struct smb_chip *chip,
			  const struct smb_guard_sample *s)
{
	struct smb_zone limits;
	unsigned int hold;

	if (!s->present) {
		dev_dbg(chip->dev, "no input, charging off\n");
	} else if (chip->holds) {
		hold = __ffs(chip->holds);
		if (s->gauge_ok)
			dev_info(chip->dev, "charging off (%s): battery %d mC, %d mV, %d %%\n",
				 smb_hold_name[hold], s->temp * 100,
				 s->vbat_uv / 1000, s->capacity);
		else
			dev_warn(chip->dev, "charging off: cannot read the battery gauge\n");
	} else if (chip->charging) {
		limits = smb_guard_limits(chip);
		dev_info(chip->dev, "charging with up to %u mA, %u mV: battery %d mC, %d mV, %d %%\n",
			 limits.current_ua / 1000, limits.voltage_uv / 1000,
			 s->temp * 100, s->vbat_uv / 1000, s->capacity);
	}
}

/* Returns true if a cable is plugged in and the guard has to keep running */
static bool smb_guard_run(struct smb_chip *chip, bool sleep)
{
	struct smb_guard_sample s;
	unsigned long holds;
	bool charging, changed;
	int zone;

	smb_guard_sample(chip, &s);

	mutex_lock(&chip->guard_lock);
	zone = chip->zone;
	holds = chip->holds;
	charging = chip->charging;

	smb_guard_check_holds(chip, &s, sleep);
	changed = zone != chip->zone || holds != chip->holds;
	smb_guard_apply(chip, s.present, changed || !charging);
	changed |= charging != chip->charging;
	/* Not worth a message or an event: nobody sees it before we wake up */
	if ((holds ^ chip->holds) == BIT(SMB_HOLD_SLEEP) && zone == chip->zone)
		changed = false;
	if (changed)
		smb_guard_log(chip, &s);
	mutex_unlock(&chip->guard_lock);

	if (changed) {
		power_supply_changed(chip->chg_psy);
		power_supply_changed(chip->gauge);
	}

	return s.present;
}

static void smb_guard_work(struct work_struct *work)
{
	struct smb_chip *chip = container_of(to_delayed_work(work),
					     struct smb_chip, guard_work);

	/*
	 * Freezable: the gauge cannot be read while the system suspends. An
	 * update queued in the meantime keeps its own delay.
	 */
	if (smb_guard_run(chip, false))
		queue_delayed_work(system_freezable_wq, &chip->guard_work,
				   msecs_to_jiffies(SMB_GUARD_PERIOD_MS));
}

static void smb_guard_kick(struct smb_chip *chip)
{
	/* Pairs with the release at the end of smb_probe() */
	if (smp_load_acquire(&chip->guard_ready))
		mod_delayed_work(system_freezable_wq, &chip->guard_work, 0);
}

/*
 * The charge thresholds belong to the battery, so they show up as properties
 * of the gauge.
 */
static const enum power_supply_property smb_battery_properties[] = {
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static int smb_battery_get_property(struct power_supply *psy,
				    const struct power_supply_ext *ext,
				    void *data, enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct smb_chip *chip = data;

	guard(mutex)(&chip->guard_lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = chip->start_threshold;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = chip->end_threshold;
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * User space sets the two thresholds one after the other in either order. A
 * value that crosses the other threshold therefore resets that one to its
 * default (start 0, end 100) instead of failing.
 */
static int smb_battery_set_property(struct power_supply *psy,
				    const struct power_supply_ext *ext,
				    void *data, enum power_supply_property psp,
				    const union power_supply_propval *val)
{
	struct smb_chip *chip = data;

	scoped_guard(mutex, &chip->guard_lock) {
		switch (psp) {
		case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
			if (val->intval < 0 || val->intval >= 100)
				return -EINVAL;
			chip->start_threshold = val->intval;
			if (chip->end_threshold <= chip->start_threshold)
				chip->end_threshold = 100;
			break;
		case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
			if (val->intval < 1 || val->intval > 100)
				return -EINVAL;
			chip->end_threshold = val->intval;
			if (chip->start_threshold >= chip->end_threshold)
				chip->start_threshold = 0;
			break;
		default:
			return -EINVAL;
		}
	}

	smb_guard_kick(chip);

	return 0;
}

static int smb_battery_property_is_writeable(struct power_supply *psy,
					     const struct power_supply_ext *ext,
					     void *data,
					     enum power_supply_property psp)
{
	return true;
}

static const struct power_supply_ext smb_battery_ext = {
	.name = "qcom-smbx-charger",
	.properties = smb_battery_properties,
	.num_properties = ARRAY_SIZE(smb_battery_properties),
	.get_property = smb_battery_get_property,
	.set_property = smb_battery_set_property,
	.property_is_writeable = smb_battery_property_is_writeable,
};

static void smb_battery_ext_unregister(void *data)
{
	struct smb_chip *chip = data;

	power_supply_unregister_extension(chip->gauge, &smb_battery_ext);
}

static int smb_battery_ext_register(struct smb_chip *chip)
{
	int rc;

	rc = power_supply_register_extension(chip->gauge, &smb_battery_ext,
					     chip->dev, chip);
	if (rc)
		return rc;

	return devm_add_action_or_reset(chip->dev, smb_battery_ext_unregister,
					chip);
}

static int smb_cooling_get_max(struct thermal_cooling_device *cdev,
			       unsigned long *state)
{
	struct smb_chip *chip = cdev->devdata;

	*state = 0;
	if (chip->max_current_ua > SMB_COOLING_MIN_UA)
		*state = (chip->max_current_ua - SMB_COOLING_MIN_UA) /
			 SMB_COOLING_STEP_UA;

	return 0;
}

static int smb_cooling_get_cur(struct thermal_cooling_device *cdev,
			       unsigned long *state)
{
	struct smb_chip *chip = cdev->devdata;

	*state = READ_ONCE(chip->cooling_state);

	return 0;
}

static int smb_cooling_set_cur(struct thermal_cooling_device *cdev,
			       unsigned long state)
{
	struct smb_chip *chip = cdev->devdata;
	unsigned long max;

	smb_cooling_get_max(cdev, &max);
	if (state > max)
		return -EINVAL;

	guard(mutex)(&chip->guard_lock);

	if (state == chip->cooling_state)
		return 0;

	WRITE_ONCE(chip->cooling_state, state);
	dev_dbg(chip->dev, "cooling state %lu\n", state);

	/* Otherwise the guard takes it when charging starts */
	if (!chip->charging)
		return 0;

	return smb_guard_apply(chip, true, true);
}

static const struct thermal_cooling_device_ops smb_cooling_ops = {
	.get_max_state = smb_cooling_get_max,
	.get_cur_state = smb_cooling_get_cur,
	.set_cur_state = smb_cooling_set_cur,
};

static int smb_cooling_init(struct smb_chip *chip)
{
	struct thermal_cooling_device *cdev;

	if (!device_property_present(chip->dev, "#cooling-cells"))
		return 0;

	cdev = devm_thermal_of_cooling_device_register(chip->dev, 0,
						       chip->chg_psy->desc->name,
						       chip, &smb_cooling_ops);

	return PTR_ERR_OR_ZERO(cdev);
}

/* The alarm only has to wake the system up, smb_resume() does the check */
static void smb_guard_alarm(struct alarm *alarm, ktime_t now)
{
}

static void smb_status_change_work(struct work_struct *work)
{
	unsigned int current_ua;
	int charger_type;
	int usb_online = 0;
	int rc;
	struct smb_chip *chip;

	chip = container_of(work, struct smb_chip, status_change_work.work);

	/* A supplier can queue the worker while the power supply registers */
	if (!READ_ONCE(chip->chg_psy))
		return;

	smb_guard_kick(chip);

	if (test_and_clear_bit(SMB_EVENT_PLUGIN, &chip->events)) {
		chip->apsd_state = SMB_APSD_WAIT;
		chip->apsd_start = jiffies;
		chip->apsd_retries = 0;
	}
	if (test_and_clear_bit(SMB_EVENT_DIRECT_END, &chip->events)) {
		chip->apsd_state = SMB_APSD_WAIT;
		chip->apsd_start = jiffies;
		chip->apsd_retries = DIRECT_APSD_RETRIES;
	}

	/* The end of direct charging queues the worker again */
	if (READ_ONCE(chip->direct_charge))
		return;

	smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online)
		return;

	rc = smb_apsd_get_charger_type(chip, &charger_type);
	if (rc == -EAGAIN) {
		if (smb_apsd_wait(chip))
			return;
		charger_type = POWER_SUPPLY_USB_TYPE_SDP;
	} else if (rc < 0) {
		dev_err(chip->dev, "get charger type failed: %d\n", rc);
		return;
	}
	if (smb_apsd_retry(chip, charger_type))
		return;

	current_ua = smb_input_current_limit(chip, charger_type);
	dev_dbg(chip->dev, "input current limit %u uA\n", current_ua);

	scoped_guard(mutex, &chip->guard_lock) {
		if (chip->direct_charge)
			return;
		smb_set_current_limit(chip, current_ua);
	}
	power_supply_changed(chip->chg_psy);
}

/* The input also supplies the system while the battery is not charged */
static int smb_get_iio_chan(struct smb_chip *chip, struct iio_channel *chan,
			     int *val)
{
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (rc < 0 || !usb_online) {
		*val = 0;
		return rc;
	}

	return iio_read_channel_processed(chan, val);
}

/* The guard knows the battery better than the charger does */
static bool smb_guard_get_health(struct smb_chip *chip, int *val)
{
	guard(mutex)(&chip->guard_lock);

	if (!chip->zones || !chip->holds)
		return false;

	if (test_bit(SMB_HOLD_TEMP, &chip->holds)) {
		if (chip->zone < 0)
			*val = POWER_SUPPLY_HEALTH_UNKNOWN;
		else if (chip->zone == 0)
			*val = POWER_SUPPLY_HEALTH_COLD;
		else
			*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	} else if (test_bit(SMB_HOLD_VBUS, &chip->holds)) {
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	} else if (test_bit(SMB_HOLD_TIMEOUT, &chip->holds)) {
		*val = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	} else {
		return false;
	}

	return true;
}

static int smb_get_prop_health(struct smb_chip *chip, int *val)
{
	int rc;
	unsigned int stat;

	if (smb_guard_get_health(chip, val))
		return 0;

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status rc=%d\n", rc);
		return rc;
	}

	if (stat & CHARGER_ERROR_STATUS_BAT_OV_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (stat & BAT_TEMP_STATUS_TOO_COLD_BIT)
		*val = POWER_SUPPLY_HEALTH_COLD;
	else if (stat & BAT_TEMP_STATUS_TOO_HOT_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (stat & BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_COOL;
	else if (stat & BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_WARM;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

/*
 * During direct charging the registers describe a charger that does nothing on
 * a suspended input. For everybody else it is the same dedicated charger as
 * before, and it charges the battery.
 */
static int smb_get_direct_property(struct smb_chip *chip,
				   enum power_supply_property psp, int *val)
{
	int present, rc;

	rc = smb_get_prop_usb_present(chip, &present);
	if (rc < 0)
		return rc;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		*val = present;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		*val = present ? POWER_SUPPLY_STATUS_CHARGING :
				 POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE:
		*val = present ? POWER_SUPPLY_USB_TYPE_DCP :
				 POWER_SUPPLY_USB_TYPE_UNKNOWN;
		return 0;
	default:
		return -EINVAL;
	}
}

static int smb_get_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Qualcomm";
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = chip->name;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_get_current_limit(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return smb_get_iio_chan(chip, chip->usb_in_i_chan,
					 &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return smb_get_iio_chan(chip, chip->usb_in_v_chan,
					 &val->intval);
	case POWER_SUPPLY_PROP_PRESENT:
		return smb_get_prop_usb_present(chip, &val->intval);
	case POWER_SUPPLY_PROP_ONLINE:
		if (READ_ONCE(chip->direct_charge))
			return smb_get_direct_property(chip, psp, &val->intval);
		return smb_get_prop_usb_online(chip, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		if (READ_ONCE(chip->direct_charge))
			return smb_get_direct_property(chip, psp, &val->intval);
		return smb_get_prop_status(chip, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return smb_get_prop_health(chip, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		if (READ_ONCE(chip->direct_charge))
			return smb_get_direct_property(chip, psp, &val->intval);
		return smb_apsd_get_charger_type(chip, &val->intval);
	default:
		dev_err(chip->dev, "invalid property: %d\n", psp);
		return -EINVAL;
	}
}

static int smb_set_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     const union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	guard(mutex)(&chip->guard_lock);
	if (chip->direct_charge)
		return -EBUSY;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		return regmap_update_bits(chip->regmap, chip->base + USBIN_CMD_IL,
					  USBIN_SUSPEND_BIT, !val->intval);
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_set_current_limit(chip, val->intval);
	default:
		dev_err(chip->dev, "No setter for property: %d\n", psp);
		return -EINVAL;
	}
}

static int smb_property_is_writable(struct power_supply *psy,
				     enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return 1;
	default:
		return 0;
	}
}

static struct smb_chip *smb_chip_from_psy(struct power_supply *psy)
{
	if (psy->desc->get_property != smb_get_property)
		return NULL;

	return power_supply_get_drvdata(psy);
}

/* Unlike the property this also measures while the charger is off */
static int smb_read_vbus(struct smb_chip *chip, int *uv)
{
	int rc = iio_read_channel_processed(chip->usb_in_v_chan, uv);

	return rc < 0 ? rc : 0;
}

/*
 * The guard keeps running during direct charging. Where it would charge with
 * less than the full current or not at all, direct charging is out of place.
 */
static int smb_direct_charge_check_guard(struct smb_chip *chip, int capacity)
{
	lockdep_assert_held(&chip->guard_lock);

	if (!chip->zones)
		return 0;
	if (chip->zone < 0)
		return -ENODATA;
	if (chip->holds || chip->cooling_state)
		return -EPERM;
	/* Regardless of the start threshold, and before the guard notices */
	if (chip->end_threshold < 100 && capacity >= chip->end_threshold)
		return -EPERM;

	return 0;
}

static int smb_direct_charge_check(struct smb_chip *chip, int capacity)
{
	unsigned int stat;
	int vbus_uv, rc;

	rc = smb_direct_charge_check_guard(chip, capacity);
	if (rc < 0)
		return rc;

	/* This port supplies VBUS */
	rc = regmap_read(chip->regmap, chip->base + CMD_OTG, &stat);
	if (rc < 0)
		return rc;
	if (stat & OTG_EN_BIT)
		return -EBUSY;

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			 &stat);
	if (rc < 0)
		return rc;
	if (stat & (CHARGER_ERROR_STATUS_BAT_OV_BIT |
		    CHARGER_ERROR_STATUS_BAT_TERM_MISSING_BIT))
		return -ERANGE;

	rc = regmap_read(chip->regmap, chip->base + INT_RT_STS, &stat);
	if (rc < 0)
		return rc;
	if (stat & USBIN_OV_RT_STS_BIT)
		return -ERANGE;

	/*
	 * The ADC may have no result while the input is suspended. This is not
	 * a reason to stop: VBUS is then connected to the battery, whose
	 * voltage the caller supervises.
	 */
	rc = smb_read_vbus(chip, &vbus_uv);
	if (rc < 0)
		return chip->direct_charge ? 0 : rc;

	return vbus_uv > DIRECT_VBUS_MAX_UV ? -ERANGE : 0;
}

/* Not under the guard lock, which the threshold properties of the gauge take */
static int smb_direct_charge_capacity(struct smb_chip *chip, int *capacity)
{
	union power_supply_propval val;
	int rc;

	if (!chip->zones)
		return 0;

	rc = power_supply_get_property(chip->gauge, POWER_SUPPLY_PROP_CAPACITY,
				       &val);
	if (!rc)
		*capacity = val.intval;

	return rc;
}

/**
 * qcom_smbx_direct_charge_check() - may the battery be charged directly?
 * @psy: power supply of the charger
 *
 * To be asked before and regularly during direct charging. Everything that
 * keeps this charger from charging the battery is a reason here, too, and so is
 * a charge current reduced by the thermal framework.
 *
 * Return: 0 if it may, -EPERM if the battery must not be charged now, -ENODATA
 * if its state is unknown, or another negative error code.
 */
int qcom_smbx_direct_charge_check(struct power_supply *psy)
{
	struct smb_chip *chip = smb_chip_from_psy(psy);
	int capacity = 0, rc;

	if (!chip)
		return -EINVAL;

	rc = smb_direct_charge_capacity(chip, &capacity);
	if (rc < 0)
		return rc;

	guard(mutex)(&chip->guard_lock);

	return smb_direct_charge_check(chip, capacity);
}
EXPORT_SYMBOL_GPL(qcom_smbx_direct_charge_check);

static void smb_direct_charge_restore(struct smb_chip *chip, int num)
{
	int rc, i;

	/* The charge enable is the last entry: the input is set up before it */
	for (i = 0; i < num; i++) {
		rc = regmap_update_bits(chip->regmap,
					chip->base + smb_direct_charge_seq[i].addr,
					smb_direct_charge_seq[i].mask,
					chip->direct_saved[i]);
		if (rc < 0)
			dev_err(chip->dev, "Couldn't restore 0x%x: %d\n",
				smb_direct_charge_seq[i].addr, rc);
	}
}

/**
 * qcom_smbx_direct_charge_start() - hand the battery over to a direct charger
 * @psy: power supply of the charger
 *
 * Stops charging the battery and prepares the input for a VBUS that drops to
 * the battery voltage. The input stays connected and supplies the system as
 * long as VBUS allows it. Until qcom_smbx_direct_charge_stop() this driver
 * writes none of the registers involved.
 *
 * The caller has to make sure that the charger stays bound to its driver, e.g.
 * with a device link, until it calls qcom_smbx_direct_charge_stop().
 *
 * Return: 0, or a negative error code. The charger is unchanged on errors.
 */
int qcom_smbx_direct_charge_start(struct power_supply *psy)
{
	struct smb_chip *chip = smb_chip_from_psy(psy);
	int charger_type, capacity = 0, rc, i;
	unsigned int val;

	if (!chip)
		return -EINVAL;

	rc = smb_direct_charge_capacity(chip, &capacity);
	if (rc < 0)
		return rc;

	guard(mutex)(&chip->guard_lock);
	if (chip->direct_charge)
		return -EBUSY;

	rc = smb_apsd_get_charger_type(chip, &charger_type);
	if (rc < 0)
		return rc;
	if (charger_type != POWER_SUPPLY_USB_TYPE_DCP)
		return -ENODEV;

	rc = smb_direct_charge_check(chip, capacity);
	if (rc < 0)
		return rc;

	for (i = 0; i < ARRAY_SIZE(smb_direct_charge_seq); i++) {
		const struct smb_init_register *reg = &smb_direct_charge_seq[i];

		rc = regmap_read(chip->regmap, chip->base + reg->addr, &val);
		if (rc < 0)
			goto err_restore;
		chip->direct_saved[i] = val & reg->mask;

		rc = regmap_update_bits(chip->regmap, chip->base + reg->addr,
					reg->mask, reg->val);
		if (!rc)
			rc = regmap_read(chip->regmap, chip->base + reg->addr,
					 &val);
		if (!rc && (val & reg->mask) != reg->val)
			rc = -EIO;
		if (rc < 0) {
			i++;
			goto err_restore;
		}
	}

	WRITE_ONCE(chip->direct_charge, true);
	chip->charging = false;
	power_supply_changed(chip->chg_psy);

	return 0;

err_restore:
	dev_err(chip->dev, "Couldn't prepare direct charging: %d\n", rc);
	smb_direct_charge_restore(chip, i);
	return rc;
}
EXPORT_SYMBOL_GPL(qcom_smbx_direct_charge_start);

/*
 * With VBUS close to the battery voltage the converter can end up running
 * backwards: it takes power from the battery and holds VBUS up, so that even
 * unplugging goes unnoticed. VBUS is there then, but not used as an input.
 * Suspending the input for a while ends this.
 */
static void smb_end_reverse_boost(struct smb_chip *chip)
{
	int present, vbus_uv, rc;
	unsigned int stat;

	rc = smb_get_prop_usb_present(chip, &present);
	if (rc < 0 || !present)
		return;

	rc = regmap_read(chip->regmap, chip->base + POWER_PATH_STATUS, &stat);
	if (rc < 0 || (stat & (P_PATH_USE_USBIN_BIT | P_PATH_USE_DCIN_BIT)))
		return;

	msleep(50);
	/* Without a measurement assume the worst, the suspend does no harm */
	rc = smb_read_vbus(chip, &vbus_uv);
	if (!rc && vbus_uv < DIRECT_VBUS_PRESENT_UV)
		return;

	dev_info(chip->dev, "VBUS present but unused, suspending the input\n");
	regmap_update_bits(chip->regmap, chip->base + USBIN_CMD_IL,
			   USBIN_SUSPEND_BIT, USBIN_SUSPEND_BIT);
	msleep(DIRECT_REVERSE_BOOST_SUSPEND_MS);
	rc = regmap_update_bits(chip->regmap, chip->base + USBIN_CMD_IL,
				USBIN_SUSPEND_BIT, 0);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't resume the input: %d\n", rc);
}

/**
 * qcom_smbx_direct_charge_stop() - charge the battery with this charger again
 * @psy: power supply of the charger
 *
 * To be called once the source is no longer connected to the battery and had
 * the time to return to 5 V. With temperature zones the charger stays off until
 * the guard has checked the battery. Can sleep for more than a second.
 */
void qcom_smbx_direct_charge_stop(struct power_supply *psy)
{
	struct smb_chip *chip = smb_chip_from_psy(psy);
	int num = ARRAY_SIZE(smb_direct_charge_seq);
	int present;

	if (!chip || !READ_ONCE(chip->direct_charge))
		return;

	/* Nobody else writes to the input as long as @direct_charge is set */
	smb_end_reverse_boost(chip);

	/* The last one is the charge enable, which is up to the guard */
	if (chip->zones)
		num--;

	scoped_guard(mutex, &chip->guard_lock) {
		smb_direct_charge_restore(chip, num);
		WRITE_ONCE(chip->direct_charge, false);

		/*
		 * The data lines were not connected to this charger, so what it
		 * may have detected in the meantime is worthless.
		 */
		if (!smb_get_prop_usb_present(chip, &present) && present)
			regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
					   APSD_RERUN_BIT, APSD_RERUN_BIT);
	}

	smb_guard_kick(chip);
	set_bit(SMB_EVENT_DIRECT_END, &chip->events);
	power_supply_changed(chip->chg_psy);
	schedule_delayed_work(&chip->status_change_work,
			      msecs_to_jiffies(1500));
}
EXPORT_SYMBOL_GPL(qcom_smbx_direct_charge_stop);

static irqreturn_t smb_handle_batt_overvoltage(int irq, void *data)
{
	struct smb_chip *chip = data;
	unsigned int status;
	int rc;

	rc = regmap_read(chip->regmap,
			 chip->base + BATTERY_CHARGER_STATUS_2, &status);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status: %d\n", rc);
		return IRQ_HANDLED;
	}

	if (status & CHARGER_ERROR_STATUS_BAT_OV_BIT) {
		/* The hardware stops charging automatically */
		dev_err(chip->dev, "battery overvoltage detected\n");
	}

	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_usb_plugin(int irq, void *data)
{
	struct smb_chip *chip = data;

	set_bit(SMB_EVENT_PLUGIN, &chip->events);
	/* Stay awake until the source is known and the battery checked */
	pm_wakeup_dev_event(chip->dev, SMB_PLUGIN_AWAKE_MS, false);
	power_supply_changed(chip->chg_psy);

	smb_guard_kick(chip);
	schedule_delayed_work(&chip->status_change_work,
			      msecs_to_jiffies(1500));

	return IRQ_HANDLED;
}

/*
 * AICL moved the effective input current limit. None of the reported
 * properties follow it, so this is only a debug aid.
 */
static irqreturn_t smb_handle_usb_icl_change(int irq, void *data)
{
	struct smb_chip *chip = data;
	unsigned int icl;

	if (!regmap_read(chip->regmap, chip->base + ICL_STATUS, &icl))
		dev_dbg(chip->dev, "AICL input current %u uA\n",
			icl * CURRENT_SCALE_FACTOR);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_wdog_bark(int irq, void *data)
{
	struct smb_chip *chip = data;
	int rc;

	power_supply_changed(chip->chg_psy);

	rc = regmap_write(chip->regmap, chip->base + BARK_BITE_WDOG_PET,
			  BARK_BITE_WDOG_PET_BIT);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't pet the dog rc=%d\n", rc);

	return IRQ_HANDLED;
}

/* The Type-C port changed the current its partner offers */
static void smb_external_power_changed(struct power_supply *psy)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	mod_delayed_work(system_percpu_wq, &chip->status_change_work, 0);
}

static const struct power_supply_desc smb_psy_desc = {
	.name = "pmi8998_charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = smb_properties,
	.num_properties = ARRAY_SIZE(smb_properties),
	.get_property = smb_get_property,
	.set_property = smb_set_property,
	.external_power_changed = smb_external_power_changed,
	.property_is_writeable = smb_property_is_writable,
};

/* Init sequence derived from vendor downstream driver */
static const struct smb_init_register smb_init_seq[] = {
	{ .addr = AICL_RERUN_TIME_CFG, .mask = AICL_RERUN_TIME_MASK, .val = 0 },
	/*
	 * No forced power role, VCONN under software control. Skipped when a
	 * Type-C port driver owns this register (smb_init_hw()).
	 */
	{ .addr = TYPE_C_INTRPT_ENB_SOFTWARE_CTRL,
	  .mask = TYPEC_POWER_ROLE_CMD_MASK | VCONN_EN_SRC_BIT |
		  VCONN_EN_VALUE_BIT,
	  .val = VCONN_EN_SRC_BIT },
	/*
	 * Disable Type-C factory mode and stay in Attached.SRC state when VCONN
	 * over-current happens
	 */
	{ .addr = TYPE_C_CFG,
	  .mask = FACTORY_MODE_DETECTION_EN_BIT | VCONN_OC_CFG_BIT,
	  .val = 0 },
	/*
	 * Use VBAT to determine the recharge threshold when battery is full
	 * rather than the state of charge.
	 */
	{ .addr = FG_UPDATE_CFG_2_SEL,
	  .mask = SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT |
		  VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT,
	  .val = VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT },
	{ .addr = USBIN_OPTIONS_1_CFG, .mask = HVDCP_EN_BIT, .val = 0 },
	/*
	 * Match downstream defaults
	 * CHG_EN_SRC_BIT - charger enable is controlled by software
	 * CHG_EN_POLARITY_BIT - polarity of charge enable pin when in HW control
	 *                       pulled low on OnePlus 6 and SHIFT6mq
	 * PRETOFAST_TRANSITION_CFG_BIT -
	 * BAT_OV_ECC_BIT -
	 * I_TERM_BIT - Current termination ?? 0 = enabled
	 * AUTO_RECHG_BIT - Enable automatic recharge when battery is full
	 *                  0 = enabled
	 * EN_ANALOG_DROP_IN_VBATT_BIT
	 * CHARGER_INHIBIT_BIT - Inhibit charging based on battery voltage
	 *                       instead of ??
	 */
	{ .addr = CHGR_CFG2,
	  .mask = CHG_EN_SRC_BIT | CHG_EN_POLARITY_BIT |
		  PRETOFAST_TRANSITION_CFG_BIT | BAT_OV_ECC_BIT | I_TERM_BIT |
		  AUTO_RECHG_BIT | EN_ANALOG_DROP_IN_VBATT_BIT |
		  CHARGER_INHIBIT_BIT,
	  .val = CHARGER_INHIBIT_BIT },
	/*
	 * Set the enable command only once CHGR_CFG2 has selected software
	 * control, or a charger its watchdog has disabled stays disabled.
	 */
	{ .addr = CHARGING_ENABLE_CMD,
	  .mask = CHARGING_ENABLE_CMD_BIT,
	  .val = CHARGING_ENABLE_CMD_BIT },
	/* STAT pin software override, match downstream. Parallel charging? */
	{ .addr = STAT_CFG,
	  .mask = STAT_SW_OVERRIDE_CFG_BIT,
	  .val = STAT_SW_OVERRIDE_CFG_BIT },
	/* Set the default SDP charger type to a 500ma USB 2.0 port */
	{ .addr = USBIN_ICL_OPTIONS,
	  .mask = USB51_MODE_BIT | USBIN_MODE_CHG_BIT,
	  .val = USB51_MODE_BIT },
	/* Disable watchdog */
	{ .addr = SNARL_BARK_BITE_WD_CFG, .mask = 0xff, .val = 0 },
	{ .addr = WD_CFG,
	  .mask = WATCHDOG_TRIGGER_AFP_EN_BIT | WDOG_TIMER_EN_ON_PLUGIN_BIT |
		  BARK_WDOG_INT_EN_BIT,
	  .val = 0 },
	/* These bits aren't documented anywhere */
	{ .addr = USBIN_5V_AICL_THRESHOLD_CFG,
	  .mask = USBIN_5V_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	{ .addr = USBIN_CONT_AICL_THRESHOLD_CFG,
	  .mask = USBIN_CONT_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	/*
	 * Enable Automatic Input Current Limit, this will slowly ramp up the current
	 * When connected to a wall charger, and automatically stop when it detects
	 * the charger current limit (voltage drop?) or it reaches the programmed limit.
	 *
	 * AICL only steps the limit down when VBUS collapses. With the periodic
	 * rerun (interval in AICL_RERUN_TIME_CFG) it also searches upwards
	 * again, so a limit lowered by a short load step or a weak source
	 * does not stay low until the next plug-in.
	 */
	{ .addr = USBIN_AICL_OPTIONS_CFG,
	  .mask = USBIN_AICL_START_AT_MAX_BIT | USBIN_AICL_ADC_EN_BIT |
		  USBIN_AICL_EN_BIT | SUSPEND_ON_COLLAPSE_USBIN_BIT |
		  USBIN_HV_COLLAPSE_RESPONSE_BIT |
		  USBIN_LV_COLLAPSE_RESPONSE_BIT | USBIN_AICL_RERUN_EN_BIT,
	  .val = USBIN_HV_COLLAPSE_RESPONSE_BIT |
		 USBIN_LV_COLLAPSE_RESPONSE_BIT | USBIN_AICL_EN_BIT |
		 USBIN_AICL_RERUN_EN_BIT },
	/*
	 * Set pre charge current to default, the OnePlus 6 bootloader
	 * sets this very conservatively.
	 */
	{ .addr = PRE_CHARGE_CURRENT_CFG,
	  .mask = PRE_CHARGE_CURRENT_SETTING_MASK,
	  .val = 500000 / CURRENT_SCALE_FACTOR },
	/*
	 * This overrides all of the current limit options exposed to userspace
	 * and prevents the device from pulling more than ~1A. This is done
	 * to minimise potential fire hazard risks. Not used when the guard
	 * sets the charge current by battery temperature.
	 */
	{ .addr = FAST_CHARGE_CURRENT_CFG,
	  .mask = FAST_CHARGE_CURRENT_SETTING_MASK,
	  .val = 1000000 / CURRENT_SCALE_FACTOR },
};

static int smb_init_hw(struct smb_chip *chip)
{
	int rc, i;

	for (i = 0; i < ARRAY_SIZE(smb_init_seq); i++) {
		/*
		 * The port driver sets the power role and VCONN here; writing
		 * it would reset the role it chose.
		 */
		if (chip->typec_port &&
		    smb_init_seq[i].addr == TYPE_C_INTRPT_ENB_SOFTWARE_CTRL)
			continue;

		/* Up to the guard, once it has read the battery temperature */
		if (chip->zones &&
		    (smb_init_seq[i].addr == CHARGING_ENABLE_CMD ||
		     smb_init_seq[i].addr == FAST_CHARGE_CURRENT_CFG))
			continue;

		dev_dbg(chip->dev, "%d: Writing 0x%02x to 0x%02x\n", i,
			smb_init_seq[i].val, smb_init_seq[i].addr);
		rc = regmap_update_bits(chip->regmap,
					chip->base + smb_init_seq[i].addr,
					smb_init_seq[i].mask,
					smb_init_seq[i].val);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "%s: init command %d failed\n",
					     __func__, i);
	}

	return 0;
}

static void smb_restore_charge_enable(void *data)
{
	struct smb_chip *chip = data;
	int rc;

	rc = regmap_update_bits(chip->regmap,
				chip->base + CHARGING_ENABLE_CMD,
				CHARGING_ENABLE_CMD_BIT,
				chip->initial_charge_enable);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't restore charging state: %d\n", rc);
}

/* The Type-C block of the USBIN peripheral has its own node and driver */
static bool smb_has_typec_port(struct device *dev)
{
	static const char * const compatibles[] = {
		"qcom,pmi8998-typec",
		"qcom,pm660-typec",
	};
	struct device_node *np;
	unsigned int i;
	bool available;

	for (i = 0; i < ARRAY_SIZE(compatibles); i++) {
		np = of_get_compatible_child(dev->parent->of_node,
					     compatibles[i]);
		available = np && of_device_is_available(np);
		of_node_put(np);
		if (available)
			return true;
	}

	return false;
}

static void smb_disable_status_work(void *data)
{
	struct smb_chip *chip = data;

	disable_delayed_work_sync(&chip->status_change_work);
	disable_delayed_work_sync(&chip->guard_work);
	alarm_cancel(&chip->guard_alarm);
}

/* Each zone is <lower boundary in millicelsius, microamp, microvolt> */
static int smb_guard_parse_zones(struct smb_chip *chip)
{
	struct device *dev = chip->dev;
	u32 *cells __free(kfree) = NULL;
	struct smb_zone *zones;
	int count, i;

	count = device_property_count_u32(dev, "qcom,charge-temperature-zones");
	if (count == -EINVAL)
		return 0;	/* no such property */
	if (count <= 0 || count % 3)
		return -EINVAL;

	cells = kcalloc(count, sizeof(*cells), GFP_KERNEL);
	/* One more for the temperatures below the first boundary */
	zones = devm_kcalloc(dev, count / 3 + 1, sizeof(*zones), GFP_KERNEL);
	if (!cells || !zones)
		return -ENOMEM;

	if (device_property_read_u32_array(dev, "qcom,charge-temperature-zones",
					   cells, count))
		return -EINVAL;

	zones[0].temp_min = INT_MIN;
	for (i = 1; i <= count / 3; i++) {
		const u32 *c = &cells[(i - 1) * 3];

		zones[i].temp_min = (s32)c[0] / 100;
		zones[i].current_ua = c[1];
		zones[i].voltage_uv = c[2];

		if (zones[i].temp_min <= zones[i - 1].temp_min)
			return -EINVAL;
		if (zones[i].current_ua &&
		    (zones[i].current_ua < CURRENT_SCALE_FACTOR ||
		     zones[i].voltage_uv < SMB2_FLOAT_VOLTAGE_MIN_UV ||
		     zones[i].voltage_uv > SMB2_FLOAT_VOLTAGE_MAX_UV))
			return -EINVAL;
	}
	/* There must be a temperature that ends charging */
	if (count < 6 || zones[count / 3].current_ua)
		return -EINVAL;

	chip->num_zones = count / 3 + 1;
	chip->zones = zones;

	return 0;
}

/* No zone may exceed the maximum ratings of the battery */
static int smb_guard_limit_zones(struct smb_chip *chip)
{
	const struct power_supply_battery_info *info = chip->batt_info;
	struct smb_zone *idle = &chip->idle_limits;
	int voltage_uv = info->constant_charge_voltage_max_uv;
	int i;

	if (voltage_uv <= 0)
		voltage_uv = info->voltage_max_design_uv;
	if (voltage_uv <= 0 || info->constant_charge_current_max_ua <= 0)
		return dev_err_probe(chip->dev, -EINVAL,
				     "battery without charge limits\n");

	*idle = (struct smb_zone){ .current_ua = U32_MAX, .voltage_uv = U32_MAX };
	for (i = 0; i < chip->num_zones; i++) {
		struct smb_zone *z = &chip->zones[i];

		if (!z->current_ua)
			continue;
		z->current_ua = min_t(u32, z->current_ua,
				      info->constant_charge_current_max_ua);
		z->voltage_uv = min_t(u32, z->voltage_uv, voltage_uv);
		chip->max_current_ua = max(chip->max_current_ua, z->current_ua);
		idle->current_ua = min(idle->current_ua, z->current_ua);
		idle->voltage_uv = min(idle->voltage_uv, z->voltage_uv);
	}

	return 0;
}

/*
 * Stop charging first: until the guard runs nobody checks the battery, and
 * the gauge may show up late or never.
 */
static int smb_guard_init(struct smb_chip *chip)
{
	int rc;

	rc = devm_mutex_init(chip->dev, &chip->guard_lock);
	if (rc)
		return rc;
	INIT_DELAYED_WORK(&chip->guard_work, smb_guard_work);
	alarm_init(&chip->guard_alarm, ALARM_BOOTTIME, smb_guard_alarm);
	chip->zone = -1;
	chip->end_threshold = 100;

	rc = smb_guard_parse_zones(chip);
	if (!rc && !chip->zones)
		return 0;

	regmap_update_bits(chip->regmap, chip->base + CHGR_CFG2,
			   CHG_EN_SRC_BIT | CHG_EN_POLARITY_BIT, 0);
	smb_guard_set_charging(chip, false);

	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "invalid charge temperature zones\n");

	chip->gauge = devm_power_supply_get_by_reference(chip->dev,
							 "qcom,battery-gauge");
	if (IS_ERR(chip->gauge))
		return dev_err_probe(chip->dev, PTR_ERR(chip->gauge),
				     "no battery gauge\n");
	if (!chip->gauge)
		return dev_err_probe(chip->dev, -EPROBE_DEFER,
				     "battery gauge not ready, charging off\n");

	/*
	 * Unbind before the gauge does, and read it until after we suspended
	 * and from the start of our resume.
	 */
	if (!device_link_add(chip->dev, chip->gauge->dev.parent,
			     DL_FLAG_AUTOREMOVE_CONSUMER))
		return dev_err_probe(chip->dev, -EINVAL,
				     "cannot link the battery gauge\n");

	return 0;
}

static int smb_init_irq(struct smb_chip *chip, int *irq, const char *name,
			 irqreturn_t (*handler)(int irq, void *data))
{
	int irqnum;
	int rc;

	irqnum = platform_get_irq_byname(to_platform_device(chip->dev), name);
	if (irqnum < 0)
		return irqnum;

	rc = devm_request_threaded_irq(chip->dev, irqnum, NULL, handler,
				       IRQF_ONESHOT, name, chip);
	if (rc < 0)
		return rc;

	if (irq)
		*irq = irqnum;

	return 0;
}

static int smb_probe(struct platform_device *pdev)
{
	struct power_supply_config supply_config = {};
	struct power_supply_desc *desc;
	struct power_supply *psy;
	struct smb_chip *chip;
	unsigned int charge_enable;
	unsigned int float_voltage_sel;
	int float_voltage_uv;
	int rc, irq;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	chip->name = pdev->name;

	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(chip->dev, -ENODEV,
				     "failed to locate the regmap\n");

	rc = device_property_read_u32(chip->dev, "reg", &chip->base);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read base address\n");

	chip->usb_in_v_chan = devm_iio_channel_get(chip->dev, "usbin_v");
	if (IS_ERR(chip->usb_in_v_chan))
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_v_chan),
				     "Couldn't get usbin_v IIO channel\n");

	chip->usb_in_i_chan = devm_iio_channel_get(chip->dev, "usbin_i");
	if (IS_ERR(chip->usb_in_i_chan)) {
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_i_chan),
				     "Couldn't get usbin_i IIO channel\n");
	}

	rc = smb_guard_init(chip);
	if (rc)
		return rc;

	rc = regmap_read(chip->regmap, chip->base + CHARGING_ENABLE_CMD,
			 &charge_enable);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read charging state\n");

	chip->initial_charge_enable = charge_enable & CHARGING_ENABLE_CMD_BIT;
	rc = devm_add_action_or_reset(chip->dev, smb_restore_charge_enable, chip);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't register charging state rollback\n");

	chip->typec_port = smb_has_typec_port(chip->dev);

	chip->dcp_current_ua = DCP_CURRENT_UA;
	device_property_read_u32(chip->dev, "input-current-limit-microamp",
				 &chip->dcp_current_ua);
	chip->dcp_current_ua = min(chip->dcp_current_ua, USBIN_CURRENT_MAX_UA);

	rc = smb_init_hw(chip);
	if (rc < 0)
		return rc;

	supply_config.drv_data = chip;
	supply_config.fwnode = dev_fwnode(&pdev->dev);

	desc = devm_kzalloc(chip->dev, sizeof(smb_psy_desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;
	memcpy(desc, &smb_psy_desc, sizeof(smb_psy_desc));
	desc->name =
		devm_kasprintf(chip->dev, GFP_KERNEL, "%s-charger",
			       (const char *)device_get_match_data(chip->dev));
	if (!desc->name)
		return -ENOMEM;

	/*
	 * Ready before the power supply registers: a Type-C supplier can
	 * queue it from then on. Disabled again before the power supply is
	 * unregistered.
	 */
	set_bit(SMB_EVENT_PLUGIN, &chip->events);
	INIT_DELAYED_WORK(&chip->status_change_work, smb_status_change_work);

	psy = devm_power_supply_register(chip->dev, desc, &supply_config);
	if (IS_ERR(psy))
		return dev_err_probe(chip->dev, PTR_ERR(psy),
				     "failed to register power supply\n");
	WRITE_ONCE(chip->chg_psy, psy);

	rc = devm_add_action_or_reset(chip->dev, smb_disable_status_work, chip);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init status change work\n");

	rc = power_supply_get_battery_info(chip->chg_psy, &chip->batt_info);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to get battery info\n");

	if (chip->zones) {
		rc = smb_guard_limit_zones(chip);
		if (rc)
			return rc;
		rc = smb_guard_set_limits(chip, &chip->idle_limits);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "Couldn't set the charge limits\n");
		goto skip_float_voltage;
	}

	if (power_supply_battery_info_has_prop(chip->batt_info,
					       POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX)) {
		float_voltage_uv =
			chip->batt_info->constant_charge_voltage_max_uv;
	} else if (power_supply_battery_info_has_prop(chip->batt_info,
					      POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN)) {
		float_voltage_uv = chip->batt_info->voltage_max_design_uv;
	} else {
		dev_warn(chip->dev, "No battery float voltage; preserving hardware setting\n");
		goto skip_float_voltage;
	}

	if (float_voltage_uv < SMB2_FLOAT_VOLTAGE_MIN_UV ||
	    float_voltage_uv > SMB2_FLOAT_VOLTAGE_MAX_UV)
		return dev_err_probe(chip->dev, -EINVAL,
				     "float voltage %d uV outside %d-%d uV\n",
				     float_voltage_uv,
				     SMB2_FLOAT_VOLTAGE_MIN_UV,
				     SMB2_FLOAT_VOLTAGE_MAX_UV);

	float_voltage_sel =
		(float_voltage_uv - SMB2_FLOAT_VOLTAGE_MIN_UV) /
		SMB2_FLOAT_VOLTAGE_STEP_UV;
	rc = regmap_update_bits(chip->regmap, chip->base + FLOAT_VOLTAGE_CFG,
				FLOAT_VOLTAGE_SETTING_MASK, float_voltage_sel);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set vbat max\n");

skip_float_voltage:
	rc = smb_init_irq(chip, &irq, "bat-ov", smb_handle_batt_overvoltage);
	if (rc < 0)
		return rc;

	rc = smb_init_irq(chip, &chip->cable_irq, "usb-plugin",
			   smb_handle_usb_plugin);
	if (rc < 0)
		return rc;

	rc = smb_init_irq(chip, &irq, "usbin-icl-change",
			   smb_handle_usb_icl_change);
	if (rc < 0)
		return rc;
	rc = smb_init_irq(chip, &irq, "wdog-bark", smb_handle_wdog_bark);
	if (rc < 0)
		return rc;

	devm_device_init_wakeup(chip->dev);

	rc = devm_pm_set_wake_irq(chip->dev, chip->cable_irq);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set wake irq\n");

	if (chip->zones) {
		rc = smb_cooling_init(chip);
		if (rc)
			return dev_err_probe(chip->dev, rc,
					     "Couldn't register the cooling device\n");

		rc = smb_battery_ext_register(chip);
		if (rc)
			return dev_err_probe(chip->dev, rc,
					     "Couldn't add the charge thresholds\n");
	}

	/* Under the guard this disables charging again when we unbind */
	if (!chip->zones)
		devm_remove_action(chip->dev, smb_restore_charge_enable, chip);

	platform_set_drvdata(pdev, chip);

	if (chip->zones) {
		/* Everything the guard uses is set up, pairs with smb_guard_kick() */
		smp_store_release(&chip->guard_ready, true);
		smb_guard_kick(chip);
	}

	/* Initialise charger state */
	schedule_delayed_work(&chip->status_change_work, 0);

	return 0;
}

/*
 * Nobody checks the battery once the system is off, and the charger keeps its
 * settings. Leave it with the lowest limits, so that an empty battery still
 * recovers, or off if it must not be charged right now.
 */
static void smb_shutdown(struct platform_device *pdev)
{
	struct smb_chip *chip = platform_get_drvdata(pdev);

	if (!chip || !chip->zones)
		return;

	disable_delayed_work_sync(&chip->guard_work);

	guard(mutex)(&chip->guard_lock);
	smb_guard_set_charging(chip, false);
	/* The source may still be connected to the battery */
	if (chip->direct_charge)
		return;
	if ((!smb_usb_present(chip) || !chip->holds) &&
	    smb_guard_set_limits(chip, &chip->idle_limits) >= 0)
		smb_guard_set_charging(chip, true);
}

/*
 * The guard does not run while the system sleeps. Check once more, then wake
 * up regularly as long as a cable is plugged in: soon while charging, seldom
 * if charging may only become possible again.
 */
static int smb_suspend(struct device *dev)
{
	struct smb_chip *chip = dev_get_drvdata(dev);
	unsigned int delay_s;

	/* Its driver suspends first and has to end it */
	if (READ_ONCE(chip->direct_charge))
		return -EBUSY;

	if (!chip->zones)
		return 0;

	cancel_delayed_work_sync(&chip->guard_work);

	if (!smb_guard_run(chip, true))
		return 0;

	delay_s = READ_ONCE(chip->charging) ? SMB_GUARD_SLEEP_CHARGING_S :
					      SMB_GUARD_SLEEP_IDLE_S;
	alarm_start_timer(&chip->guard_alarm, ktime_set(delay_s, 0), true);

	return 0;
}

static int smb_resume(struct device *dev)
{
	struct smb_chip *chip = dev_get_drvdata(dev);

	if (!chip->zones)
		return 0;

	alarm_cancel(&chip->guard_alarm);
	smb_guard_run(chip, false);
	mod_delayed_work(system_freezable_wq, &chip->guard_work,
			 msecs_to_jiffies(SMB_GUARD_PERIOD_MS));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(smb_pm_ops, smb_suspend, smb_resume);

static const struct of_device_id smb_match_id_table[] = {
	{ .compatible = "qcom,pmi8998-charger", .data = "pmi8998" },
	{ .compatible = "qcom,pm660-charger", .data = "pm660" },
	{ /* sentinal */ }
};
MODULE_DEVICE_TABLE(of, smb_match_id_table);

static struct platform_driver qcom_spmi_smb = {
	.probe = smb_probe,
	.shutdown = smb_shutdown,
	.driver = {
		.name = "qcom-smbx-charger",
		.of_match_table = smb_match_id_table,
		.pm = pm_sleep_ptr(&smb_pm_ops),
		},
};

module_platform_driver(qcom_spmi_smb);

MODULE_AUTHOR("Casey Connolly <casey.connolly@linaro.org>");
MODULE_DESCRIPTION("Qualcomm SMB2 Charger Driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");

#if IS_ENABLED(CONFIG_CHARGER_QCOM_SMB2_KUNIT_TEST)
#include "qcom_smbx_test.c"
#endif
