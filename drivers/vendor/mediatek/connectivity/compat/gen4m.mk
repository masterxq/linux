# SPDX-License-Identifier: GPL-2.0-only
#
# gen4m for the MT6785 in the kernel tree: the variables that a build of the
# MediaTek connectivity package as external module passes on the make command
# line. "override" keeps their command line precedence over the assignments in
# Kbuild.main.

GEN4M_COMPAT := $(abspath $(src)/../../../compat)

override CONNECTIVITY_ROOT := $(abspath $(src)/../../..)
override SEGMENT := SP
override MODULE_NAME := wlan_drv_gen4m_6785
override TARGET_BUILD_VARIANT := user

# CONFIG_MTK_* options of the vendor configuration (see compat/autoconf.h)
override CONFIG_ANDROID := y
override CONFIG_MTK_AEE_AED := y
override CONFIG_MTK_AEE_FEATURE := y
override CONFIG_MTK_BTIF := y
override CONFIG_MTK_COMBO := y
override CONFIG_MTK_COMBO_GPS := y
override CONFIG_MTK_COMBO_WIFI := y
override CONFIG_MTK_CONN_LTE_IDC_SUPPORT := y
override CONFIG_MTK_CONNSYS_DEDICATED_LOG_PATH := y
override CONFIG_MTK_DEVAPC := y
override CONFIG_MTK_ECCCI_DRIVER := y
override CONFIG_MTK_EMI := y
override CONFIG_MTK_FMRADIO := y
override CONFIG_MTK_MD1_SUPPORT := 9
override CONFIG_MTK_PLATFORM := "mt6785"
override CONFIG_MTK_PMIC_CHIP_MT6359 := y
override CONFIG_MTK_WIFI_MCC_SUPPORT := y
override CONFIG_MTK_COMBO_CHIP_CONSYS_6785 := y
override CONFIG_MTK_COMBO_CHIP := "CONSYS_6785"

# Build time in the version string of the driver: SOURCE_DATE_EPOCH if set
GEN4M_EPOCH := $(if $(SOURCE_DATE_EPOCH),$(SOURCE_DATE_EPOCH),$(shell date +%s))
override DRIVER_BUILD_DATE := $(shell date -u -d @$(GEN4M_EPOCH) +%Y%m%d%H%M%S)

GEN4M_TREE_CCFLAGS := -include $(GEN4M_COMPAT)/autoconf.h \
		      -include $(GEN4M_COMPAT)/compat.h \
		      -I$(GEN4M_COMPAT)/include -I$(GEN4M_COMPAT)/include-linux \
		      -Wno-error
