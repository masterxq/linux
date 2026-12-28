/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Interface of the Qualcomm SMB2 charger for drivers that let a source charge
 * the battery directly, past the converter of this charger.
 */
#ifndef __LINUX_POWER_QCOM_SMBX_H
#define __LINUX_POWER_QCOM_SMBX_H

struct power_supply;

int qcom_smbx_direct_charge_check(struct power_supply *psy);
int qcom_smbx_direct_charge_start(struct power_supply *psy);
void qcom_smbx_direct_charge_stop(struct power_supply *psy);

#endif
