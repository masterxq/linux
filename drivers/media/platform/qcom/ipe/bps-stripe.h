/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm Titan 170 BPS - division of a frame into stripes */

#ifndef __QCOM_BPS_STRIPE_H__
#define __QCOM_BPS_STRIPE_H__

#include "bps-fw.h"

unsigned int bps_stripe_max(const struct bps_fw_config_io *io);
size_t bps_stripe_programs_size(const struct bps_fw_config_io *io);
int bps_stripe_frame(const struct bps_fw_config_io *io,
		     const struct bps_fw_settings *iq,
		     struct bps_fw_stripes *out, unsigned int max_stripes);

#endif
