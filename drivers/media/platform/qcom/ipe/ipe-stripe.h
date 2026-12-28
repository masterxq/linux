/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm Titan 170 IPE - division of a frame into stripes */

#ifndef __QCOM_IPE_STRIPE_H__
#define __QCOM_IPE_STRIPE_H__

#include "ipe-fw.h"

struct ipe_stripe_work;

size_t ipe_stripe_work_size(void);
unsigned int ipe_stripe_max(const struct ipe_fw_config_io *io);
size_t ipe_stripe_programs_size(const struct ipe_fw_config_io *io);
int ipe_stripe_frame(struct ipe_stripe_work *w,
		     const struct ipe_fw_config_io *io,
		     const struct ipe_fw_settings *iq, unsigned int num_cores,
		     struct ipe_fw_stripes *out, unsigned int max_stripes);

#endif
