/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm Titan 170 IPE - division of a frame into stripes */

#ifndef __QCOM_IPE_STRIPE_H__
#define __QCOM_IPE_STRIPE_H__

#include "ipe-fw.h"

struct ipe_stripe_work;

/* Blocks of a stage, in its pixels */
struct ipe_blocks {
	int x;
	int y;
	int num_x;
	int num_y;
	int width;
	int height;
};

size_t ipe_stripe_work_size(void);
unsigned int ipe_stripe_max(const struct ipe_fw_config_io *io);
size_t ipe_stripe_programs_size(const struct ipe_fw_config_io *io);
bool ipe_stripe_blocks(const struct ipe_fw_config_io *io, enum ipe_stage stage,
		       int num_x, int num_y,
		       struct ipe_blocks *b);
int ipe_stripe_frame(struct ipe_stripe_work *w,
		     const struct ipe_fw_config_io *io,
		     const struct ipe_fw_settings *iq, unsigned int num_cores,
		     struct ipe_fw_stripes *out, unsigned int max_stripes);

#endif
