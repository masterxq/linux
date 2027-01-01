/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_VOICE_CAL_H
#define _Q6_VOICE_CAL_H

#include <linux/types.h>

/**
 * struct q6voice_cal - parameters of the voice processing for one call setup
 * @data: contents of the calibration file
 * @size: size of @data in bytes
 * @num_params: number of parameters in the file
 * @tx_topo: topology of the uplink the parameters are for, 0 if not named
 * @rx_topo: topology of the downlink, 0 if not named
 * @ec_module: module ID of the echo canceller, 0 if not named
 */
struct q6voice_cal {
	const u8 *data;
	size_t size;
	unsigned int num_params;
	u32 tx_topo;
	u32 rx_topo;
	u32 ec_module;
};

struct q6voice_cal_param {
	u32 module_id;
	u32 param_id;
	u32 size;
	const u8 *data;
};

/* Position in a calibration, starts zeroed */
struct q6voice_cal_iter {
	size_t pos;
	u32 left;
};

int q6voice_cal_init(struct q6voice_cal *cal, const void *data, size_t size);
bool q6voice_cal_next(const struct q6voice_cal *cal,
		      struct q6voice_cal_iter *iter,
		      struct q6voice_cal_param *param);

#endif /* _Q6_VOICE_CAL_H */
