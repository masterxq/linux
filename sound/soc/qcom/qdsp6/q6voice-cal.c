// SPDX-License-Identifier: GPL-2.0
/*
 * Calibration files of the voice processing
 *
 * A file is one or more blocks without gaps, usually one for the uplink and
 * one for the downlink. A block is a header and its parameters, all numbers
 * are 32 bit little endian:
 *
 *	header:		magic "Q6VCAL01", version, TX device, RX device,
 *			TX rate, RX rate, number of parameters, size of the
 *			data of all parameters without padding
 *	parameter:	module ID, parameter ID, size of the data, data,
 *			padding to a multiple of 4
 *
 * The devices and rates only document where the values come from.
 *
 * A file for topologies that are not built into the DSP starts with a header
 * that names them, before the first block:
 *
 *	magic "Q6VTOP01", topology of the uplink, topology of the downlink,
 *	module ID of the echo canceller or 0
 */

#include <linux/align.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/module.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include "q6cvp.h"
#include "q6voice-cal.h"

#define Q6VOICE_CAL_MAGIC	"Q6VCAL01"
#define Q6VOICE_CAL_VERSION	1

#define Q6VOICE_TOPO_MAGIC	"Q6VTOP01"

/* Offsets in the header that names the topologies */
#define TOPO_HDR_TX_TOPO	8
#define TOPO_HDR_RX_TOPO	12
#define TOPO_HDR_EC_MODULE	16
#define TOPO_HDR_SIZE		20

/* Offsets in the header of a block */
#define CAL_HDR_VERSION		8
#define CAL_HDR_NUM_PARAMS	28
#define CAL_HDR_DATA_SIZE	32
#define CAL_HDR_SIZE		36

/* Offsets in the header of a parameter */
#define CAL_PARAM_MODULE_ID	0
#define CAL_PARAM_PARAM_ID	4
#define CAL_PARAM_DATA_SIZE	8
#define CAL_PARAM_HDR_SIZE	12

/* Check the block at the start of @data, return its size or an error */
static ssize_t q6voice_cal_check_block(const u8 *data, size_t size,
				       u32 *num_params)
{
	u32 count, data_size, i, sum = 0;
	size_t pos = CAL_HDR_SIZE;

	if (size < CAL_HDR_SIZE)
		return -EINVAL;

	if (memcmp(data, Q6VOICE_CAL_MAGIC, CAL_HDR_VERSION) ||
	    get_unaligned_le32(data + CAL_HDR_VERSION) != Q6VOICE_CAL_VERSION)
		return -EINVAL;

	count = get_unaligned_le32(data + CAL_HDR_NUM_PARAMS);
	data_size = get_unaligned_le32(data + CAL_HDR_DATA_SIZE);
	if (!count)
		return -EINVAL;

	for (i = 0; i < count; i++) {
		u32 len;

		if (size - pos < CAL_PARAM_HDR_SIZE)
			return -EINVAL;

		len = get_unaligned_le32(data + pos + CAL_PARAM_DATA_SIZE);
		pos += CAL_PARAM_HDR_SIZE;
		if (!len || len > Q6CVP_MAX_PARAM_SIZE ||
		    size - pos < ALIGN(len, 4))
			return -EINVAL;

		pos += ALIGN(len, 4);
		sum += len;
	}

	if (sum != data_size)
		return -EINVAL;

	*num_params = count;

	return pos;
}

/**
 * q6voice_cal_init() - Check a calibration file
 * @cal: filled in on success
 * @data: contents of the file, has to stay as long as @cal is used
 * @size: size of the file in bytes
 *
 * Return: 0 if every byte of the file is accounted for, -EINVAL otherwise.
 */
int q6voice_cal_init(struct q6voice_cal *cal, const void *data, size_t size)
{
	unsigned int num_params = 0;
	size_t pos = 0;

	memset(cal, 0, sizeof(*cal));

	if (size >= TOPO_HDR_SIZE &&
	    !memcmp(data, Q6VOICE_TOPO_MAGIC, TOPO_HDR_TX_TOPO)) {
		cal->tx_topo = get_unaligned_le32(data + TOPO_HDR_TX_TOPO);
		cal->rx_topo = get_unaligned_le32(data + TOPO_HDR_RX_TOPO);
		cal->ec_module = get_unaligned_le32(data + TOPO_HDR_EC_MODULE);
		if (!cal->tx_topo || !cal->rx_topo)
			return -EINVAL;

		data += TOPO_HDR_SIZE;
		size -= TOPO_HDR_SIZE;
	}

	if (!size)
		return -EINVAL;

	while (pos < size) {
		ssize_t len;
		u32 count;

		len = q6voice_cal_check_block(data + pos, size - pos, &count);
		if (len < 0)
			return len;

		num_params += count;
		pos += len;
	}

	cal->data = data;
	cal->size = size;
	cal->num_params = num_params;

	return 0;
}
EXPORT_SYMBOL_GPL(q6voice_cal_init);

/**
 * q6voice_cal_next() - Get the next parameter of a calibration
 * @cal: calibration checked by q6voice_cal_init()
 * @iter: position, zeroed for the first parameter
 * @param: filled in with the parameter
 *
 * Return: false at the end.
 */
bool q6voice_cal_next(const struct q6voice_cal *cal,
		      struct q6voice_cal_iter *iter,
		      struct q6voice_cal_param *param)
{
	const u8 *p;

	if (!iter->left) {
		if (iter->pos >= cal->size)
			return false;

		iter->left = get_unaligned_le32(cal->data + iter->pos +
						CAL_HDR_NUM_PARAMS);
		iter->pos += CAL_HDR_SIZE;
	}

	p = cal->data + iter->pos;
	param->module_id = get_unaligned_le32(p + CAL_PARAM_MODULE_ID);
	param->param_id = get_unaligned_le32(p + CAL_PARAM_PARAM_ID);
	param->size = get_unaligned_le32(p + CAL_PARAM_DATA_SIZE);
	param->data = p + CAL_PARAM_HDR_SIZE;

	iter->pos += CAL_PARAM_HDR_SIZE + ALIGN(param->size, 4);
	iter->left--;

	return true;
}
EXPORT_SYMBOL_GPL(q6voice_cal_next);

MODULE_DESCRIPTION("Q6Voice calibration files");
MODULE_LICENSE("GPL");
