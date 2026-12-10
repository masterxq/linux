/*
 * Copyright (C) 2019 MediaTek Inc.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See http://www.gnu.org/licenses/gpl-2.0.html for more details.
 */

#include <linux/device.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/iio/consumer.h>
#include <linux/iio/iio.h>

#include "ccci_config.h"
#include "ccci_core.h"
#include "ccci_debug.h"
#include "lisbon_plat.h"

MODULE_IMPORT_NS("IIO_CONSUMER");

#define TAG "ccci_adc"

static int adc_num;
static int adc_val;

/*
 * lisbon: the vendor reads the channel once in the probe of its own
 * "mediatek,md_auxadc" platform driver. Here the modem node carries the
 * io-channel; lisbon_md_adc_probe() calls this once and may override the
 * result by module parameter. Without a channel the vendor failure values
 * (channel 0, value 0) are reported, as the 4.14 driver does on error.
 */
int ccci_get_adc_info_dev(struct device *dev, int *num, int *val)
{
	int ret;
	struct iio_channel *md_channel;

	md_channel = iio_channel_get(dev, "md-channel");
	if (IS_ERR(md_channel)) {
		CCCI_ERROR_LOG(-1, TAG, "fail to get iio channel (%ld)",
			PTR_ERR(md_channel));
		return PTR_ERR(md_channel);
	}
	*num = md_channel->channel->channel;
	ret = iio_read_channel_processed(md_channel, val);
	iio_channel_release(md_channel);
	if (ret < 0) {
		CCCI_ERROR_LOG(-1, TAG, "iio_read_channel_processed fail");
		return ret;
	}
	CCCI_NORMAL_LOG(0, TAG, "md_ch = %d, val = %d", *num, *val);
	return 0;
}

void ccci_set_adc_info(int num, int val)
{
	adc_num = num;
	adc_val = val;
}

int ccci_get_adc_num(void)
{
	return adc_num;
}

int ccci_get_adc_val(void)
{
	return adc_val;
}
