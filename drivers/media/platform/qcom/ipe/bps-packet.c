// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 BPS - packet that describes a frame to the firmware
 *
 * This file uses no other part of the driver, so that it can be tested on its
 * own.
 */

#include <linux/array_size.h>
#include <linux/kernel.h>
#include <linux/overflow.h>
#include <linux/string.h>

#include "bps-packet.h"
#include "bps-stripe.h"

/* Fill in the images. Unused ones have the format 0. */
void bps_packet_config_io(struct bps_fw_config_io *io,
			  const struct ipe_image_format *images,
			  enum bps_bayer_order order)
{
	int i;

	memset(io, 0, sizeof(*io));
	for (i = 0; i < BPS_NUM_IMAGES; i++)
		ipe_packet_image(&io->images[i], &images[i]);
	io->images[BPS_IN].bayer_order = cpu_to_le32(order);
}

size_t bps_packet_size(const struct bps_fw_config_io *io)
{
	return struct_size_t(struct bps_packet, stripes.stripes,
			     bps_stripe_max(io));
}

/* Settings of a frame without any block */
void bps_packet_init(struct bps_packet *p)
{
	struct bps_fw_settings *s = &p->settings;
	int i;

	memset(p, 0, offsetof(struct bps_packet, commands));

	for (i = 0; i < ARRAY_SIZE(s->ds4); i++) {
		s->ds4[i].coeff7 = cpu_to_le32(125);
		s->ds4[i].coeff16 = cpu_to_le32(91);
		s->ds4[i].coeff25 = cpu_to_le32(144);
	}
	/* Chroma sits between the lines, round alternately */
	s->chroma_subsample.h = cpu_to_le32(1);
	s->chroma_subsample.v = cpu_to_le32(2);
	/* The images for the registration have 8 bits, the others 10 */
	for (i = 0; i < ARRAY_SIZE(s->round_clamp); i++) {
		__le32 max = cpu_to_le32(i < 4 ? 1023 : 255);

		s->round_clamp[i].clamp.luma_max = max;
		s->round_clamp[i].clamp.chroma_max = max;
	}
}

/**
 * bps_packet_finish() - Complete a packet
 * @p: Packet of bps_packet_size() bytes with the settings of the frame
 * @io: Images
 * @mem: Addresses for the firmware
 * @request: Number of the frame
 *
 * Return: 0, or a negative error code if the hardware can't process the frame
 */
int bps_packet_finish(struct bps_packet *p, const struct bps_fw_config_io *io,
		      const struct bps_packet_memory *mem, u32 request)
{
	struct bps_fw_frame *f = &p->frame;
	int i, ret;

	ret = bps_stripe_frame(io, &p->settings, &p->stripes,
			       bps_stripe_max(io));
	if (ret)
		return ret;

	f->num_cores = cpu_to_le32(1);
	f->programs = cpu_to_le32(mem->programs);
	f->programs_size = cpu_to_le32(mem->programs_size);
	f->settings = cpu_to_le32(mem->packet +
				  offsetof(struct bps_packet, settings));
	f->stripes = cpu_to_le32(mem->packet +
				 offsetof(struct bps_packet, stripes));
	f->list = cpu_to_le32(mem->packet + offsetof(struct bps_packet, list));
	f->request = cpu_to_le32(request);
	for (i = 0; i < BPS_NUM_IMAGES; i++)
		if (io->images[i].format)
			ipe_packet_buffer(&f->buffers[i], &io->images[i],
					  mem->images[i]);
	return 0;
}
