// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 IPE - packet that describes a frame to the firmware
 *
 * This file uses no other part of the driver, so that it can be tested on its
 * own.
 */

#include <linux/bits.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/overflow.h>
#include <linux/string.h>

#include "ipe-packet.h"
#include "ipe-stripe.h"

static bool is_10bit(u32 format)
{
	return format == IPE_FMT_P010 || format == IPE_FMT_TP10 ||
	       format == IPE_FMT_UBWC_TP10 || format == IPE_FMT_UBWC_P010;
}

/* Unused images have the format 0 */
void ipe_packet_image(struct ipe_fw_image *image,
		      const struct ipe_image_format *format)
{
	int i;

	if (!format->format)
		return;
	image->format = cpu_to_le32(format->format);
	image->width = cpu_to_le32(format->width);
	image->height = cpu_to_le32(format->height);
	for (i = 0; i < IPE_NUM_PLANES; i++) {
		image->plane[i].stride = cpu_to_le32(format->stride);
		image->plane[i].lines = cpu_to_le32(format->lines >> i);
	}
}

void ipe_packet_buffer(struct ipe_fw_buffer *buffer,
		       const struct ipe_fw_image *image, u32 addr)
{
	buffer->plane[0] = cpu_to_le32(addr);
	buffer->plane[1] = cpu_to_le32(addr +
				       le32_to_cpu(image->plane[0].stride) *
				       le32_to_cpu(image->plane[0].lines));
}

void ipe_packet_config_io(struct ipe_fw_config_io *io,
			  const struct ipe_image_format *images)
{
	int i;

	memset(io, 0, sizeof(*io));
	for (i = 0; i < IPE_NUM_IMAGES; i++)
		ipe_packet_image(&io->images[i], &images[i]);
	/* A single frame is a batch of one. 0 makes the firmware's buffers
	 * too small.
	 */
	io->max_batch = cpu_to_le32(1);
}

size_t ipe_packet_size(const struct ipe_fw_config_io *io)
{
	return struct_size_t(struct ipe_packet, stripes.stripes,
			     ipe_stripe_max(io));
}

static void set_clamp(struct ipe_fw_clamp *clamp, u32 format)
{
	__le32 max = cpu_to_le32(is_10bit(format) ? 1023 : 255);

	clamp->luma_max = max;
	clamp->chroma_max = max;
}

/*
 * The warp unit cuts out the part of the input that has the aspect ratio of
 * the output, even if nothing is warped. It interpolates between four pixels.
 * Cubic convolution (Catmull-Rom) gives the first three weights, the hardware
 * derives the last one, so that the sum is 1.
 */
static void set_warp(struct ipe_fw_warp *warp, const struct ipe_fw_image *in)
{
	int i;

	warp->zoom.full_width = in->width;
	warp->zoom.full_height = in->height;
	/*
	 * The firmware also warps the smaller images if their size is rounded
	 * up. Without this, the points that this adds get the colour below and
	 * the noise reduction spreads it into the right and lower edge.
	 */
	warp->invalid_interpolate = cpu_to_le32(1);
	warp->invalid_cb = cpu_to_le32(512);
	warp->invalid_cr = cpu_to_le32(512);
	warp->output_8bit = cpu_to_le32(1);

	/* t = i / 32, results in 1/4096 */
	for (i = 0; i < IPE_WARP_PHASES; i++) {
		int i2 = i * i, i3 = i2 * i;
		int taps[IPE_WARP_TAPS] = {
			-i3 + 64 * i2 - 1024 * i,
			3 * i3 - 160 * i2 + 65536,
			-3 * i3 + 128 * i2 + 1024 * i,
		};
		int j;

		for (j = 0; j < IPE_WARP_TAPS; j++)
			warp->taps[j][i] =
				cpu_to_le16(DIV_ROUND_CLOSEST(taps[j], 16) &
					    IPE_WARP_TAP_MASK);
	}
}

/* Settings of a frame that is only scaled */
void ipe_packet_init(struct ipe_packet *p, const struct ipe_fw_config_io *io)
{
	const struct ipe_fw_image *in = &io->images[IPE_IN_FULL];
	struct ipe_fw_settings *s = &p->settings;
	int i;

	memset(p, 0, offsetof(struct ipe_packet, commands));

	for (i = 0; i < 2; i++)
		set_warp(&s->warp[i], in);
	for (i = 0; i < 3; i++) {
		s->ds4[i].coeff7 = cpu_to_le32(125);
		s->ds4[i].coeff16 = cpu_to_le32(91);
		s->ds4[i].coeff25 = cpu_to_le32(144);
	}
	set_clamp(&s->video_clamp, le32_to_cpu(io->images[IPE_OUT_VIDEO].format));
	set_clamp(&s->display_clamp,
		  le32_to_cpu(io->images[IPE_OUT_DISPLAY].format));
}

/* Offset of a list from the first one */
#define LIST(member) cpu_to_le32(offsetof(struct ipe_packet_lists, member))

/**
 * ipe_packet_finish() - Complete a packet
 * @p: Packet of ipe_packet_size() bytes with the settings of the frame
 * @work: Memory for the calculation of the stripes
 * @io: Images
 * @mem: Addresses for the firmware
 * @num_cores: Number of cores that share the frame, 1 or 2
 * @request: Number of the frame
 *
 * Return: 0, or a negative error code if the hardware can't process the frame
 */
int ipe_packet_finish(struct ipe_packet *p, struct ipe_stripe_work *work,
		      const struct ipe_fw_config_io *io,
		      const struct ipe_packet_memory *mem,
		      unsigned int num_cores, u32 request)
{
	struct ipe_fw_frame *f = &p->frame;
	int i, ret;

	ret = ipe_stripe_frame(work, io, &p->settings, num_cores, &p->stripes,
			       ipe_stripe_max(io));
	if (ret)
		return ret;

	f->stripes = cpu_to_le32(mem->packet +
				 offsetof(struct ipe_packet, stripes));
	f->settings = cpu_to_le32(mem->packet +
				  offsetof(struct ipe_packet, settings));
	f->scratch = cpu_to_le32(mem->scratch);
	f->scratch_size = cpu_to_le32(mem->scratch_size);
	f->programs = cpu_to_le32(mem->programs);
	f->programs_size = cpu_to_le32(mem->programs_size);
	f->num_cores = cpu_to_le32(num_cores);
	f->list_base = cpu_to_le32(mem->packet +
				   offsetof(struct ipe_packet, lists));
	f->list_pre_ltm = LIST(pre_ltm);
	f->list_post_ltm = LIST(post_ltm);
	for (i = 0; i < IPE_NUM_STAGES; i++) {
		f->list_anr[i] = LIST(anr[i]);
		f->list_tf[i] = LIST(tf[i]);
	}
	f->sets[0].warp[0] = LIST(warp[0]);
	f->sets[0].warp[1] = LIST(warp[1]);
	f->request = cpu_to_le32(request);
	f->num_frame_sets = cpu_to_le32(1);

	for (i = 0; i < IPE_NUM_IMAGES; i++)
		if (io->images[i].format)
			ipe_packet_buffer(&f->sets[0].buffers[i],
					  &io->images[i], mem->images[i]);
	return 0;
}
