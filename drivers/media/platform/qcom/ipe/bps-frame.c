// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 BPS - images and packets of the frames
 */

#include <linux/math64.h>
#include <media/v4l2-isp.h>
#include <media/videobuf2-dma-contig.h>

#include "bps-packet.h"
#include "bps-stripe.h"
#include "ipe.h"
#include "../titan-pyramid.h"

static enum bps_bayer_order bayer_order_of(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_SGRBG10P:
		return BPS_BAYER_GRBG;
	case V4L2_PIX_FMT_SBGGR10P:
		return BPS_BAYER_BGGR;
	case V4L2_PIX_FMT_SGBRG10P:
		return BPS_BAYER_GBRG;
	default:
		return BPS_BAYER_RGGB;
	}
}

static u32 output_layout(const struct ipe_context *ctx,
			 struct titan_reduced_image *reduced)
{
	const struct v4l2_pix_format_mplane *pix =
		&ctx->nodes[IPE_NODE_OUTPUT0].format.fmt.pix_mp;

	return titan_pyramid_layout_num(pix->width, pix->height,
					pix->plane_fmt[0].bytesperline,
					TITAN_PYRAMID_REDUCED_MAX, reduced);
}

static void bps_frame_get_io(struct ipe_context *ctx, struct ipe_job *job,
			     union ipe_config_io *io)
{
	const struct v4l2_pix_format_mplane *in =
		&ctx->nodes[IPE_NODE_INPUT].format.fmt.pix_mp;
	const struct v4l2_pix_format_mplane *out =
		&ctx->nodes[IPE_NODE_OUTPUT0].format.fmt.pix_mp;
	const struct v4l2_pix_format_mplane *reg =
		&ctx->nodes[IPE_NODE_OUTPUT1].format.fmt.pix_mp;
	bool yuv = in->pixelformat == V4L2_PIX_FMT_QCOM_PD10;
	struct ipe_image_format images[BPS_NUM_IMAGES] = {
		[BPS_IN] = {
			.format = yuv ? (u32)IPE_FMT_PD10 : BPS_FMT_BAYER_10P,
			.width = in->width,
			.height = in->height,
			.stride = in->plane_fmt[0].bytesperline,
			.lines = yuv ? in->height / 2 : in->height,
		},
		[BPS_OUT_FULL] = {
			.format = IPE_FMT_P010,
			.width = out->width,
			.height = out->height,
			.stride = out->plane_fmt[0].bytesperline,
			.lines = out->height,
		},
	};
	struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED_MAX];
	unsigned int i;

	output_layout(ctx, reduced);
	for (i = 0; i < ARRAY_SIZE(reduced); i++)
		images[BPS_OUT_DS4 + i] = (struct ipe_image_format) {
			.format = IPE_FMT_PD10,
			.width = reduced[i].width,
			.height = reduced[i].height,
			.stride = reduced[i].stride,
			.lines = reduced[i].height / 2,
		};
	if (job->buffers[IPE_NODE_OUTPUT1])
		images[BPS_OUT_REG1] = (struct ipe_image_format) {
			.format = IPE_FMT_NV12,
			.width = reg->width,
			.height = reg->height,
			.stride = reg->plane_fmt[0].bytesperline,
			.lines = reg->height,
		};
	bps_packet_config_io(&io->bps, images, bayer_order_of(in->pixelformat));
}

static void bps_frame_get_sizes(const union ipe_config_io *io, size_t *packet,
				size_t *programs)
{
	*packet = bps_packet_size(&io->bps);
	*programs = bps_stripe_programs_size(&io->bps);
}

static int bps_frame_build(struct ipe_context *ctx, struct ipe_job *job)
{
	const struct bps_fw_config_io *io = &ctx->io.bps;
	struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED_MAX];
	struct bps_packet_memory mem = {
		.packet = job->packet_dma,
		.programs = job->packet_dma + ctx->packet_size,
		.programs_size = ctx->programs_size,
		.images = {
			[BPS_IN] = job_address(job, IPE_NODE_INPUT),
			[BPS_OUT_FULL] = job_address(job, IPE_NODE_OUTPUT0),
		},
	};
	struct bps_packet *p = job->packet;
	unsigned int i;
	int ret;

	output_layout(ctx, reduced);
	for (i = 0; i < ARRAY_SIZE(reduced); i++)
		mem.images[BPS_OUT_DS4 + i] =
			mem.images[BPS_OUT_FULL] + reduced[i].offset;
	if (job->buffers[IPE_NODE_OUTPUT1])
		mem.images[BPS_OUT_REG1] = job_address(job, IPE_NODE_OUTPUT1);

	bps_packet_init(p);
	ret = bps_params_apply(&ctx->params.bps, p, job->packet_dma, io);
	if (ret)
		return ret;
	ret = bps_packet_finish(p, io, &mem, job->cookie);
	if (ret)
		return ret;

	/* Assume the same share of the time for pixels as for the IPE */
	job->load.cycles = div_u64((u64)le32_to_cpu(p->stripes.pixels) * 180, 146);
	return 0;
}

static void bps_frame_reset_params(struct ipe_context *ctx)
{
	ctx->params.bps.enabled = 0;
}

static void bps_frame_store_params(struct ipe_context *ctx, unsigned int type,
				   const void *block)
{
	bps_params_store(&ctx->params.bps, type, block);
}

static int check_params_block(struct device *dev,
			      const struct v4l2_isp_block_header *block)
{
	if (block->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE)
		return 0;
	return bps_params_check(block->type, block);
}

#define PARAMS_INFO(_type, _struct)					\
	[BPS170_PARAMS_##_type] = {					\
		.size = sizeof(struct _struct),				\
		.block_validate = check_params_block,			\
	}

static const struct v4l2_isp_params_block_type_info params_info[] = {
	PARAMS_INFO(LINEARIZATION, vfe170_params_linearization),
	PARAMS_INFO(DEFECT_PIXELS, bps170_params_defect_pixels),
	PARAMS_INFO(CHANNEL_GAIN, vfe170_params_channel_gain),
	PARAMS_INFO(GREEN_IMBALANCE, bps170_params_green_imbalance),
	PARAMS_INFO(BAYER_NOISE_REDUCTION, bps170_params_bayer_noise_reduction),
	PARAMS_INFO(BLACK_LEVEL, vfe170_params_black_level),
	PARAMS_INFO(LENS_SHADING, vfe170_params_lens_shading),
	PARAMS_INFO(WHITE_BALANCE, bps170_params_white_balance),
	PARAMS_INFO(COLOR_CORRECTION, vfe170_params_color_correction),
	PARAMS_INFO(TONE_MAPPING, vfe170_params_tone_mapping),
	PARAMS_INFO(GAMMA, vfe170_params_gamma),
	PARAMS_INFO(COLOR_CONVERSION, vfe170_params_color_conversion),
	PARAMS_INFO(NOISE_REDUCTION, bps170_params_noise_reduction),
};

/* Turns raw images into YCbCr ones */
const struct ipe_engine bps_engine = {
	.card = "Qualcomm BPS",
	.params_format = V4L2_META_FMT_QCOM_BPS170_PARAMS,
	.max_params = BPS170_PARAMS_MAX_SIZE,
	.params = params_info,
	.num_params = ARRAY_SIZE(params_info),
	.reset_params = bps_frame_reset_params,
	.store_params = bps_frame_store_params,
	.get_io = bps_frame_get_io,
	.get_sizes = bps_frame_get_sizes,
	.build = bps_frame_build,
};

/* Only the noise reduction, for YCbCr images */
const struct ipe_engine bps_denoise_engine = {
	.card = "Qualcomm BPS",
	.params_format = V4L2_META_FMT_QCOM_BPS170_PARAMS,
	.max_params = BPS170_PARAMS_MAX_SIZE,
	.params = params_info,
	.num_params = ARRAY_SIZE(params_info),
	.reset_params = bps_frame_reset_params,
	.store_params = bps_frame_store_params,
	.get_io = bps_frame_get_io,
	.get_sizes = bps_frame_get_sizes,
	.build = bps_frame_build,
};
