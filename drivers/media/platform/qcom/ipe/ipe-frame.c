// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 IPE - images and packets of the frames
 */

#include <linux/dma-mapping.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <media/v4l2-isp.h>
#include <media/videobuf2-dma-contig.h>

#include "ipe.h"
#include "ipe-stripe.h"
#include "../titan-pyramid.h"

static const enum ipe_image node_images[] = {
	[IPE_NODE_INPUT] = IPE_IN_FULL,
	[IPE_NODE_OUTPUT0] = IPE_OUT_DISPLAY,
	[IPE_NODE_OUTPUT1] = IPE_OUT_VIDEO,
};

/* -----------------------------------------------------------------------------
 * Memory
 */

static void free_scratch(struct ipe_context *ctx)
{
	int i;

	for (i = 0; i < IPE_NUM_JOBS; i++) {
		if (ctx->jobs[i].scratch)
			dma_free_attrs(ctx->ipe->dev, ctx->scratch_size,
				       ctx->jobs[i].scratch,
				       ctx->jobs[i].scratch_dma,
				       DMA_ATTR_NO_KERNEL_MAPPING);
		ctx->jobs[i].scratch = NULL;
	}
	ctx->scratch_size = 0;
}

static int alloc_scratch(struct ipe_context *ctx, unsigned int num_jobs, size_t size)
{
	int i;

	size = PAGE_ALIGN(max_t(size_t, size, 1));
	if (size <= ctx->scratch_size)
		return 0;
	free_scratch(ctx);
	ctx->scratch_size = size;
	for (i = 0; i < num_jobs; i++) {
		ctx->jobs[i].scratch =
			dma_alloc_attrs(ctx->ipe->dev, size,
					&ctx->jobs[i].scratch_dma, GFP_KERNEL,
					DMA_ATTR_NO_KERNEL_MAPPING);
		if (!ctx->jobs[i].scratch) {
			free_scratch(ctx);
			return -ENOMEM;
		}
	}
	return 0;
}

static void free_references(struct ipe_context *ctx)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(ctx->references); i++) {
		if (ctx->references[i])
			dma_free_attrs(ctx->ipe->dev, ctx->reference_size,
				       ctx->references[i],
				       ctx->references_dma[i],
				       DMA_ATTR_NO_KERNEL_MAPPING);
		ctx->references[i] = NULL;
	}
	ctx->reference_size = 0;
}

static int alloc_references(struct ipe_context *ctx, size_t size)
{
	int i;

	size = PAGE_ALIGN(size);
	if (size == ctx->reference_size)
		return 0;
	free_references(ctx);
	if (!size)
		return 0;
	ctx->reference_size = size;
	for (i = 0; i < ARRAY_SIZE(ctx->references); i++) {
		ctx->references[i] =
			dma_alloc_attrs(ctx->ipe->dev, size, &ctx->references_dma[i],
					GFP_KERNEL, DMA_ATTR_NO_KERNEL_MAPPING);
		if (!ctx->references[i]) {
			free_references(ctx);
			return -ENOMEM;
		}
	}
	return 0;
}

/* No job is left */
void ipe_frame_free(struct ipe_context *ctx)
{
	free_scratch(ctx);
	free_references(ctx);
}

/* -----------------------------------------------------------------------------
 * Images
 */

static const struct v4l2_pix_format_mplane *get_format(const struct ipe_context *ctx,
						       enum ipe_node_id id)
{
	return &ctx->nodes[id].format.fmt.pix_mp;
}

static unsigned int num_reduced(const struct ipe_context *ctx)
{
	switch (get_format(ctx, IPE_NODE_INPUT)->pixelformat) {
	case V4L2_PIX_FMT_QCOM_P010_DS:
		return TITAN_PYRAMID_REDUCED;
	case V4L2_PIX_FMT_QCOM_P010_DS64:
		return TITAN_PYRAMID_REDUCED_MAX;
	default:
		return 0;
	}
}

/* The input and the references for the temporal filter have the same layout */
static size_t input_layout(const struct ipe_context *ctx,
			   struct titan_reduced_image *reduced)
{
	const struct v4l2_pix_format_mplane *pix =
		get_format(ctx, IPE_NODE_INPUT);

	return titan_pyramid_layout_num(pix->width, pix->height,
					pix->plane_fmt[0].bytesperline,
					num_reduced(ctx), reduced);
}

static void ipe_frame_get_io(struct ipe_context *ctx, struct ipe_job *job,
			     union ipe_config_io *io)
{
	struct ipe_image_format images[IPE_NUM_IMAGES] = {};
	struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED_MAX];
	unsigned int references = 0, i;

	for (i = 0; i < ARRAY_SIZE(node_images); i++) {
		const struct v4l2_pix_format_mplane *pix = get_format(ctx, i);

		if (!job->buffers[i])
			continue;
		images[node_images[i]] = (struct ipe_image_format) {
			.format = pix->pixelformat == V4L2_PIX_FMT_NV12 ?
				IPE_FMT_NV12 : IPE_FMT_P010,
			.width = pix->width,
			.height = pix->height,
			.stride = pix->plane_fmt[0].bytesperline,
			.lines = pix->height,
		};
	}

	input_layout(ctx, reduced);
	for (i = 0; i < num_reduced(ctx); i++)
		images[IPE_IN_DS4 + i] = (struct ipe_image_format) {
			.format = IPE_FMT_PD10,
			.width = reduced[i].width,
			.height = reduced[i].height,
			.stride = reduced[i].stride,
			.lines = reduced[i].height / 2,
		};

	/* The stages with a temporal filter need an image of the last frame */
	if (job->buffers[IPE_NODE_PARAMS])
		references = ipe_params_temporal_stages(&ctx->params.ipe,
							1 + num_reduced(ctx));
	for (i = 0; i < references; i++) {
		images[IPE_IN_REF_FULL + i] = images[IPE_IN_FULL + i];
		images[IPE_OUT_REF_FULL + i] = images[IPE_IN_FULL + i];
	}
	job->ordered = references;

	ipe_packet_config_io(&io->ipe, images);
}

static void ipe_frame_get_sizes(const union ipe_config_io *io, size_t *packet,
				size_t *programs)
{
	*packet = ipe_packet_size(&io->ipe);
	*programs = ipe_stripe_programs_size(&io->ipe);
}

static int ipe_frame_alloc(struct ipe_context *ctx, unsigned int num_jobs, u32 scratch)
{
	const struct ipe_fw_config_io *io = &ctx->io.ipe;
	struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED_MAX];
	int ret;

	dev_dbg(ctx->ipe->dev, "firmware needs %u bytes per frame\n", scratch);
	/* It keeps images in there as well */
	ret = alloc_scratch(ctx, num_jobs, scratch + TITAN_READ_AHEAD_LINES *
			    le32_to_cpu(io->images[IPE_IN_FULL].plane[0].stride));
	if (ret)
		return ret;
	return alloc_references(ctx, io->images[IPE_IN_REF_FULL].format ?
				input_layout(ctx, reduced) : 0);
}

/* -----------------------------------------------------------------------------
 * Packets
 */

static int ipe_frame_build(struct ipe_context *ctx, struct ipe_job *job)
{
	static const enum ipe_image full[] = {
		IPE_IN_FULL, IPE_IN_REF_FULL, IPE_OUT_REF_FULL
	};
	const struct ipe_fw_config_io *io = &ctx->io.ipe;
	struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED_MAX];
	bool temporal = io->images[IPE_IN_REF_FULL].format;
	unsigned int next = !ctx->last_reference, i, j;
	struct ipe_packet_memory mem = {
		.packet = job->packet_dma,
		.programs = job->packet_dma + ctx->packet_size,
		.programs_size = ctx->programs_size,
		.scratch = job->scratch_dma,
		.scratch_size = ctx->scratch_size,
	};
	struct ipe_packet *p = job->packet;
	int ret;

	for (i = 0; i < ARRAY_SIZE(node_images); i++)
		if (job->buffers[i])
			mem.images[node_images[i]] =
				vb2_dma_contig_plane_dma_addr(&job->buffers[i]->vb.vb2_buf,
							      0);
	if (temporal) {
		mem.images[IPE_IN_REF_FULL] =
			ctx->references_dma[ctx->last_reference];
		mem.images[IPE_OUT_REF_FULL] = ctx->references_dma[next];
	}
	input_layout(ctx, reduced);
	/* The packet leaves out the ones without a format */
	for (i = 0; i < num_reduced(ctx); i++)
		for (j = 0; j < ARRAY_SIZE(full); j++)
			mem.images[full[j] + 1 + i] =
				mem.images[full[j]] + reduced[i].offset;

	ipe_packet_init(p, io);
	if (job->buffers[IPE_NODE_PARAMS])
		ipe_params_apply(&ctx->params.ipe, p, job->packet_dma, io,
				 job->cookie, READ_ONCE(ctx->reference_valid));
	ret = ipe_packet_finish(p, ctx->ipe->stripe_work, io, &mem, 2,
				job->cookie);
	if (ret)
		return ret;

	/* One reference is read and the other one is written */
	job->load.bytes = ctx->reference_size * ARRAY_SIZE(ctx->references);
	/* Empirical share of the time that the cores spend on pixels */
	job->load.cycles = div_u64((u64)le32_to_cpu(p->stripes.pixels) * 180, 146);

	/* An error of the frame takes this back */
	ctx->last_reference = next;
	WRITE_ONCE(ctx->reference_valid, temporal);
	return 0;
}

/* -----------------------------------------------------------------------------
 * Parameters
 */

static void ipe_frame_reset_params(struct ipe_context *ctx)
{
	ctx->params.ipe.enabled = 0;
}

static void ipe_frame_store_params(struct ipe_context *ctx, unsigned int type,
				   const void *block)
{
	ipe_params_store(&ctx->params.ipe, type, block);
}

static int check_params_block(struct device *dev,
			      const struct v4l2_isp_block_header *block)
{
	if (block->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE)
		return 0;
	return ipe_params_check(block->type, block);
}

#define PARAMS_INFO(_type, _name)					\
	[IPE170_PARAMS_##_type] = {					\
		.size = sizeof(struct ipe170_params_##_name),		\
		.block_validate = check_params_block,			\
	}

static const struct v4l2_isp_params_block_type_info params_info[] = {
	PARAMS_INFO(NOISE_REDUCTION, noise_reduction),
	PARAMS_INFO(NOISE_REDUCTION_DS4, noise_reduction),
	PARAMS_INFO(NOISE_REDUCTION_DS16, noise_reduction),
	PARAMS_INFO(CHROMATIC_ABERRATION, chromatic_aberration),
	PARAMS_INFO(YUV_TO_RGB, yuv_to_rgb),
	PARAMS_INFO(LOCAL_TONE_MAPPING, local_tone_mapping),
	PARAMS_INFO(COLOR_CORRECTION, color_correction),
	PARAMS_INFO(GAMMA, gamma),
	PARAMS_INFO(COLOR_TABLE, color_table),
	PARAMS_INFO(RGB_TO_YUV, rgb_to_yuv),
	PARAMS_INFO(SHARPENING, sharpening),
	PARAMS_INFO(TEMPORAL_FILTER, temporal_filter),
	PARAMS_INFO(TEMPORAL_FILTER_DS4, temporal_filter),
	PARAMS_INFO(TEMPORAL_FILTER_DS16, temporal_filter),
};

const struct ipe_engine ipe_engine = {
	.card = "Qualcomm IPE",
	.params_format = V4L2_META_FMT_QCOM_IPE170_PARAMS,
	.max_params = IPE170_PARAMS_MAX_SIZE,
	.params = params_info,
	.num_params = ARRAY_SIZE(params_info),
	.reset_params = ipe_frame_reset_params,
	.store_params = ipe_frame_store_params,
	.get_io = ipe_frame_get_io,
	.get_sizes = ipe_frame_get_sizes,
	.alloc = ipe_frame_alloc,
	.build = ipe_frame_build,
};
