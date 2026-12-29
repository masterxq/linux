// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 IPE - video nodes and jobs
 *
 * Each image has a node of its own, and so have the parameters. A job takes one
 * buffer from every node that is streaming.
 */

#include <linux/dma-mapping.h>
#include <linux/minmax.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-isp.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-vmalloc.h>

#include "ipe.h"
#include "ipe-stripe.h"
#include "../titan-pyramid.h"

#define IPE_NAME		"qcom-ipe"

#define MIN_WIDTH		64
#define MIN_HEIGHT		64
#define MAX_WIDTH		5408
#define MAX_HEIGHT		4096
#define STRIDE_ALIGN		64

/* The firmware gives up after 1 s */
#define WATCHDOG_MS		2000

/* With a second failure in this time the engine is not used any more */
#define RESTART_INTERVAL_MS	10000

#define PARAMS_SIZE		v4l2_isp_buffer_size(IPE170_PARAMS_MAX_SIZE)

/* Room for the packet and the register programs of a job */
#define JOB_MEMORY		((IPE_HFI_SHARED_SIZE - IPE_HFI_PACKETS) / \
				 IPE_NUM_JOBS & ~0xfff)

struct ipe_format_info {
	u32 fourcc;
	enum ipe_format format;
	/* Bytes for the given number of pixels in a line of memory */
	unsigned int bytes;
	unsigned int pixels;
	/* Lines of memory for the given number of lines of the image */
	unsigned int lines_num;
	unsigned int lines_den;
};

static const struct ipe_format_info formats[] = {
	{ V4L2_PIX_FMT_NV12, IPE_FMT_NV12, 1, 1, 3, 2 },
	{ V4L2_PIX_FMT_P010, IPE_FMT_P010, 2, 1, 3, 2 },
	/* The image has the same layout, the reduced ones follow */
	{ V4L2_PIX_FMT_QCOM_P010_DS, IPE_FMT_P010, 2, 1, 3, 2 },
};

static const struct {
	const char *name;
	enum ipe_image image;
	bool output;
	/* Range of the formats */
	unsigned int first_format;
	unsigned int num_formats;
} node_info[IPE_NUM_NODES] = {
	[IPE_NODE_INPUT] = { "input", IPE_IN_FULL, true, 1, 2 },
	[IPE_NODE_OUTPUT0] = { "output0", IPE_OUT_DISPLAY, false, 0, 2 },
	[IPE_NODE_OUTPUT1] = { "output1", IPE_OUT_VIDEO, false, 0, 2 },
	[IPE_NODE_PARAMS] = { "params", IPE_NUM_IMAGES, true },
};

static struct ipe_buffer *to_ipe_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct ipe_buffer, vb);
}

static const struct ipe_format_info *find_format(const struct ipe_node *node,
						 u32 fourcc)
{
	unsigned int first = node_info[node->id].first_format, i;

	for (i = first; i < first + node_info[node->id].num_formats; i++)
		if (formats[i].fourcc == fourcc)
			return &formats[i];
	return &formats[first];
}

/* -----------------------------------------------------------------------------
 * Jobs
 */

static void finish_buffers(struct ipe_buffer **buffers,
			   enum vb2_buffer_state state)
{
	struct ipe_buffer *input = buffers[IPE_NODE_INPUT];
	int i;

	for (i = 0; i < IPE_NUM_NODES; i++) {
		struct ipe_buffer *buf = buffers[i];

		if (!buf)
			continue;
		if (!node_info[i].output && input) {
			buf->vb.vb2_buf.timestamp =
				input->vb.vb2_buf.timestamp;
			buf->vb.sequence = input->vb.sequence;
			buf->vb.field = V4L2_FIELD_NONE;
		}
	}
	for (i = 0; i < IPE_NUM_NODES; i++)
		if (buffers[i])
			vb2_buffer_done(&buffers[i]->vb.vb2_buf, state);
}

/* The job is free as soon as the lock is released */
static bool finish_job(struct ipe *ipe, struct ipe_job *job, u32 cookie,
		       enum vb2_buffer_state state)
{
	struct ipe_buffer *buffers[IPE_NUM_NODES];

	scoped_guard(spinlock_irqsave, &ipe->lock) {
		if (!job->busy || job->cookie != cookie)
			return false;
		memcpy(buffers, job->buffers, sizeof(buffers));
	}
	finish_buffers(buffers, state);
	scoped_guard(spinlock_irqsave, &ipe->lock)
		job->busy = false;
	wake_up_all(&ipe->idle);
	return true;
}

static bool jobs_busy(struct ipe *ipe)
{
	int i;

	guard(spinlock_irqsave)(&ipe->lock);

	for (i = 0; i < IPE_NUM_JOBS; i++)
		if (ipe->jobs[i].busy)
			return true;
	return false;
}

/* Collect the buffers for a job. Returns NULL if there is nothing to do. */
static struct ipe_job *take_job(struct ipe *ipe)
{
	struct ipe_job *job;
	int i;

	guard(spinlock_irqsave)(&ipe->lock);

	job = &ipe->jobs[ipe->next_job];
	if (ipe->suspended || ipe->failed || ipe->broken || job->busy)
		return NULL;
	if (!ipe->nodes[IPE_NODE_INPUT].streaming ||
	    (!ipe->nodes[IPE_NODE_OUTPUT0].streaming &&
	     !ipe->nodes[IPE_NODE_OUTPUT1].streaming))
		return NULL;
	for (i = 0; i < IPE_NUM_NODES; i++)
		if (ipe->nodes[i].streaming &&
		    list_empty(&ipe->nodes[i].buffers))
			return NULL;

	for (i = 0; i < IPE_NUM_NODES; i++) {
		job->buffers[i] = NULL;
		if (!ipe->nodes[i].streaming)
			continue;
		job->buffers[i] = list_first_entry(&ipe->nodes[i].buffers,
						   struct ipe_buffer, list);
		list_del(&job->buffers[i]->list);
	}
	job->buffers[IPE_NODE_INPUT]->vb.sequence = ipe->sequence++;
	job->busy = true;
	job->cookie = ++ipe->next_cookie;
	ipe->next_job = (ipe->next_job + 1) % IPE_NUM_JOBS;
	return job;
}

static void free_scratch(struct ipe *ipe)
{
	int i;

	for (i = 0; i < IPE_NUM_JOBS; i++) {
		if (ipe->jobs[i].scratch)
			dma_free_attrs(ipe->dev, ipe->scratch_size,
				       ipe->jobs[i].scratch,
				       ipe->jobs[i].scratch_dma,
				       DMA_ATTR_NO_KERNEL_MAPPING);
		ipe->jobs[i].scratch = NULL;
	}
	ipe->scratch_size = 0;
}

static int alloc_scratch(struct ipe *ipe, size_t size)
{
	int i;

	size = PAGE_ALIGN(max_t(size_t, size, 1));
	if (size <= ipe->scratch_size)
		return 0;
	free_scratch(ipe);
	ipe->scratch_size = size;
	for (i = 0; i < IPE_NUM_JOBS; i++) {
		ipe->jobs[i].scratch =
			dma_alloc_attrs(ipe->dev, size,
					&ipe->jobs[i].scratch_dma, GFP_KERNEL,
					DMA_ATTR_NO_KERNEL_MAPPING);
		if (!ipe->jobs[i].scratch) {
			free_scratch(ipe);
			return -ENOMEM;
		}
	}
	return 0;
}

static void free_references(struct ipe *ipe)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(ipe->references); i++) {
		if (ipe->references[i])
			dma_free_attrs(ipe->dev, ipe->reference_size,
				       ipe->references[i],
				       ipe->references_dma[i],
				       DMA_ATTR_NO_KERNEL_MAPPING);
		ipe->references[i] = NULL;
	}
	ipe->reference_size = 0;
}

static int alloc_references(struct ipe *ipe, size_t size)
{
	int i;

	size = PAGE_ALIGN(size);
	if (size == ipe->reference_size)
		return 0;
	free_references(ipe);
	if (!size)
		return 0;
	ipe->reference_size = size;
	for (i = 0; i < ARRAY_SIZE(ipe->references); i++) {
		ipe->references[i] =
			dma_alloc_attrs(ipe->dev, size, &ipe->references_dma[i],
					GFP_KERNEL, DMA_ATTR_NO_KERNEL_MAPPING);
		if (!ipe->references[i]) {
			free_references(ipe);
			return -ENOMEM;
		}
	}
	return 0;
}

static bool has_reduced_images(struct ipe *ipe)
{
	return ipe->nodes[IPE_NODE_INPUT].format.fmt.pix_mp.pixelformat ==
	       V4L2_PIX_FMT_QCOM_P010_DS;
}

/* The input and the references for the temporal filter have the same layout */
static size_t input_layout(struct ipe *ipe, struct titan_reduced_image *reduced)
{
	const struct v4l2_pix_format_mplane *pix =
		&ipe->nodes[IPE_NODE_INPUT].format.fmt.pix_mp;

	return titan_pyramid_layout(pix->width, pix->height,
				    pix->plane_fmt[0].bytesperline, reduced);
}

/* Number of stages that need an image of the last frame */
static unsigned int num_references(struct ipe *ipe, const struct ipe_job *job)
{
	if (!job->buffers[IPE_NODE_PARAMS])
		return 0;
	return ipe_params_temporal_stages(&ipe->params,
					  has_reduced_images(ipe) ?
					  1 + TITAN_PYRAMID_REDUCED : 1);
}

static void get_images(struct ipe *ipe, struct ipe_job *job,
		       struct ipe_image_format *images)
{
	unsigned int references = num_references(ipe, job);
	int i;

	memset(images, 0, sizeof(*images) * IPE_NUM_IMAGES);
	for (i = 0; i < IPE_NODE_PARAMS; i++) {
		struct ipe_image_format *image = &images[node_info[i].image];
		struct ipe_node *node = &ipe->nodes[i];
		const struct v4l2_pix_format_mplane *pix =
			&node->format.fmt.pix_mp;

		if (!job->buffers[i] || i == IPE_NODE_PARAMS)
			continue;
		image->format = find_format(node, pix->pixelformat)->format;
		image->width = pix->width;
		image->height = pix->height;
		image->stride = pix->plane_fmt[0].bytesperline;
		image->lines = pix->height;
	}

	if (has_reduced_images(ipe)) {
		struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED];

		input_layout(ipe, reduced);
		for (i = 0; i < TITAN_PYRAMID_REDUCED; i++)
			images[IPE_IN_DS4 + i] = (struct ipe_image_format) {
				.format = IPE_FMT_PD10,
				.width = reduced[i].width,
				.height = reduced[i].height,
				.stride = reduced[i].stride,
				.lines = reduced[i].height / 2,
			};
	}
	for (i = 0; i < references; i++) {
		images[IPE_IN_REF_FULL + i] = images[IPE_IN_FULL + i];
		images[IPE_OUT_REF_FULL + i] = images[IPE_IN_FULL + i];
	}
}

static int wait_for_other_jobs(struct ipe *ipe, struct ipe_job *job)
{
	int i;

	for (i = 0; i < IPE_NUM_JOBS; i++)
		if (&ipe->jobs[i] != job &&
		    !wait_event_timeout(ipe->idle,
					!READ_ONCE(ipe->jobs[i].busy),
					msecs_to_jiffies(WATCHDOG_MS)))
			return -ETIMEDOUT;
	return 0;
}

/* Tell the firmware about the images. No job may be running. */
static int configure(struct ipe *ipe, const struct ipe_fw_config_io *io)
{
	struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED];
	u32 scratch_size;
	int ret;

	ipe->reference_valid = false;
	if (ipe->configured) {
		ipe_hfi_close(&ipe->hfi, ipe->handle);
		ipe->configured = false;
	}

	ipe->io = *io;
	ipe->packet_size = ALIGN(ipe_packet_size(io), 4096);
	if (ipe->packet_size + ipe_stripe_programs_size(io) > JOB_MEMORY)
		return -EINVAL;

	*ipe->io_shared = *io;
	ret = ipe_hfi_open(&ipe->hfi, &ipe->handle);
	if (ret)
		return ret;
	ret = ipe_hfi_config_io(&ipe->hfi, ipe->handle, ipe->io_dma,
				&scratch_size);
	if (!ret) {
		dev_dbg(ipe->dev, "firmware needs %u bytes per frame\n",
			scratch_size);
		/* It keeps images in there as well */
		ret = alloc_scratch(ipe, scratch_size + TITAN_READ_AHEAD_LINES *
				    le32_to_cpu(io->images[IPE_IN_FULL].plane[0].stride));
	}
	if (!ret)
		ret = alloc_references(ipe, io->images[IPE_IN_REF_FULL].format ?
				       input_layout(ipe, reduced) : 0);
	if (ret) {
		ipe_hfi_close(&ipe->hfi, ipe->handle);
		return ret;
	}
	ipe->configured = true;
	return 0;
}

static u64 buffer_bytes(struct ipe *ipe, struct ipe_job *job)
{
	/* One of them is read and the other one is written */
	u64 bytes = ipe->reference_size * ARRAY_SIZE(ipe->references);
	int i;

	for (i = 0; i < IPE_NODE_PARAMS; i++)
		if (job->buffers[i])
			bytes += vb2_plane_size(&job->buffers[i]->vb.vb2_buf, 0);
	return bytes;
}

static void update_params(struct ipe *ipe,
			  const struct v4l2_isp_params_buffer *buffer)
{
	const struct v4l2_isp_block_header *block;
	size_t offset;

	for (offset = 0; offset < buffer->data_size; offset += block->size) {
		block = (const void *)&buffer->data[offset];
		ipe_params_store(&ipe->params, block->type,
				 block->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE ?
				 NULL : block);
	}
}

static int run_job(struct ipe *ipe, struct ipe_job *job)
{
	struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED];
	bool temporal = ipe->io.images[IPE_IN_REF_FULL].format;
	unsigned int next = !ipe->last_reference;
	struct ipe_packet_memory mem = {};
	int i, ret;

	for (i = 0; i < IPE_NODE_PARAMS; i++)
		if (job->buffers[i])
			mem.images[node_info[i].image] =
				vb2_dma_contig_plane_dma_addr(&job->buffers[i]->vb.vb2_buf,
							      0);
	if (temporal) {
		mem.images[IPE_IN_REF_FULL] =
			ipe->references_dma[ipe->last_reference];
		mem.images[IPE_OUT_REF_FULL] = ipe->references_dma[next];
	}
	input_layout(ipe, reduced);
	for (i = 0; i < TITAN_PYRAMID_REDUCED; i++) {
		static const enum ipe_image images[] = {
			IPE_IN_FULL, IPE_IN_REF_FULL, IPE_OUT_REF_FULL
		};
		int j;

		/* The packet leaves out the ones without a format */
		for (j = 0; j < ARRAY_SIZE(images); j++)
			mem.images[images[j] + 1 + i] =
				mem.images[images[j]] + reduced[i].offset;
	}
	mem.packet = job->packet_dma;
	mem.programs = job->packet_dma + ipe->packet_size;
	mem.programs_size = ipe_stripe_programs_size(&ipe->io);
	mem.scratch = job->scratch_dma;
	mem.scratch_size = ipe->scratch_size;

	ipe_packet_init(job->packet, &ipe->io);
	if (job->buffers[IPE_NODE_PARAMS])
		ipe_params_apply(&ipe->params, job->packet, job->packet_dma,
				 &ipe->io, job->cookie,
				 READ_ONCE(ipe->reference_valid));
	ret = ipe_packet_finish(job->packet, ipe->stripe_work, &ipe->io, &mem,
				2, job->cookie);
	if (ret)
		return ret;

	/* Empirical share of the time that the cores spend on pixels */
	ret = ipe_set_load(ipe, buffer_bytes(ipe, job),
			   div_u64((u64)le32_to_cpu(job->packet->stripes.pixels) *
				   180, 146));
	if (ret)
		return ret;

	/* An error of the frame takes this back */
	ipe->last_reference = next;
	WRITE_ONCE(ipe->reference_valid, temporal);

	job->start = ktime_get();
	return ipe_hfi_frame(&ipe->hfi, ipe->handle, job->packet_dma,
			     job->cookie);
}

/* Start the firmware again and return the frames it still had */
static void recover(struct ipe *ipe)
{
	ktime_t now = ktime_get();
	bool broken;
	int i, ret;

	/* Runtime PM must not turn it off at the same time */
	pm_runtime_get_noresume(ipe->dev);
	pm_runtime_barrier(ipe->dev);
	/* It has been turned off, the next start is a new one anyway */
	if (!READ_ONCE(ipe->failed))
		goto out;

	dev_err(ipe->dev, "restart of the firmware\n");
	broken = ipe->last_restart &&
		 ktime_ms_delta(now, ipe->last_restart) < RESTART_INTERVAL_MS;
	ipe->last_restart = now;
	ipe->configured = false;

	/* Runtime PM thinks that it is off if the system has failed to resume it */
	if (pm_runtime_status_suspended(ipe->dev))
		ret = pm_runtime_resume(ipe->dev);
	else
		ret = ipe_restart(ipe);

	/* The cores use the buffers until they are reset */
	for (i = 0; i < IPE_NUM_JOBS; i++)
		finish_job(ipe, &ipe->jobs[i], ipe->jobs[i].cookie,
			   VB2_BUF_STATE_ERROR);

	if (ret < 0)
		dev_err(ipe->dev, "restart fails: %d\n", ret);
	if (ret < 0 || broken)
		dev_err(ipe->dev, "too many failures, not used any more\n");
	scoped_guard(spinlock_irqsave, &ipe->lock) {
		ipe->failed = false;
		ipe->broken |= ret < 0 || broken;
	}
out:
	pm_runtime_mark_last_busy(ipe->dev);
	pm_runtime_put_autosuspend(ipe->dev);
}

/* Return what is queued to the nodes that stream */
static void fail_buffers(struct ipe *ipe)
{
	struct ipe_buffer *buf, *next;
	LIST_HEAD(buffers);
	int i;

	scoped_guard(spinlock_irqsave, &ipe->lock)
		for (i = 0; i < IPE_NUM_NODES; i++)
			if (ipe->nodes[i].streaming)
				list_splice_tail_init(&ipe->nodes[i].buffers,
						      &buffers);
	list_for_each_entry_safe(buf, next, &buffers, list)
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
}

static void ipe_work(struct work_struct *work)
{
	struct ipe *ipe = container_of(work, struct ipe, work);
	struct ipe_image_format images[IPE_NUM_IMAGES];
	struct ipe_fw_config_io io;
	struct ipe_job *job;
	bool changed;
	int ret;

	if (READ_ONCE(ipe->failed) && !READ_ONCE(ipe->suspended))
		recover(ipe);

	if (READ_ONCE(ipe->broken))
		fail_buffers(ipe);

	while ((job = take_job(ipe))) {
		if (job->buffers[IPE_NODE_PARAMS])
			update_params(ipe, job->buffers[IPE_NODE_PARAMS]->params);
		get_images(ipe, job, images);
		ipe_packet_config_io(&io, images);
		ret = 0;
		changed = !ipe->configured || memcmp(&io, &ipe->io, sizeof(io));
		/* The temporal filter needs the result of the last job */
		if (changed || io.images[IPE_IN_REF_FULL].format)
			ret = wait_for_other_jobs(ipe, job);
		if (!ret && changed)
			ret = configure(ipe, &io);
		if (!ret) {
			mod_delayed_work(system_dfl_wq, &ipe->watchdog,
					 msecs_to_jiffies(WATCHDOG_MS));
			ret = run_job(ipe, job);
		}
		if (ret) {
			dev_err_ratelimited(ipe->dev, "frame fails: %d\n", ret);
			ipe->reference_valid = false;
			finish_job(ipe, job, job->cookie, VB2_BUF_STATE_ERROR);
			if (ipe->hfi.failed)
				ipe_video_failed(ipe);
		}
	}
}

static void ipe_watchdog(struct work_struct *work)
{
	struct ipe *ipe = container_of(work, struct ipe, watchdog.work);

	if (!jobs_busy(ipe))
		return;
	dev_err(ipe->dev, "no answer to a frame\n");
	ipe->hfi.failed = true;
	ipe_video_failed(ipe);
}

/* Called from the interrupt thread */
void ipe_video_frame_done(struct ipe *ipe, u32 cookie, int error)
{
	int i;

	for (i = 0; i < IPE_NUM_JOBS; i++) {
		struct ipe_job *job = &ipe->jobs[i];

		if (job->cookie != cookie)
			continue;
		dev_dbg(ipe->dev, "frame %u: %lld us, result %d\n", cookie,
			ktime_us_delta(ktime_get(), job->start), error);
		if (error)
			WRITE_ONCE(ipe->reference_valid, false);
		finish_job(ipe, job, cookie, error ? VB2_BUF_STATE_ERROR :
			   VB2_BUF_STATE_DONE);
	}
	mod_delayed_work(system_dfl_wq, &ipe->watchdog,
			 msecs_to_jiffies(WATCHDOG_MS));
	queue_work(ipe->wq, &ipe->work);
}

void ipe_video_failed(struct ipe *ipe)
{
	scoped_guard(spinlock_irqsave, &ipe->lock)
		ipe->failed = true;
	queue_work(ipe->wq, &ipe->work);
}

/* No job is left. The references are large, do not keep them without a user */
void ipe_video_powered_off(struct ipe *ipe)
{
	/* The last interrupt may have started it again */
	cancel_delayed_work_sync(&ipe->watchdog);
	scoped_guard(spinlock_irqsave, &ipe->lock)
		ipe->failed = false;
	ipe->configured = false;
	free_references(ipe);
}

void ipe_video_suspend(struct ipe *ipe)
{
	scoped_guard(spinlock_irqsave, &ipe->lock)
		ipe->suspended = true;
	flush_work(&ipe->work);
	if (!wait_event_timeout(ipe->idle, !jobs_busy(ipe),
				msecs_to_jiffies(WATCHDOG_MS)))
		ipe->hfi.failed = true;
	cancel_delayed_work_sync(&ipe->watchdog);
}

/* With @failed the work tries to start the firmware again */
void ipe_video_resume(struct ipe *ipe, bool failed)
{
	int i;

	/* The firmware has forgotten these */
	for (i = 0; i < IPE_NUM_JOBS; i++)
		finish_job(ipe, &ipe->jobs[i], ipe->jobs[i].cookie,
			   VB2_BUF_STATE_ERROR);
	scoped_guard(spinlock_irqsave, &ipe->lock) {
		ipe->suspended = false;
		ipe->failed = failed;
	}
	queue_work(ipe->wq, &ipe->work);
}

/* -----------------------------------------------------------------------------
 * Buffer queues
 */

static int ipe_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			   unsigned int *num_planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct ipe_node *node = vb2_get_drv_priv(q);
	unsigned int size = node->format.fmt.pix_mp.plane_fmt[0].sizeimage;

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < size ? -EINVAL : 0;
	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int ipe_buf_prepare(struct vb2_buffer *vb)
{
	struct ipe_node *node = vb2_get_drv_priv(vb->vb2_queue);
	const struct v4l2_pix_format_mplane *pix = &node->format.fmt.pix_mp;
	unsigned int size = pix->plane_fmt[0].sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (!node_info[node->id].output)
		vb2_set_plane_payload(vb, 0, size);
	return 0;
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

static int ipe_params_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
				  unsigned int *num_planes, unsigned int sizes[],
				  struct device *alloc_devs[])
{
	if (*num_planes)
		return *num_planes != 1 || sizes[0] < PARAMS_SIZE ? -EINVAL : 0;
	*num_planes = 1;
	sizes[0] = PARAMS_SIZE;
	return 0;
}

static int ipe_params_buf_init(struct vb2_buffer *vb)
{
	struct ipe_buffer *buf = to_ipe_buffer(vb);

	buf->params = kvmalloc(PARAMS_SIZE, GFP_KERNEL);
	return buf->params ? 0 : -ENOMEM;
}

static void ipe_params_buf_cleanup(struct vb2_buffer *vb)
{
	kvfree(to_ipe_buffer(vb)->params);
}

static int ipe_params_buf_prepare(struct vb2_buffer *vb)
{
	struct ipe_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct ipe_buffer *buf = to_ipe_buffer(vb);
	struct device *dev = node->ipe->dev;
	int ret;

	ret = v4l2_isp_params_validate_buffer_size(dev, vb, PARAMS_SIZE);
	if (ret)
		return ret;
	memcpy(buf->params, vb2_plane_vaddr(vb, 0), vb2_get_plane_payload(vb, 0));
	return v4l2_isp_params_validate_buffer(dev, vb, buf->params, params_info,
					       ARRAY_SIZE(params_info));
}

static int ipe_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static void ipe_buf_queue(struct vb2_buffer *vb)
{
	struct ipe_node *node = vb2_get_drv_priv(vb->vb2_queue);

	scoped_guard(spinlock_irqsave, &node->ipe->lock)
		list_add_tail(&to_ipe_buffer(vb)->list, &node->buffers);
	queue_work(node->ipe->wq, &node->ipe->work);
}

static void return_buffers(struct ipe_node *node, enum vb2_buffer_state state)
{
	struct ipe_buffer *buf, *next;
	LIST_HEAD(buffers);

	scoped_guard(spinlock_irqsave, &node->ipe->lock)
		list_splice_init(&node->buffers, &buffers);
	list_for_each_entry_safe(buf, next, &buffers, list)
		vb2_buffer_done(&buf->vb.vb2_buf, state);
}

static int ipe_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct ipe_node *node = vb2_get_drv_priv(q);
	struct ipe *ipe = node->ipe;
	int ret;

	ret = READ_ONCE(ipe->broken) ? -EIO :
				       pm_runtime_resume_and_get(ipe->dev);
	if (ret) {
		return_buffers(node, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	if (node->id == IPE_NODE_PARAMS) {
		/* Nothing is left of the last user */
		flush_work(&ipe->work);
		ipe->params.enabled = 0;
		ipe->reference_valid = false;
	}
	scoped_guard(spinlock_irqsave, &ipe->lock) {
		node->streaming = true;
		if (node->id == IPE_NODE_INPUT)
			ipe->sequence = 0;
	}
	queue_work(ipe->wq, &ipe->work);
	return 0;
}

static void ipe_stop_streaming(struct vb2_queue *q)
{
	struct ipe_node *node = vb2_get_drv_priv(q);
	struct ipe *ipe = node->ipe;

	scoped_guard(spinlock_irqsave, &ipe->lock)
		node->streaming = false;
	return_buffers(node, VB2_BUF_STATE_ERROR);
	/* The watchdog ends jobs that hang */
	vb2_wait_for_all_buffers(q);
	flush_work(&ipe->work);
	pm_runtime_mark_last_busy(ipe->dev);
	pm_runtime_put_autosuspend(ipe->dev);
}

static const struct vb2_ops ipe_queue_ops = {
	.queue_setup = ipe_queue_setup,
	.buf_prepare = ipe_buf_prepare,
	.buf_out_validate = ipe_buf_out_validate,
	.buf_queue = ipe_buf_queue,
	.start_streaming = ipe_start_streaming,
	.stop_streaming = ipe_stop_streaming,
};

static const struct vb2_ops ipe_params_queue_ops = {
	.queue_setup = ipe_params_queue_setup,
	.buf_init = ipe_params_buf_init,
	.buf_cleanup = ipe_params_buf_cleanup,
	.buf_prepare = ipe_params_buf_prepare,
	.buf_out_validate = ipe_buf_out_validate,
	.buf_queue = ipe_buf_queue,
	.start_streaming = ipe_start_streaming,
	.stop_streaming = ipe_stop_streaming,
};

/* -----------------------------------------------------------------------------
 * Ioctls
 */

static int ipe_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, IPE_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Qualcomm IPE", sizeof(cap->card));
	return 0;
}

static int ipe_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct ipe_node *node = video_drvdata(file);

	if (f->index >= node_info[node->id].num_formats)
		return -EINVAL;
	f->pixelformat =
		formats[node_info[node->id].first_format + f->index].fourcc;
	return 0;
}

static int ipe_enum_framesizes(struct file *file, void *fh,
			       struct v4l2_frmsizeenum *fsize)
{
	struct ipe_node *node = video_drvdata(file);

	if (fsize->index ||
	    find_format(node, fsize->pixel_format)->fourcc != fsize->pixel_format)
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MIN_WIDTH;
	fsize->stepwise.max_width = MAX_WIDTH;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = MIN_HEIGHT;
	fsize->stepwise.max_height = MAX_HEIGHT;
	fsize->stepwise.step_height = 2;
	return 0;
}

static void adjust_format(const struct ipe_node *node, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct v4l2_plane_pix_format *plane = &pix->plane_fmt[0];
	const struct ipe_format_info *info = find_format(node, pix->pixelformat);
	unsigned int stride;

	pix->pixelformat = info->fourcc;
	pix->width = clamp(pix->width, MIN_WIDTH, MAX_WIDTH) & ~1;
	pix->height = clamp(pix->height, MIN_HEIGHT, MAX_HEIGHT) & ~1;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->flags = 0;
	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT) {
		pix->colorspace = V4L2_COLORSPACE_SRGB;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
		pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
		pix->xfer_func = V4L2_XFER_FUNC_SRGB;
	}

	stride = pix->width / info->pixels * info->bytes;
	stride = clamp(plane->bytesperline, stride, 4 * stride);
	plane->bytesperline = ALIGN(stride, STRIDE_ALIGN);
	plane->sizeimage = plane->bytesperline * pix->height *
		info->lines_num / info->lines_den;
	if (info->fourcc == V4L2_PIX_FMT_QCOM_P010_DS) {
		struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED];

		plane->sizeimage = titan_pyramid_layout(pix->width, pix->height,
							plane->bytesperline,
							reduced);
	} else if (node_info[node->id].output) {
		plane->sizeimage += TITAN_READ_AHEAD_LINES *
			plane->bytesperline;
	}
	memset(plane->reserved, 0, sizeof(plane->reserved));
	memset(pix->reserved, 0, sizeof(pix->reserved));
}

static int ipe_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct ipe_node *node = video_drvdata(file);

	*f = node->format;
	return 0;
}

static int ipe_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	adjust_format(video_drvdata(file), f);
	return 0;
}

static int ipe_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct ipe_node *node = video_drvdata(file);

	if (vb2_is_busy(&node->queue))
		return -EBUSY;
	/* Tell the user before the buffers get allocated */
	if (READ_ONCE(node->ipe->broken))
		return -EIO;
	adjust_format(node, f);
	node->format = *f;
	return 0;
}

static const struct v4l2_ioctl_ops ipe_ioctl_ops = {
	.vidioc_querycap = ipe_querycap,
	.vidioc_enum_fmt_vid_cap = ipe_enum_fmt,
	.vidioc_enum_fmt_vid_out = ipe_enum_fmt,
	.vidioc_enum_framesizes = ipe_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = ipe_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = ipe_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = ipe_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = ipe_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = ipe_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = ipe_s_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static int ipe_enum_fmt_params(struct file *file, void *fh,
			       struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_QCOM_IPE170_PARAMS;
	return 0;
}

static int ipe_g_fmt_params(struct file *file, void *fh, struct v4l2_format *f)
{
	memset(&f->fmt, 0, sizeof(f->fmt));
	f->fmt.meta.dataformat = V4L2_META_FMT_QCOM_IPE170_PARAMS;
	f->fmt.meta.buffersize = PARAMS_SIZE;
	return 0;
}

static const struct v4l2_ioctl_ops ipe_params_ioctl_ops = {
	.vidioc_querycap = ipe_querycap,
	.vidioc_enum_fmt_meta_out = ipe_enum_fmt_params,
	.vidioc_g_fmt_meta_out = ipe_g_fmt_params,
	.vidioc_try_fmt_meta_out = ipe_g_fmt_params,
	.vidioc_s_fmt_meta_out = ipe_g_fmt_params,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations ipe_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

/* -----------------------------------------------------------------------------
 * Registration
 */

static int init_node(struct ipe *ipe, enum ipe_node_id id)
{
	bool output = node_info[id].output, params = id == IPE_NODE_PARAMS;
	struct ipe_node *node = &ipe->nodes[id];
	struct video_device *vdev = &node->vdev;
	struct vb2_queue *q = &node->queue;
	int ret;

	node->ipe = ipe;
	node->id = id;
	mutex_init(&node->lock);
	INIT_LIST_HEAD(&node->buffers);
	if (params) {
		q->type = V4L2_BUF_TYPE_META_OUTPUT;
	} else {
		q->type = output ? V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE :
				   V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		node->format.type = q->type;
		node->format.fmt.pix_mp.width = 1920;
		node->format.fmt.pix_mp.height = 1080;
		adjust_format(node, &node->format);
	}

	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = node;
	q->ops = params ? &ipe_params_queue_ops : &ipe_queue_ops;
	q->mem_ops = params ? &vb2_vmalloc_memops : &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct ipe_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->dev = ipe->dev;
	q->lock = &node->lock;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	snprintf(vdev->name, sizeof(vdev->name), "%s-%s", IPE_NAME,
		 node_info[id].name);
	vdev->v4l2_dev = &ipe->v4l2_dev;
	vdev->fops = &ipe_fops;
	vdev->ioctl_ops = params ? &ipe_params_ioctl_ops : &ipe_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &node->lock;
	vdev->queue = q;
	vdev->vfl_dir = output ? VFL_DIR_TX : VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_IO_MC |
		(params ? V4L2_CAP_META_OUTPUT :
		 output ? V4L2_CAP_VIDEO_OUTPUT_MPLANE :
			  V4L2_CAP_VIDEO_CAPTURE_MPLANE);
	video_set_drvdata(vdev, node);

	node->pad.flags = output ? MEDIA_PAD_FL_SOURCE : MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &node->pad);
	if (ret)
		return ret;
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;

	if (output)
		ret = media_create_pad_link(&vdev->entity, 0, &ipe->sd.entity,
					    id, MEDIA_LNK_FL_IMMUTABLE |
					    MEDIA_LNK_FL_ENABLED);
	else
		ret = media_create_pad_link(&ipe->sd.entity, id, &vdev->entity,
					    0, MEDIA_LNK_FL_IMMUTABLE |
					    MEDIA_LNK_FL_ENABLED);
	if (ret)
		vb2_video_unregister_device(vdev);
	return ret;
}

static const struct v4l2_subdev_ops ipe_subdev_ops = {
};

int ipe_video_init(struct ipe *ipe)
{
	int i, num = 0, ret;

	BUILD_BUG_ON(JOB_MEMORY < SZ_1M);

	spin_lock_init(&ipe->lock);
	init_waitqueue_head(&ipe->idle);
	INIT_WORK(&ipe->work, ipe_work);
	INIT_DELAYED_WORK(&ipe->watchdog, ipe_watchdog);

	/* Room for CONFIG_IO in front of the packets */
	ipe->io_shared = ipe->hfi.shared + IPE_HFI_PACKETS - SZ_4K;
	ipe->io_dma = ipe->hfi.shared_dma + IPE_HFI_PACKETS - SZ_4K;
	for (i = 0; i < IPE_NUM_JOBS; i++) {
		size_t offset = IPE_HFI_PACKETS + i * JOB_MEMORY;

		ipe->jobs[i].packet = ipe->hfi.shared + offset;
		ipe->jobs[i].packet_dma = ipe->hfi.shared_dma + offset;
	}
	ipe->stripe_work = devm_kzalloc(ipe->dev, ipe_stripe_work_size(),
					GFP_KERNEL);
	if (!ipe->stripe_work)
		return -ENOMEM;

	ipe->wq = alloc_ordered_workqueue(IPE_NAME, WQ_HIGHPRI);
	if (!ipe->wq)
		return -ENOMEM;

	ipe->mdev.dev = ipe->dev;
	strscpy(ipe->mdev.model, IPE_NAME, sizeof(ipe->mdev.model));
	media_device_init(&ipe->mdev);
	ipe->v4l2_dev.mdev = &ipe->mdev;
	ret = v4l2_device_register(ipe->dev, &ipe->v4l2_dev);
	if (ret)
		goto err_media;

	v4l2_subdev_init(&ipe->sd, &ipe_subdev_ops);
	ipe->sd.owner = THIS_MODULE;
	ipe->sd.dev = ipe->dev;
	ipe->sd.entity.function = MEDIA_ENT_F_PROC_VIDEO_ISP;
	strscpy(ipe->sd.name, IPE_NAME, sizeof(ipe->sd.name));
	for (i = 0; i < IPE_NUM_NODES; i++)
		ipe->pads[i].flags = node_info[i].output ? MEDIA_PAD_FL_SINK :
							   MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&ipe->sd.entity, IPE_NUM_NODES, ipe->pads);
	if (ret)
		goto err_v4l2;
	ret = v4l2_device_register_subdev(&ipe->v4l2_dev, &ipe->sd);
	if (ret)
		goto err_v4l2;

	for (num = 0; num < IPE_NUM_NODES; num++) {
		ret = init_node(ipe, num);
		if (ret)
			goto err_nodes;
	}
	ret = media_device_register(&ipe->mdev);
	if (ret)
		goto err_nodes;
	return 0;

err_nodes:
	while (--num >= 0)
		vb2_video_unregister_device(&ipe->nodes[num].vdev);
	v4l2_device_unregister_subdev(&ipe->sd);
err_v4l2:
	v4l2_device_unregister(&ipe->v4l2_dev);
err_media:
	media_device_cleanup(&ipe->mdev);
	destroy_workqueue(ipe->wq);
	return ret;
}

void ipe_video_unregister(struct ipe *ipe)
{
	int i;

	media_device_unregister(&ipe->mdev);
	for (i = IPE_NUM_NODES - 1; i >= 0; i--)
		vb2_video_unregister_device(&ipe->nodes[i].vdev);
	v4l2_device_unregister_subdev(&ipe->sd);
	v4l2_device_unregister(&ipe->v4l2_dev);
	media_device_cleanup(&ipe->mdev);
	/* Nothing may start the firmware again from here on */
	ipe_video_suspend(ipe);
}

/* The interrupt uses the work, the engine has to be off */
void ipe_video_cleanup(struct ipe *ipe)
{
	cancel_delayed_work_sync(&ipe->watchdog);
	destroy_workqueue(ipe->wq);
	free_scratch(ipe);
	free_references(ipe);
}
