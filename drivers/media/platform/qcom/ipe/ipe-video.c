// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 IPE and BPS - video nodes and jobs
 *
 * Each image has a node of its own, and so have the parameters. A job takes one
 * buffer from every node that is streaming. There is a media device with such a
 * set of nodes for each context. What a job consists of is up to ipe-frame.c and
 * bps-frame.c.
 */

#include <linux/dma-mapping.h>
#include <linux/minmax.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-isp.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-dma-sg.h>
#include <media/videobuf2-vmalloc.h>

#include "ipe.h"
#include "ipe-stripe.h"
#include "../titan-pyramid.h"

#define IPE_NAME		"qcom-ipe"

#define MIN_WIDTH		64
#define MIN_HEIGHT		64
#define MAX_WIDTH		5408
#define MAX_HEIGHT		4096

/* The firmware gives up after 1 s */
#define WATCHDOG_MS		2000

/* A context without a frame for this time does not count for the clock */
#define IDLE_MS			200

/* With a second failure in this time a context is not used any more */
#define RESTART_INTERVAL_MS	10000

/* Several in the live context, one in each other */
#define MAX_PACKETS		(IPE_NUM_JOBS + IPE_NUM_CONTEXTS - 1)
/* Room for the packet and the register programs of a job */
#define JOB_MEMORY		((IPE_HFI_SHARED_SIZE - IPE_HFI_PACKETS) / \
				 MAX_PACKETS & ~0xfff)

struct ipe_format_info {
	u32 fourcc;
	/* Bytes for the given number of pixels in a line of memory */
	unsigned int bytes;
	unsigned int pixels;
	/* Lines of memory for the given number of lines of the image */
	unsigned int lines_num;
	unsigned int lines_den;
	/* Of the lines in memory */
	unsigned int align;
	/* Number of reduced images behind the image */
	unsigned int num_reduced;
	/* It has room for the hardware to read ahead even as an output */
	bool read_ahead;
};

#define FMT_RAW10(_fourcc)						\
	{ .fourcc = _fourcc, .bytes = 5, .pixels = 4, .lines_num = 1,	\
	  .lines_den = 1, .align = 16 }

static const struct ipe_format_info formats[] = {
	{ V4L2_PIX_FMT_NV12, 1, 1, 3, 2, 64 },
	{ V4L2_PIX_FMT_P010, 2, 1, 3, 2, 64 },
	/* The image has the same layout, the reduced ones follow */
	{ V4L2_PIX_FMT_QCOM_P010_DS, 2, 1, 3, 2, 64, 2 },
	{ V4L2_PIX_FMT_QCOM_P010_DS64, 2, 1, 3, 2, 128, 3 },
	FMT_RAW10(V4L2_PIX_FMT_SRGGB10P),
	FMT_RAW10(V4L2_PIX_FMT_SGRBG10P),
	FMT_RAW10(V4L2_PIX_FMT_SBGGR10P),
	FMT_RAW10(V4L2_PIX_FMT_SGBRG10P),
	/* From one context to another one */
	{ V4L2_PIX_FMT_QCOM_PD10, 4, 1, 1, 2, 128, 0, true },
};

/* Nodes of a context, not there without a name */
struct ipe_node_info {
	const char *name;
	bool output;
	/* Range of the formats */
	unsigned int first_format;
	unsigned int num_formats;
	/* A frame does without it if no buffer is queued */
	bool optional;
	/* The processor reads the images, so they need cached memory */
	bool cached;
};

static const struct ipe_node_info ipe_nodes[IPE_NUM_NODES] = {
	[IPE_NODE_INPUT] = { "input", true, 1, 3 },
	[IPE_NODE_OUTPUT0] = { "output0", false, 0, 2, .cached = true },
	[IPE_NODE_OUTPUT1] = { "output1", false, 0, 2, .cached = true },
	[IPE_NODE_PARAMS] = { "params", true },
};

static const struct ipe_node_info blend_nodes[IPE_NUM_NODES] = {
	[IPE_NODE_INPUT] = { "input", true, 3, 1 },
	[IPE_NODE_OUTPUT0] = { "output", false, 8, 1 },
	[IPE_NODE_PARAMS] = { "params", true },
};

static const struct ipe_node_info bps_nodes[IPE_NUM_NODES] = {
	[IPE_NODE_INPUT] = { "input", true, 4, 4 },
	[IPE_NODE_OUTPUT0] = { "output", false, 3, 1 },
	[IPE_NODE_OUTPUT1] = { "registration", false, 0, 1, true, true },
	[IPE_NODE_PARAMS] = { "params", true },
};

static const struct ipe_node_info denoise_nodes[IPE_NUM_NODES] = {
	[IPE_NODE_INPUT] = { "input", true, 8, 1 },
	[IPE_NODE_OUTPUT0] = { "output", false, 3, 1 },
	[IPE_NODE_PARAMS] = { "params", true },
};

static const struct {
	/* Name of the media device and start of the names of the nodes */
	const char *name;
	const struct ipe_node_info *nodes;
	const struct ipe_engine *engine;
	enum ipe_hfi_stream stream;
	/* Jobs that may be in the engine at the same time */
	unsigned int max_jobs;
	/* Frames a second to select the clock for */
	unsigned int frame_rate;
	/* The parameters tell the position in a sequence of frames, only the last
	 * one has got an output
	 */
	bool sequences;
} context_info[IPE_NUM_CONTEXTS] = {
	[IPE_CONTEXT_LIVE] = {
		IPE_NAME, ipe_nodes, &ipe_engine, IPE_HFI_IPE_REALTIME,
		IPE_NUM_JOBS, 60,
	},
	[IPE_CONTEXT_OFFLINE] = {
		IPE_NAME "-offline", ipe_nodes, &ipe_engine,
		IPE_HFI_IPE_OFFLINE, 1, 30,
	},
	[IPE_CONTEXT_BLEND] = {
		IPE_NAME "-blend", blend_nodes, &ipe_blend_engine,
		IPE_HFI_IPE_OFFLINE, 1, 30, true,
	},
	[IPE_CONTEXT_BPS] = {
		"qcom-bps", bps_nodes, &bps_engine, IPE_HFI_BPS, 1,
		BPS_FRAME_RATE,
	},
	[IPE_CONTEXT_DENOISE] = {
		"qcom-bps-denoise", denoise_nodes, &bps_denoise_engine,
		IPE_HFI_BPS, 1, BPS_FRAME_RATE,
	},
};

static const struct ipe_node_info *node_info(const struct ipe_node *node)
{
	return &context_info[node->ctx->id].nodes[node->id];
}

static const struct ipe_engine *engine(const struct ipe_context *ctx)
{
	return context_info[ctx->id].engine;
}

static bool uses_bps(enum ipe_context_id id)
{
	return context_info[id].stream == IPE_HFI_BPS;
}

static struct ipe_buffer *to_ipe_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct ipe_buffer, vb);
}

static const struct ipe_format_info *find_format(const struct ipe_node *node,
						 u32 fourcc)
{
	const struct ipe_node_info *info = node_info(node);
	unsigned int first = info->first_format, i;

	for (i = first; i < first + info->num_formats; i++)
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
		if ((i == IPE_NODE_OUTPUT0 || i == IPE_NODE_OUTPUT1) && input) {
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

static unsigned int num_busy(struct ipe_context *ctx)
{
	unsigned int num = 0;
	int i;

	lockdep_assert_held(&ctx->ipe->lock);

	for (i = 0; i < IPE_NUM_JOBS; i++)
		num += ctx->jobs[i].busy;
	return num;
}

static bool jobs_busy(struct ipe *ipe)
{
	int i;

	guard(spinlock_irqsave)(&ipe->lock);

	for (i = 0; i < IPE_NUM_CONTEXTS; i++)
		if (num_busy(&ipe->contexts[i]))
			return true;
	return false;
}

/*
 * With several frames in the engine it does not have to wait for the next one.
 * But the firmware would never get to an offline frame if there was always
 * another live one waiting. The BPS is an engine of its own.
 */
static unsigned int max_busy(struct ipe_context *ctx)
{
	int i;

	for (i = 0; i < IPE_NUM_CONTEXTS; i++)
		if (i != ctx->id && uses_bps(i) == uses_bps(ctx->id) &&
		    num_busy(&ctx->ipe->contexts[i]))
			return 1;
	return context_info[ctx->id].max_jobs;
}

/* The next frame needs a buffer from the node */
static bool needs_buffer(struct ipe_node *node)
{
	struct list_head *params = &node->ctx->nodes[IPE_NODE_PARAMS].buffers;

	if (!node->streaming || node_info(node)->optional)
		return false;
	if (node->id != IPE_NODE_OUTPUT0 ||
	    !context_info[node->ctx->id].sequences || list_empty(params))
		return true;
	return list_first_entry(params, struct ipe_buffer, list)->position ==
	       IPE170_SEQUENCE_LAST;
}

/* Find the buffers for the next frame. Returns false if one is missing. */
static bool find_buffers(struct ipe_context *ctx, struct ipe_buffer **buffers)
{
	int i;

	lockdep_assert_held(&ctx->ipe->lock);

	for (i = 0; i < IPE_NUM_NODES; i++) {
		struct ipe_node *node = &ctx->nodes[i];
		bool needed = needs_buffer(node);

		buffers[i] = NULL;
		if (!needed && !(node->streaming && node_info(node)->optional))
			continue;
		if (!list_empty(&node->buffers))
			buffers[i] = list_first_entry(&node->buffers,
						      struct ipe_buffer, list);
		else if (needed)
			return false;
	}
	return true;
}

/* Collect the buffers for a job. Returns NULL if there is nothing to do. */
static struct ipe_job *take_job(struct ipe_context *ctx)
{
	struct ipe_buffer *buffers[IPE_NUM_NODES];
	struct ipe *ipe = ctx->ipe;
	struct ipe_job *job;
	int i;

	guard(spinlock_irqsave)(&ipe->lock);

	job = &ctx->jobs[ctx->next_job];
	if (ipe->suspended || ipe->failed || ipe->broken || ctx->broken ||
	    job->busy || num_busy(ctx) >= max_busy(ctx))
		return NULL;
	if (!ctx->nodes[IPE_NODE_INPUT].streaming ||
	    (!ctx->nodes[IPE_NODE_OUTPUT0].streaming &&
	     !ctx->nodes[IPE_NODE_OUTPUT1].streaming))
		return NULL;
	if (context_info[ctx->id].sequences &&
	    !ctx->nodes[IPE_NODE_PARAMS].streaming)
		return NULL;
	if (!find_buffers(ctx, buffers))
		return NULL;

	for (i = 0; i < IPE_NUM_NODES; i++)
		if (buffers[i])
			list_del(&buffers[i]->list);
	memcpy(job->buffers, buffers, sizeof(buffers));
	job->buffers[IPE_NODE_INPUT]->vb.sequence = ctx->sequence++;
	job->busy = true;
	job->waiting = false;
	job->num_passes = 1;
	job->pass = 0;
	job->start = ktime_get();
	job->load = (struct ipe_load) {};
	job->ordered = false;
	job->cookie = ++ipe->next_cookie;
	ctx->next_job = (ctx->next_job + 1) % context_info[ctx->id].max_jobs;
	return job;
}

/* Prepare the next pass of a job. Returns NULL if none is due. */
static struct ipe_job *next_pass(struct ipe_context *ctx)
{
	struct ipe *ipe = ctx->ipe;
	int i;

	guard(spinlock_irqsave)(&ipe->lock);

	/* The restart ends the job */
	if (ipe->failed || ipe->broken)
		return NULL;
	for (i = 0; i < IPE_NUM_JOBS; i++) {
		struct ipe_job *job = &ctx->jobs[i];

		if (!job->busy || !job->waiting)
			continue;
		job->waiting = false;
		job->pass++;
		job->start = ktime_get();
		job->load = (struct ipe_load) {};
		job->cookie = ++ipe->next_cookie;
		return job;
	}
	return NULL;
}

/* Returns false if the job has got no further pass */
static bool request_next_pass(struct ipe *ipe, struct ipe_job *job, u32 cookie)
{
	guard(spinlock_irqsave)(&ipe->lock);

	if (!job->busy || job->cookie != cookie || job->pass + 1 >= job->num_passes)
		return false;
	job->waiting = true;
	return true;
}

static int wait_for_other_jobs(struct ipe_context *ctx, struct ipe_job *job)
{
	int i;

	for (i = 0; i < IPE_NUM_JOBS; i++)
		if (&ctx->jobs[i] != job &&
		    !wait_event_timeout(ctx->ipe->idle,
					!READ_ONCE(ctx->jobs[i].busy),
					msecs_to_jiffies(WATCHDOG_MS)))
			return -ETIMEDOUT;
	return 0;
}

/* Tell the firmware about the images. No job of the context may be running. */
static int configure(struct ipe_context *ctx, const union ipe_config_io *io)
{
	struct ipe *ipe = ctx->ipe;
	size_t programs_size;
	u32 scratch_size;
	int ret;

	if (ctx->configured) {
		ipe_hfi_close(&ipe->hfi, context_info[ctx->id].stream,
			      ctx->handle);
		ctx->configured = false;
	}

	ctx->io = *io;
	engine(ctx)->get_sizes(io, &ctx->packet_size, &programs_size);
	ctx->packet_size = ALIGN(ctx->packet_size, 4096);
	if (ctx->packet_size + programs_size > JOB_MEMORY)
		return -EINVAL;
	ctx->programs_size = programs_size;

	*ipe->io_shared = *io;
	ret = ipe_hfi_open(&ipe->hfi, context_info[ctx->id].stream,
			   &ctx->handle);
	if (ret)
		return ret;
	ret = ipe_hfi_config_io(&ipe->hfi, context_info[ctx->id].stream,
				ctx->handle, ipe->io_dma, &scratch_size);
	if (!ret && engine(ctx)->alloc)
		ret = engine(ctx)->alloc(ctx, context_info[ctx->id].max_jobs,
					 scratch_size);
	if (ret) {
		ipe_hfi_close(&ipe->hfi, context_info[ctx->id].stream,
			      ctx->handle);
		return ret;
	}
	ctx->configured = true;
	return 0;
}

static void update_params(struct ipe_context *ctx,
			  const struct v4l2_isp_params_buffer *buffer)
{
	const struct v4l2_isp_block_header *block;
	size_t offset;

	for (offset = 0; offset < buffer->data_size; offset += block->size) {
		bool off;

		block = (const void *)&buffer->data[offset];
		off = block->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE;
		engine(ctx)->store_params(ctx, block->type, off ? NULL : block);
	}
}

/*
 * The engine falls behind if it still has got another frame of the context, or
 * if one waits because the context may only have one there. A frame that needs
 * the result of the one before waits for it anyway, that tells nothing.
 */
static bool is_late(struct ipe_context *ctx, const struct ipe_job *job)
{
	struct ipe_buffer *buffers[IPE_NUM_NODES];

	if (job->ordered || job->pass)
		return false;

	guard(spinlock_irqsave)(&ctx->ipe->lock);

	return num_busy(ctx) > 1 || (context_info[ctx->id].max_jobs == 1 &&
				     find_buffers(ctx, buffers));
}

/*
 * Select the clock for a frame, together with the other contexts of the engine.
 * The other engine slows down if it has not got a frame for a while.
 */
static int set_rates(struct ipe_context *ctx, const struct ipe_job *job)
{
	enum ipe_clock_id id = uses_bps(ctx->id) ? IPE_CLOCK_BPS : IPE_CLOCK_IPE;
	enum ipe_clock_id other = uses_bps(ctx->id) ? IPE_CLOCK_IPE : IPE_CLOCK_BPS;
	unsigned long rates[IPE_NUM_CLOCKS] = {};
	struct ipe *ipe = ctx->ipe;
	ktime_t now = ktime_get();
	int i, ret;

	ctx->rate = job->load.cycles * context_info[ctx->id].frame_rate;
	ctx->last_frame = now;
	for (i = 0; i < IPE_NUM_CONTEXTS; i++)
		if (ipe->contexts[i].rate &&
		    ktime_ms_delta(now, ipe->contexts[i].last_frame) < IDLE_MS)
			rates[uses_bps(i) ? IPE_CLOCK_BPS : IPE_CLOCK_IPE] +=
				ipe->contexts[i].rate;

	ret = rates[other] ? 0 : ipe_set_idle(ipe, other);
	return ret ?: ipe_set_rate(ipe, id, rates[id], is_late(ctx, job));
}

/* The frames that an engine has got share its time */
static int set_bandwidth(struct ipe *ipe)
{
	struct ipe_load ipe_load = {}, bps_load = {};
	int i, j;

	scoped_guard(spinlock_irqsave, &ipe->lock) {
		for (i = 0; i < IPE_NUM_CONTEXTS; i++) {
			struct ipe_job *jobs = ipe->contexts[i].jobs;
			struct ipe_load *load =
				uses_bps(i) ? &bps_load : &ipe_load;

			/* Those of a context follow each other */
			for (j = 0; j < IPE_NUM_JOBS; j++) {
				if (!jobs[j].busy || !jobs[j].load.cycles)
					continue;
				load->bytes += jobs[j].load.bytes;
				load->cycles += jobs[j].load.cycles;
				break;
			}
		}
	}
	return ipe_set_bandwidth(ipe, &ipe_load, &bps_load);
}

static int run_job(struct ipe_context *ctx, struct ipe_job *job)
{
	struct ipe *ipe = ctx->ipe;
	int i, ret;

	ret = engine(ctx)->build(ctx, job);
	if (ret)
		return ret;

	for (i = 0; i < IPE_NODE_PARAMS; i++)
		if (job->buffers[i])
			job->load.bytes +=
				vb2_plane_size(&job->buffers[i]->vb.vb2_buf, 0);
	ret = set_rates(ctx, job);
	if (!ret)
		ret = set_bandwidth(ipe);
	if (ret)
		return ret;

	ipe_record_frame(ctx, job);
	job->start = ktime_get();
	return ipe_hfi_frame(&ipe->hfi, context_info[ctx->id].stream,
			     ctx->handle, job->packet_dma, job->cookie);
}

/* The frames that the engine still has are returned with an error */
static void finish_all_jobs(struct ipe *ipe)
{
	int i, j;

	for (i = 0; i < IPE_NUM_CONTEXTS; i++) {
		struct ipe_context *ctx = &ipe->contexts[i];

		for (j = 0; j < IPE_NUM_JOBS; j++)
			if (finish_job(ipe, &ctx->jobs[j], ctx->jobs[j].cookie,
				       VB2_BUF_STATE_ERROR))
				ctx->reference_valid = false;
	}
}

/* The oldest frame that is in an engine. Returns NULL if there is none. */
static struct ipe_context *find_oldest(struct ipe *ipe, ktime_t *start)
{
	struct ipe_context *found = NULL;
	u32 oldest = 0;
	int i, j;

	guard(spinlock_irqsave)(&ipe->lock);

	for (i = 0; i < IPE_NUM_CONTEXTS; i++) {
		struct ipe_context *ctx = &ipe->contexts[i];

		for (j = 0; j < IPE_NUM_JOBS; j++) {
			struct ipe_job *job = &ctx->jobs[j];

			if (!job->busy ||
			    (found && (s32)(job->cookie - oldest) > 0))
				continue;
			found = ctx;
			oldest = job->cookie;
			*start = job->start;
		}
	}
	return found;
}

/*
 * Start the firmware again. All frames that it still had are lost, but only the
 * context that has caused the failure counts it.
 */
static void recover(struct ipe *ipe)
{
	struct ipe_context *culprit;
	ktime_t now = ktime_get(), start;
	ktime_t *last;
	bool again;
	int i, ret;

	/* Runtime PM must not turn it off at the same time */
	pm_runtime_get_noresume(ipe->dev);
	pm_runtime_barrier(ipe->dev);
	/* It has been turned off, the next start is a new one anyway */
	if (!READ_ONCE(ipe->failed))
		goto out;

	culprit = ipe->culprit ?: find_oldest(ipe, &start);
	ipe->culprit = NULL;
	dev_err(ipe->dev, "restart of the firmware, failure in %s\n",
		culprit ? context_info[culprit->id].name : "no frame");
	last = culprit ? &culprit->last_failure : &ipe->last_failure;
	again = *last && ktime_ms_delta(now, *last) < RESTART_INTERVAL_MS;
	*last = now;
	for (i = 0; i < IPE_NUM_CONTEXTS; i++)
		ipe->contexts[i].configured = false;

	/* Runtime PM thinks that it is off if the system has failed to resume it */
	if (pm_runtime_status_suspended(ipe->dev))
		ret = pm_runtime_resume(ipe->dev);
	else
		ret = ipe_restart(ipe);

	/* The cores use the buffers until they are reset */
	finish_all_jobs(ipe);

	if (ret < 0)
		dev_err(ipe->dev, "restart fails: %d\n", ret);
	if (ret < 0 || (again && !culprit))
		dev_err(ipe->dev, "too many failures, not used any more\n");
	else if (again)
		dev_err(ipe->dev, "too many failures, %s not used any more\n",
			context_info[culprit->id].name);
	scoped_guard(spinlock_irqsave, &ipe->lock) {
		ipe->failed = false;
		ipe->broken |= ret < 0 || (again && !culprit);
		if (again && culprit)
			culprit->broken = true;
	}
out:
	pm_runtime_mark_last_busy(ipe->dev);
	pm_runtime_put_autosuspend(ipe->dev);
}

static bool is_broken(struct ipe_context *ctx)
{
	return READ_ONCE(ctx->ipe->broken) || READ_ONCE(ctx->broken);
}

/* Return what is queued to the nodes that stream */
static void fail_buffers(struct ipe_context *ctx)
{
	struct ipe_buffer *buf, *next;
	LIST_HEAD(buffers);
	int i;

	scoped_guard(spinlock_irqsave, &ctx->ipe->lock)
		for (i = 0; i < IPE_NUM_NODES; i++)
			if (ctx->nodes[i].streaming)
				list_splice_tail_init(&ctx->nodes[i].buffers,
						      &buffers);
	list_for_each_entry_safe(buf, next, &buffers, list)
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
}

/* Give the next pass or the next frame of a context to the engine */
static bool run_next_job(struct ipe_context *ctx)
{
	struct ipe_job *job = next_pass(ctx);
	struct ipe *ipe = ctx->ipe;
	union ipe_config_io io;
	bool changed;
	int ret = 0;

	if (!job) {
		job = take_job(ctx);
		if (!job)
			return false;
		if (engine(ctx)->new_frame)
			engine(ctx)->new_frame(ctx);
		if (job->buffers[IPE_NODE_PARAMS])
			update_params(ctx, job->buffers[IPE_NODE_PARAMS]->params);
	}
	memset(&io, 0, sizeof(io));
	engine(ctx)->get_io(ctx, job, &io);
	changed = !ctx->configured || memcmp(&io, &ctx->io, sizeof(io));
	if (changed || job->ordered)
		ret = wait_for_other_jobs(ctx, job);
	if (!ret && changed) {
		ret = configure(ctx, &io);
		if (ipe->hfi.failed)
			ipe->culprit = ctx;
	}
	if (!ret) {
		queue_delayed_work(system_dfl_wq, &ipe->watchdog,
				   msecs_to_jiffies(WATCHDOG_MS));
		ret = run_job(ctx, job);
	}
	if (ret) {
		dev_err_ratelimited(ipe->dev, "frame fails: %d\n", ret);
		ctx->reference_valid = false;
		finish_job(ipe, job, job->cookie, VB2_BUF_STATE_ERROR);
		if (ipe->hfi.failed)
			ipe_video_failed(ipe);
	}
	return true;
}

static void ipe_work(struct work_struct *work)
{
	struct ipe *ipe = container_of(work, struct ipe, work);
	bool more;
	int i;

	if (READ_ONCE(ipe->failed) && !READ_ONCE(ipe->suspended))
		recover(ipe);

	for (i = 0; i < IPE_NUM_CONTEXTS; i++)
		if (is_broken(&ipe->contexts[i]))
			fail_buffers(&ipe->contexts[i]);

	/* In turns, the live one first */
	do {
		more = false;
		for (i = 0; i < IPE_NUM_CONTEXTS; i++)
			more |= run_next_job(&ipe->contexts[i]);
	} while (more);
}

static void ipe_watchdog(struct work_struct *work)
{
	struct ipe *ipe = container_of(work, struct ipe, watchdog.work);
	ktime_t start;
	s64 age;

	if (!find_oldest(ipe, &start))
		return;
	/* Answers to later frames do not matter, the other engine may go on */
	age = ktime_ms_delta(ktime_get(), start);
	if (age < WATCHDOG_MS) {
		queue_delayed_work(system_dfl_wq, &ipe->watchdog,
				   msecs_to_jiffies(WATCHDOG_MS - age));
		return;
	}
	dev_err(ipe->dev, "no answer to a frame\n");
	ipe->hfi.failed = true;
	ipe_video_failed(ipe);
}

/* Called from the interrupt thread */
void ipe_video_frame_done(struct ipe *ipe, u32 cookie, int error)
{
	int i;

	for (i = 0; i < IPE_NUM_CONTEXTS * IPE_NUM_JOBS; i++) {
		struct ipe_context *ctx = &ipe->contexts[i / IPE_NUM_JOBS];
		struct ipe_job *job = &ctx->jobs[i % IPE_NUM_JOBS];

		if (job->cookie != cookie)
			continue;
		dev_dbg(ipe->dev, "%s frame %u: %lld us, result %d\n",
			context_info[ctx->id].name, cookie,
			ktime_us_delta(ktime_get(), job->start), error);
		ipe_record_done(ctx, job, error);
		if (error)
			WRITE_ONCE(ctx->reference_valid, false);
		else if (request_next_pass(ipe, job, cookie))
			continue;
		finish_job(ipe, job, cookie, error ? VB2_BUF_STATE_ERROR :
			   VB2_BUF_STATE_DONE);
	}
	queue_work(ipe->wq, &ipe->work);
}

void ipe_video_failed(struct ipe *ipe)
{
	scoped_guard(spinlock_irqsave, &ipe->lock)
		ipe->failed = true;
	queue_work(ipe->wq, &ipe->work);
}

/* No job is left. The images are large, do not keep them without a user */
void ipe_video_powered_off(struct ipe *ipe)
{
	int i;

	/* The last interrupt may have started it again */
	cancel_delayed_work_sync(&ipe->watchdog);
	scoped_guard(spinlock_irqsave, &ipe->lock)
		ipe->failed = false;
	for (i = 0; i < IPE_NUM_CONTEXTS; i++) {
		ipe->contexts[i].configured = false;
		ipe->contexts[i].reference_valid = false;
		ipe_frame_free(&ipe->contexts[i]);
	}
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
	/* The firmware has forgotten these */
	finish_all_jobs(ipe);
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

static int ipe_buf_init(struct vb2_buffer *vb)
{
	struct ipe_buffer *buf = to_ipe_buffer(vb);
	struct sg_table *sgt;

	if (!node_info(vb2_get_drv_priv(vb->vb2_queue))->cached) {
		buf->address = vb2_dma_contig_plane_dma_addr(vb, 0);
		return 0;
	}

	/* The IOMMU joins the pages, the hardware only gets the start */
	sgt = vb2_dma_sg_plane_desc(vb, 0);
	if (sg_dma_len(sgt->sgl) < vb2_plane_size(vb, 0))
		return -EINVAL;
	buf->address = sg_dma_address(sgt->sgl);
	return 0;
}

static int ipe_buf_prepare(struct vb2_buffer *vb)
{
	struct ipe_node *node = vb2_get_drv_priv(vb->vb2_queue);
	const struct v4l2_pix_format_mplane *pix = &node->format.fmt.pix_mp;
	unsigned int size = pix->plane_fmt[0].sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (!node_info(node)->output)
		vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static size_t params_size(const struct ipe_node *node)
{
	return v4l2_isp_buffer_size(engine(node->ctx)->max_params);
}

static int ipe_params_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
				  unsigned int *num_planes, unsigned int sizes[],
				  struct device *alloc_devs[])
{
	size_t size = params_size(vb2_get_drv_priv(q));

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < size ? -EINVAL : 0;
	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int ipe_params_buf_init(struct vb2_buffer *vb)
{
	struct ipe_buffer *buf = to_ipe_buffer(vb);

	buf->params = kvmalloc(params_size(vb2_get_drv_priv(vb->vb2_queue)),
			       GFP_KERNEL);
	return buf->params ? 0 : -ENOMEM;
}

static void ipe_params_buf_cleanup(struct vb2_buffer *vb)
{
	kvfree(to_ipe_buffer(vb)->params);
}

/* Each frame has to tell its position */
static int find_position(struct ipe_buffer *buf)
{
	const struct v4l2_isp_params_buffer *params = buf->params;
	const struct v4l2_isp_block_header *block;
	size_t offset;

	for (offset = 0; offset < params->data_size; offset += block->size) {
		block = (const void *)&params->data[offset];
		if (block->type != IPE170_PARAMS_SEQUENCE ||
		    block->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE)
			continue;
		buf->position = container_of(block, struct ipe170_params_sequence,
					     header)->position;
		return 0;
	}
	return -EINVAL;
}

static int ipe_params_buf_prepare(struct vb2_buffer *vb)
{
	struct ipe_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct ipe_buffer *buf = to_ipe_buffer(vb);
	struct device *dev = node->ctx->ipe->dev;
	int ret;

	ret = v4l2_isp_params_validate_buffer_size(dev, vb, params_size(node));
	if (ret)
		return ret;
	memcpy(buf->params, vb2_plane_vaddr(vb, 0), vb2_get_plane_payload(vb, 0));
	ret = v4l2_isp_params_validate_buffer(dev, vb, buf->params,
					      engine(node->ctx)->params,
					      engine(node->ctx)->num_params);
	if (ret || !context_info[node->ctx->id].sequences)
		return ret;
	return find_position(buf);
}

static int ipe_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static void ipe_buf_queue(struct vb2_buffer *vb)
{
	struct ipe_node *node = vb2_get_drv_priv(vb->vb2_queue);

	scoped_guard(spinlock_irqsave, &node->ctx->ipe->lock)
		list_add_tail(&to_ipe_buffer(vb)->list, &node->buffers);
	queue_work(node->ctx->ipe->wq, &node->ctx->ipe->work);
}

static void return_buffers(struct ipe_node *node, enum vb2_buffer_state state)
{
	struct ipe_buffer *buf, *next;
	LIST_HEAD(buffers);

	scoped_guard(spinlock_irqsave, &node->ctx->ipe->lock)
		list_splice_init(&node->buffers, &buffers);
	list_for_each_entry_safe(buf, next, &buffers, list)
		vb2_buffer_done(&buf->vb.vb2_buf, state);
}

static int ipe_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct ipe_node *node = vb2_get_drv_priv(q);
	struct ipe_context *ctx = node->ctx;
	struct ipe *ipe = ctx->ipe;
	int ret;

	ret = is_broken(ctx) ? -EIO : pm_runtime_resume_and_get(ipe->dev);
	if (ret) {
		return_buffers(node, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	if (node->id == IPE_NODE_PARAMS) {
		/* Nothing is left of the last user */
		flush_work(&ipe->work);
		engine(ctx)->reset_params(ctx);
		ctx->reference_valid = false;
	}
	scoped_guard(spinlock_irqsave, &ipe->lock) {
		node->streaming = true;
		if (node->id == IPE_NODE_INPUT)
			ctx->sequence = 0;
	}
	queue_work(ipe->wq, &ipe->work);
	return 0;
}

static void ipe_stop_streaming(struct vb2_queue *q)
{
	struct ipe_node *node = vb2_get_drv_priv(q);
	struct ipe_context *ctx = node->ctx;
	struct ipe *ipe = ctx->ipe;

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
	.buf_init = ipe_buf_init,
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
	struct ipe_node *node = video_drvdata(file);

	strscpy(cap->driver, IPE_NAME, sizeof(cap->driver));
	strscpy(cap->card, engine(node->ctx)->card, sizeof(cap->card));
	return 0;
}

static int ipe_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct ipe_node *node = video_drvdata(file);

	if (f->index >= node_info(node)->num_formats)
		return -EINVAL;
	f->pixelformat =
		formats[node_info(node)->first_format + f->index].fourcc;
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

	stride = DIV_ROUND_UP(pix->width, info->pixels) * info->bytes;
	stride = clamp(plane->bytesperline, stride, 4 * stride);
	plane->bytesperline = ALIGN(stride, info->align);
	plane->sizeimage = plane->bytesperline * pix->height *
		info->lines_num / info->lines_den;
	if (info->num_reduced) {
		struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED_MAX];

		plane->sizeimage =
			titan_pyramid_layout_num(pix->width, pix->height,
						 plane->bytesperline,
						 info->num_reduced, reduced);
	} else if (node_info(node)->output || info->read_ahead) {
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
	if (is_broken(node->ctx))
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
	struct ipe_node *node = video_drvdata(file);

	if (f->index)
		return -EINVAL;
	f->pixelformat = engine(node->ctx)->params_format;
	return 0;
}

static int ipe_g_fmt_params(struct file *file, void *fh, struct v4l2_format *f)
{
	struct ipe_node *node = video_drvdata(file);

	memset(&f->fmt, 0, sizeof(f->fmt));
	f->fmt.meta.dataformat = engine(node->ctx)->params_format;
	f->fmt.meta.buffersize = params_size(node);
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

static int init_node(struct ipe_context *ctx, enum ipe_node_id id,
		     unsigned int pad)
{
	const struct ipe_node_info *info = &context_info[ctx->id].nodes[id];
	bool output = info->output, params = id == IPE_NODE_PARAMS;
	struct ipe_node *node = &ctx->nodes[id];
	struct video_device *vdev = &node->vdev;
	struct vb2_queue *q = &node->queue;
	int ret;

	node->ctx = ctx;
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
	q->mem_ops = params ? &vb2_vmalloc_memops :
		     info->cached ? &vb2_dma_sg_memops : &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct ipe_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->dev = ctx->ipe->dev;
	q->lock = &node->lock;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	snprintf(vdev->name, sizeof(vdev->name), "%s-%s",
		 context_info[ctx->id].name, info->name);
	vdev->v4l2_dev = &ctx->v4l2_dev;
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
		ret = media_create_pad_link(&vdev->entity, 0, &ctx->sd.entity,
					    pad, MEDIA_LNK_FL_IMMUTABLE |
					    MEDIA_LNK_FL_ENABLED);
	else
		ret = media_create_pad_link(&ctx->sd.entity, pad, &vdev->entity,
					    0, MEDIA_LNK_FL_IMMUTABLE |
					    MEDIA_LNK_FL_ENABLED);
	if (ret)
		vb2_video_unregister_device(vdev);
	return ret;
}

static const struct v4l2_subdev_ops ipe_subdev_ops = {
};

static void unregister_context(struct ipe_context *ctx)
{
	int i;

	media_device_unregister(&ctx->mdev);
	for (i = IPE_NUM_NODES - 1; i >= 0; i--)
		if (context_info[ctx->id].nodes[i].name)
			vb2_video_unregister_device(&ctx->nodes[i].vdev);
	v4l2_device_unregister_subdev(&ctx->sd);
	v4l2_device_unregister(&ctx->v4l2_dev);
	media_device_cleanup(&ctx->mdev);
}

static int register_context(struct ipe *ipe, enum ipe_context_id id)
{
	struct ipe_context *ctx = &ipe->contexts[id];
	const struct ipe_node_info *nodes = context_info[id].nodes;
	const char *name = context_info[id].name;
	int i, num = 0, num_pads = 0, pad = 0, ret;

	ctx->ipe = ipe;
	ctx->id = id;
	for (i = 0; i < context_info[id].max_jobs; i++) {
		size_t offset = IPE_HFI_PACKETS + ipe->num_packets++ * JOB_MEMORY;

		ctx->jobs[i].packet = ipe->hfi.shared + offset;
		ctx->jobs[i].packet_dma = ipe->hfi.shared_dma + offset;
	}

	ctx->mdev.dev = ipe->dev;
	strscpy(ctx->mdev.model, name, sizeof(ctx->mdev.model));
	media_device_init(&ctx->mdev);
	ctx->v4l2_dev.mdev = &ctx->mdev;
	ret = v4l2_device_register(ipe->dev, &ctx->v4l2_dev);
	if (ret)
		goto err_media;

	v4l2_subdev_init(&ctx->sd, &ipe_subdev_ops);
	ctx->sd.owner = THIS_MODULE;
	ctx->sd.dev = ipe->dev;
	ctx->sd.entity.function = MEDIA_ENT_F_PROC_VIDEO_ISP;
	strscpy(ctx->sd.name, name, sizeof(ctx->sd.name));
	for (i = 0; i < IPE_NUM_NODES; i++)
		if (nodes[i].name)
			ctx->pads[num_pads++].flags = nodes[i].output ?
				MEDIA_PAD_FL_SINK : MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&ctx->sd.entity, num_pads, ctx->pads);
	if (ret)
		goto err_v4l2;
	ret = v4l2_device_register_subdev(&ctx->v4l2_dev, &ctx->sd);
	if (ret)
		goto err_v4l2;

	for (num = 0; num < IPE_NUM_NODES; num++) {
		if (!nodes[num].name)
			continue;
		ret = init_node(ctx, num, pad++);
		if (ret)
			goto err_nodes;
	}
	ret = media_device_register(&ctx->mdev);
	if (ret)
		goto err_nodes;
	return 0;

err_nodes:
	while (--num >= 0)
		if (nodes[num].name)
			vb2_video_unregister_device(&ctx->nodes[num].vdev);
	v4l2_device_unregister_subdev(&ctx->sd);
err_v4l2:
	v4l2_device_unregister(&ctx->v4l2_dev);
err_media:
	media_device_cleanup(&ctx->mdev);
	return ret;
}

int ipe_video_init(struct ipe *ipe)
{
	int i, ret;

	BUILD_BUG_ON(JOB_MEMORY < SZ_1M);

	spin_lock_init(&ipe->lock);
	init_waitqueue_head(&ipe->idle);
	INIT_WORK(&ipe->work, ipe_work);
	INIT_DELAYED_WORK(&ipe->watchdog, ipe_watchdog);

	/* Room for CONFIG_IO in front of the packets */
	BUILD_BUG_ON(sizeof(*ipe->io_shared) > SZ_4K);
	ipe->io_shared = ipe->hfi.shared + IPE_HFI_PACKETS - SZ_4K;
	ipe->io_dma = ipe->hfi.shared_dma + IPE_HFI_PACKETS - SZ_4K;
	ipe->stripe_work = devm_kzalloc(ipe->dev, ipe_stripe_work_size(),
					GFP_KERNEL);
	if (!ipe->stripe_work)
		return -ENOMEM;

	ipe->wq = alloc_ordered_workqueue(IPE_NAME, WQ_HIGHPRI);
	if (!ipe->wq)
		return -ENOMEM;

	for (i = 0; i < IPE_NUM_CONTEXTS; i++) {
		ret = register_context(ipe, i);
		if (ret)
			goto err_contexts;
	}
	return 0;

err_contexts:
	while (--i >= 0)
		unregister_context(&ipe->contexts[i]);
	destroy_workqueue(ipe->wq);
	return ret;
}

void ipe_video_unregister(struct ipe *ipe)
{
	int i;

	for (i = IPE_NUM_CONTEXTS - 1; i >= 0; i--)
		unregister_context(&ipe->contexts[i]);
	/* Nothing may start the firmware again from here on */
	ipe_video_suspend(ipe);
}

/* The interrupt uses the work, the engine has to be off */
void ipe_video_cleanup(struct ipe *ipe)
{
	int i;

	cancel_delayed_work_sync(&ipe->watchdog);
	destroy_workqueue(ipe->wq);
	for (i = 0; i < IPE_NUM_CONTEXTS; i++) {
		ipe_frame_free(&ipe->contexts[i]);
	}
}
