// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 LRME - low resolution motion estimation
 *
 * The LRME searches the blocks of an image in a reference image. The images are
 * the reduced ones that the VFE writes for the IPE, the reference is the image
 * before. The result is one motion vector per block.
 *
 * The sequence of register accesses follows the camera driver of the msm-4.9
 * kernel, Copyright (c) 2017-2018, The Linux Foundation. All rights reserved.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <media/media-device.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "lrme-regs.h"
#include "../titan-pyramid.h"

#define LRME_NAME		"qcom-lrme"

/* Limits of the image that is searched */
#define SEARCH_MIN_WIDTH	36
#define SEARCH_MIN_HEIGHT	24
#define SEARCH_MAX_WIDTH	540
#define SEARCH_MAX_HEIGHT	360
/* The reduced image that comes closest to this size is used */
#define SEARCH_BEST_PIXELS	(240 * 136)

/* Limits of the full image, so that one of the reduced ones always fits */
#define MIN_WIDTH		(SEARCH_MIN_WIDTH * 4)
#define MIN_HEIGHT		(SEARCH_MIN_HEIGHT * 4)
#define MAX_WIDTH		5408
#define MAX_HEIGHT		4096

#define CLK_RATE		269333333
#define RESET_TIMEOUT_MS	100
/* An image takes less than a millisecond */
#define WATCHDOG_MS		100

enum lrme_node_id {
	LRME_INPUT,
	LRME_OUTPUT,
	LRME_NUM_NODES
};

struct lrme_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct lrme_node {
	struct lrme *lrme;
	enum lrme_node_id id;
	struct video_device vdev;
	struct media_pad pad;
	struct vb2_queue queue;
	/* The spinlock of the device protects both */
	struct list_head buffers;
	bool streaming;
};

struct lrme {
	struct device *dev;
	void __iomem *base;
	int irq;
	struct clk_bulk_data *clks;
	int num_clks;
	struct dev_pm_domain_list *domains;
	struct icc_path *icc_cfg;
	struct icc_path *icc_mem;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_subdev sd;
	struct media_pad pads[LRME_NUM_NODES];
	struct lrme_node nodes[LRME_NUM_NODES];
	struct mutex mutex;	/* ioctls of both nodes, formats */

	struct v4l2_pix_format_mplane pix;
	struct v4l2_meta_format meta;
	/* Reduced image that is searched */
	struct titan_reduced_image search;

	struct completion reset_done;
	struct delayed_work watchdog;
	wait_queue_head_t idle;

	spinlock_t lock;	/* all below */
	/* Buffers of the running job */
	struct lrme_buffer *src;
	struct lrme_buffer *dst;
	/* Last image, the next one is compared with it */
	struct lrme_buffer *reference;
	unsigned long deadline;
	u32 sequence;
	/* The job is over with the next idle */
	bool started;
	/* The job has failed, the watchdog ends it */
	bool failed;
	bool suspended;
	/* A reset did not work */
	bool broken;
};

static struct lrme_buffer *to_lrme_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct lrme_buffer, vb);
}

/* -----------------------------------------------------------------------------
 * Hardware
 */

static void lrme_write(struct lrme *lrme, u32 reg, u32 value)
{
	writel_relaxed(value, lrme->base + reg);
}

static void lrme_enable_irqs(struct lrme *lrme, bool enable)
{
	u32 mask = enable ? 0xffff : 0;

	lrme_write(lrme, LRME_TOP_IRQ_MASK, mask);
	lrme_write(lrme, LRME_WR_IRQ_MASK_0, mask);
	lrme_write(lrme, LRME_WR_IRQ_MASK_1, mask);
	lrme_write(lrme, LRME_RD_IRQ_MASK, mask);
	/* Make sure that they have arrived */
	readl(lrme->base + LRME_TOP_IRQ_MASK);
}

static int lrme_reset(struct lrme *lrme)
{
	reinit_completion(&lrme->reset_done);
	lrme_enable_irqs(lrme, true);
	writel(LRME_TOP_RESET_HW, lrme->base + LRME_TOP_RESET);
	if (!wait_for_completion_timeout(&lrme->reset_done,
					 msecs_to_jiffies(RESET_TIMEOUT_MS))) {
		dev_err(lrme->dev, "reset timed out\n");
		return -ETIMEDOUT;
	}
	/* The reset may have changed them */
	lrme_enable_irqs(lrme, true);
	return 0;
}

static void lrme_set_input(struct lrme *lrme, enum lrme_rd_client client,
			   struct lrme_buffer *buf)
{
	const struct titan_reduced_image *image = &lrme->search;
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
	u32 base = LRME_RD_CLIENT(client);

	/* 8 bytes hold 2x2 pixels */
	lrme_write(lrme, base + LRME_RD_BUFFER_SIZE,
		   FIELD_PREP(LRME_RD_BUFFER_SIZE_WIDTH, image->width * 4) |
		   FIELD_PREP(LRME_RD_BUFFER_SIZE_HEIGHT, image->height / 2));
	lrme_write(lrme, base + LRME_RD_ADDR_IMAGE,
		   lower_32_bits(addr + image->offset));
	lrme_write(lrme, base + LRME_RD_STRIDE, image->stride);
	lrme_write(lrme, base + LRME_RD_CORE_CFG, LRME_RD_CORE_CFG_EN);
	lrme_write(lrme, base + LRME_RD_UNPACK_CFG, LRME_RD_UNPACK_CFG_PD10);
}

static void lrme_set_output(struct lrme *lrme, struct lrme_buffer *buf)
{
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
	u32 base = LRME_WR_CLIENT(LRME_WR_VECTORS);

	/* The vectors of all blocks are one line */
	lrme_write(lrme, base + LRME_WR_CFG, LRME_WR_CFG_EN);
	lrme_write(lrme, base + LRME_WR_ADDR_IMAGE, lower_32_bits(addr));
	lrme_write(lrme, base + LRME_WR_BUFFER_WIDTH,
		   lrme->meta.bytesperline * lrme->meta.height);
	lrme_write(lrme, base + LRME_WR_BUFFER_HEIGHT, 1);
	lrme_write(lrme, base + LRME_WR_PACKER_CFG, LRME_WR_PACKER_CFG_PLAIN16);
	lrme_write(lrme, base + LRME_WR_STRIDE, 0);

	lrme_write(lrme, LRME_WR_CLIENT(LRME_WR_REDUCED) + LRME_WR_CFG, 0);
	lrme_write(lrme, LRME_WR_COMPOSITE_MASK, BIT(LRME_WR_VECTORS));
}

static void lrme_set_search(struct lrme *lrme)
{
	const struct titan_reduced_image *image = &lrme->search;
	int i;

	lrme_write(lrme, LRME_MODULE_CFG,
		   LRME_MODULE_CFG_DEFAULT | LRME_MODULE_CFG_EN);
	lrme_write(lrme, LRME_RANGE_STEP,
		   FIELD_PREP(LRME_RANGE_STEP_RANGE_X, LRME_RANGE_X) |
		   FIELD_PREP(LRME_RANGE_STEP_RANGE_Y, LRME_RANGE_Y) |
		   FIELD_PREP(LRME_RANGE_STEP_STEP_X, LRME_BLOCK_WIDTH) |
		   FIELD_PREP(LRME_RANGE_STEP_STEP_Y, LRME_BLOCK_HEIGHT));
	lrme_write(lrme, LRME_OFFSET, 0);
	lrme_write(lrme, LRME_MAX_ALLOWED_SAD, LRME_MAX_SAD);
	lrme_write(lrme, LRME_MIN_ALLOWED_TARGET_MAD, LRME_MIN_TARGET_MAD);
	lrme_write(lrme, LRME_MEANINGFUL_SAD_DIFF, LRME_SAD_DIFF);
	lrme_write(lrme, LRME_MIN_SAD_DIFF_DENOM, LRME_SAD_DIFF_DENOM);
	for (i = 0; i < LRME_ROBUSTNESS_DIST_MAP_NUM; i++)
		lrme_write(lrme, LRME_ROBUSTNESS_DIST_MAP(i),
			   i ? LRME_DIST_WEIGHT : LRME_DIST_WEIGHT_NEAREST);
	lrme_write(lrme, LRME_DS_CROP_HORIZONTAL, 0);
	lrme_write(lrme, LRME_DS_CROP_VERTICAL, 0);
	lrme_write(lrme, LRME_MODULE_FORMAT,
		   FIELD_PREP(LRME_MODULE_FORMAT_TARGET,
			      LRME_MODULE_FORMAT_PD10) |
		   FIELD_PREP(LRME_MODULE_FORMAT_REFERENCE,
			      LRME_MODULE_FORMAT_PD10));
	lrme_write(lrme, LRME_TARGET_UNPACKER,
		   FIELD_PREP(LRME_TARGET_UNPACKER_WIDTH, image->width));
	lrme_write(lrme, LRME_REFERENCE_UNPACKER,
		   FIELD_PREP(LRME_REFERENCE_UNPACKER_WIDTH, image->width));
	lrme_write(lrme, LRME_SW_OVERRIDE, 0);
	lrme_write(lrme, LRME_TARGET_HEIGHT, image->height);
	lrme_write(lrme, LRME_REFERENCE_HEIGHT, image->height);
}

static int lrme_runtime_resume(struct device *dev)
{
	struct lrme *lrme = dev_get_drvdata(dev);
	int ret;

	ret = icc_set_bw(lrme->icc_cfg, 0, MBps_to_icc(300));
	if (ret)
		return ret;
	ret = icc_set_bw(lrme->icc_mem, MBps_to_icc(8), MBps_to_icc(8));
	if (ret)
		goto err_cfg;
	ret = clk_bulk_prepare_enable(lrme->num_clks, lrme->clks);
	if (ret)
		goto err_mem;
	ret = lrme_reset(lrme);
	if (ret)
		goto err_clks;
	dev_dbg(dev, "version %#x\n", readl(lrme->base + LRME_HW_VERSION));
	return 0;

err_clks:
	lrme_enable_irqs(lrme, false);
	clk_bulk_disable_unprepare(lrme->num_clks, lrme->clks);
err_mem:
	icc_set_bw(lrme->icc_mem, 0, 0);
err_cfg:
	icc_set_bw(lrme->icc_cfg, 0, 0);
	return ret;
}

static int lrme_runtime_suspend(struct device *dev)
{
	struct lrme *lrme = dev_get_drvdata(dev);

	lrme_enable_irqs(lrme, false);
	synchronize_irq(lrme->irq);
	clk_bulk_disable_unprepare(lrme->num_clks, lrme->clks);
	icc_set_bw(lrme->icc_mem, 0, 0);
	icc_set_bw(lrme->icc_cfg, 0, 0);
	return 0;
}

/* -----------------------------------------------------------------------------
 * Jobs
 */

static struct lrme_buffer *lrme_next_buffer(struct lrme_node *node)
{
	struct lrme_buffer *buf;

	buf = list_first_entry(&node->buffers, struct lrme_buffer, list);
	list_del(&buf->list);
	return buf;
}

/*
 * Return the vectors, the image becomes the reference. Without a result the
 * buffer of the vectors is empty.
 */
static void lrme_end_job(struct lrme *lrme, size_t size)
{
	struct lrme_buffer *src = lrme->src, *dst = lrme->dst;

	lockdep_assert_held(&lrme->lock);

	src->vb.sequence = lrme->sequence++;
	dst->vb.sequence = src->vb.sequence;
	dst->vb.field = V4L2_FIELD_NONE;
	dst->vb.vb2_buf.timestamp = src->vb.vb2_buf.timestamp;
	vb2_set_plane_payload(&dst->vb.vb2_buf, 0, size);
	vb2_buffer_done(&dst->vb.vb2_buf, VB2_BUF_STATE_DONE);
	if (lrme->reference)
		vb2_buffer_done(&lrme->reference->vb.vb2_buf,
				VB2_BUF_STATE_DONE);
	lrme->reference = src;
	lrme->src = NULL;
	lrme->dst = NULL;
	lrme->started = false;
	lrme->failed = false;
	wake_up_all(&lrme->idle);
}

static void lrme_run(struct lrme *lrme)
{
	struct lrme_node *input = &lrme->nodes[LRME_INPUT];
	struct lrme_node *output = &lrme->nodes[LRME_OUTPUT];

	lockdep_assert_held(&lrme->lock);

	while (!lrme->src && !lrme->suspended && input->streaming &&
	       output->streaming && !list_empty(&input->buffers) &&
	       !list_empty(&output->buffers)) {
		lrme->src = lrme_next_buffer(input);
		lrme->dst = lrme_next_buffer(output);
		if (!lrme->reference || lrme->broken) {
			lrme_end_job(lrme, 0);
			continue;
		}

		lrme_set_input(lrme, LRME_RD_TARGET, lrme->src);
		lrme_set_input(lrme, LRME_RD_REFERENCE, lrme->reference);
		lrme_set_output(lrme, lrme->dst);
		lrme_set_search(lrme);
		lrme->deadline = jiffies + msecs_to_jiffies(WATCHDOG_MS);
		mod_delayed_work(system_dfl_wq, &lrme->watchdog,
				 msecs_to_jiffies(WATCHDOG_MS));
		/* Takes over the registers and starts */
		writel(LRME_RD_CMD_GO, lrme->base + LRME_RD_CMD);
	}
}

static irqreturn_t lrme_irq(int irq, void *data)
{
	struct lrme *lrme = data;
	u32 top, rd, wr0, wr1;

	top = readl(lrme->base + LRME_TOP_IRQ_STATUS);
	rd = readl(lrme->base + LRME_RD_IRQ_STATUS);
	wr0 = readl(lrme->base + LRME_WR_IRQ_STATUS_0);
	wr1 = readl(lrme->base + LRME_WR_IRQ_STATUS_1);
	if (!top && !rd && !wr0 && !wr1)
		return IRQ_NONE;

	writel(top, lrme->base + LRME_TOP_IRQ_CLEAR);
	writel(rd, lrme->base + LRME_RD_IRQ_CLEAR);
	writel(wr0, lrme->base + LRME_WR_IRQ_CLEAR_0);
	writel(wr1, lrme->base + LRME_WR_IRQ_CLEAR_1);
	writel(LRME_IRQ_CMD_CLEAR, lrme->base + LRME_TOP_IRQ_CMD);
	writel(LRME_IRQ_CMD_CLEAR, lrme->base + LRME_WR_IRQ_CMD);
	writel(LRME_IRQ_CMD_CLEAR, lrme->base + LRME_RD_IRQ_CMD);

	if (top & LRME_TOP_IRQ_RESET_DONE)
		complete(&lrme->reset_done);

	guard(spinlock)(&lrme->lock);

	if (!lrme->src || lrme->failed)
		return IRQ_HANDLED;
	if (top & LRME_TOP_IRQ_ERROR) {
		dev_err_ratelimited(lrme->dev, "bus violation %#x\n",
				    readl(lrme->base +
					  LRME_TOP_VIOLATION_STATUS));
		/* The reset has to sleep */
		lrme->failed = true;
		mod_delayed_work(system_dfl_wq, &lrme->watchdog, 0);
		return IRQ_HANDLED;
	}
	if (wr0 & LRME_WR_IRQ_REG_UPDATE)
		lrme->started = true;
	if (top & LRME_TOP_IRQ_IDLE && lrme->started) {
		lrme_end_job(lrme, lrme->meta.bytesperline * lrme->meta.height);
		lrme_run(lrme);
	}
	return IRQ_HANDLED;
}

static void lrme_watchdog(struct work_struct *work)
{
	struct lrme *lrme = container_of(work, struct lrme, watchdog.work);
	int ret;

	scoped_guard(spinlock_irqsave, &lrme->lock) {
		/* The job may be over, or it is the next one */
		if (!lrme->src)
			return;
		if (!lrme->failed && time_before(jiffies, lrme->deadline)) {
			queue_delayed_work(system_dfl_wq, &lrme->watchdog,
					   lrme->deadline - jiffies);
			return;
		}
		lrme->failed = true;
	}

	dev_err(lrme->dev, "no vectors of image %u\n", lrme->sequence);
	/* Afterwards the hardware does not access the buffers any more */
	ret = lrme_reset(lrme);

	scoped_guard(spinlock_irqsave, &lrme->lock) {
		if (ret)
			lrme->broken = true;
		lrme_end_job(lrme, 0);
		lrme_run(lrme);
	}
}

static bool lrme_is_idle(struct lrme *lrme)
{
	guard(spinlock_irqsave)(&lrme->lock);

	return !lrme->src;
}

/* -----------------------------------------------------------------------------
 * Buffers
 */

static u32 lrme_buffer_size(struct lrme_node *node)
{
	return node->id == LRME_INPUT ? node->lrme->pix.plane_fmt[0].sizeimage :
					node->lrme->meta.buffersize;
}

static int lrme_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			    unsigned int *num_planes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	u32 size = lrme_buffer_size(vb2_get_drv_priv(q));

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int lrme_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static int lrme_buf_prepare(struct vb2_buffer *vb)
{
	u32 size = lrme_buffer_size(vb2_get_drv_priv(vb->vb2_queue));

	return vb2_plane_size(vb, 0) < size ? -EINVAL : 0;
}

static void lrme_buf_queue(struct vb2_buffer *vb)
{
	struct lrme_node *node = vb2_get_drv_priv(vb->vb2_queue);

	guard(spinlock_irqsave)(&node->lrme->lock);

	list_add_tail(&to_lrme_buffer(vb)->list, &node->buffers);
	lrme_run(node->lrme);
}

static void lrme_return_buffers(struct lrme_node *node,
				enum vb2_buffer_state state)
{
	lockdep_assert_held(&node->lrme->lock);

	while (!list_empty(&node->buffers))
		vb2_buffer_done(&lrme_next_buffer(node)->vb.vb2_buf, state);
}

static int lrme_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct lrme_node *node = vb2_get_drv_priv(q);
	struct lrme *lrme = node->lrme;
	int ret;

	ret = pm_runtime_resume_and_get(lrme->dev);

	guard(spinlock_irqsave)(&lrme->lock);

	if (ret) {
		lrme_return_buffers(node, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	if (node->id == LRME_INPUT)
		lrme->sequence = 0;
	node->streaming = true;
	lrme_run(lrme);
	return 0;
}

static void lrme_stop_streaming(struct vb2_queue *q)
{
	struct lrme_node *node = vb2_get_drv_priv(q);
	struct lrme *lrme = node->lrme;

	scoped_guard(spinlock_irqsave, &lrme->lock) {
		node->streaming = false;
		lrme_return_buffers(node, VB2_BUF_STATE_ERROR);
	}
	/* The watchdog ends a job that hangs */
	wait_event(lrme->idle, lrme_is_idle(lrme));
	if (node->id == LRME_INPUT) {
		guard(spinlock_irqsave)(&lrme->lock);

		if (lrme->reference)
			vb2_buffer_done(&lrme->reference->vb.vb2_buf,
					VB2_BUF_STATE_ERROR);
		lrme->reference = NULL;
	}
	pm_runtime_put_autosuspend(lrme->dev);
}

static const struct vb2_ops lrme_queue_ops = {
	.queue_setup = lrme_queue_setup,
	.buf_out_validate = lrme_buf_out_validate,
	.buf_prepare = lrme_buf_prepare,
	.buf_queue = lrme_buf_queue,
	.start_streaming = lrme_start_streaming,
	.stop_streaming = lrme_stop_streaming,
};

/* -----------------------------------------------------------------------------
 * Formats
 */

/* Fill in what follows from the format of the images */
static void lrme_update_format(struct lrme *lrme)
{
	const struct v4l2_pix_format_mplane *pix = &lrme->pix;
	struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED];
	unsigned int best = UINT_MAX;
	int i;

	titan_pyramid_layout(pix->width, pix->height,
			     pix->plane_fmt[0].bytesperline, reduced);
	for (i = 0; i < TITAN_PYRAMID_REDUCED; i++) {
		unsigned int distance = abs_diff(reduced[i].width *
						 reduced[i].height,
						 (u32)SEARCH_BEST_PIXELS);

		if (reduced[i].width < SEARCH_MIN_WIDTH ||
		    reduced[i].height < SEARCH_MIN_HEIGHT ||
		    reduced[i].width > SEARCH_MAX_WIDTH ||
		    reduced[i].height > SEARCH_MAX_HEIGHT ||
		    distance >= best)
			continue;
		best = distance;
		lrme->search = reduced[i];
	}

	lrme->meta = (struct v4l2_meta_format) {
		.dataformat = V4L2_META_FMT_QCOM_LRME_VECTORS,
		.width = DIV_ROUND_UP(lrme->search.width, LRME_BLOCK_WIDTH),
		.height = DIV_ROUND_UP(lrme->search.height, LRME_BLOCK_HEIGHT),
	};
	lrme->meta.bytesperline = lrme->meta.width * 3 * sizeof(__le16);
	/* The bus writes 16 bytes at a time */
	lrme->meta.buffersize = ALIGN(lrme->meta.bytesperline *
				      lrme->meta.height, 16);
}

static void lrme_adjust_format(struct v4l2_pix_format_mplane *pix)
{
	struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED];
	struct v4l2_plane_pix_format *plane = &pix->plane_fmt[0];
	u32 stride;

	pix->pixelformat = V4L2_PIX_FMT_QCOM_P010_DS;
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

	stride = pix->width * 2;
	stride = clamp(plane->bytesperline, stride, 4 * stride);
	plane->bytesperline = ALIGN(stride, TITAN_PYRAMID_ALIGN);
	plane->sizeimage = titan_pyramid_layout(pix->width, pix->height,
						plane->bytesperline, reduced);
	memset(plane->reserved, 0, sizeof(plane->reserved));
	memset(pix->reserved, 0, sizeof(pix->reserved));
}

static int lrme_querycap(struct file *file, void *fh,
			 struct v4l2_capability *cap)
{
	strscpy(cap->driver, LRME_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Qualcomm LRME", sizeof(cap->card));
	return 0;
}

static int lrme_enum_fmt_out(struct file *file, void *fh,
			     struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_QCOM_P010_DS;
	return 0;
}

static int lrme_enum_framesizes(struct file *file, void *fh,
				struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || fsize->pixel_format != V4L2_PIX_FMT_QCOM_P010_DS)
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

static int lrme_g_fmt_out(struct file *file, void *fh, struct v4l2_format *f)
{
	struct lrme_node *node = video_drvdata(file);

	f->fmt.pix_mp = node->lrme->pix;
	return 0;
}

static int lrme_try_fmt_out(struct file *file, void *fh, struct v4l2_format *f)
{
	lrme_adjust_format(&f->fmt.pix_mp);
	return 0;
}

static int lrme_s_fmt_out(struct file *file, void *fh, struct v4l2_format *f)
{
	struct lrme_node *node = video_drvdata(file);
	struct lrme *lrme = node->lrme;

	/* The size of the output changes as well */
	if (vb2_is_busy(&lrme->nodes[LRME_INPUT].queue) ||
	    vb2_is_busy(&lrme->nodes[LRME_OUTPUT].queue))
		return -EBUSY;
	lrme_adjust_format(&f->fmt.pix_mp);
	lrme->pix = f->fmt.pix_mp;
	lrme_update_format(lrme);
	return 0;
}

static const struct v4l2_ioctl_ops lrme_input_ioctl_ops = {
	.vidioc_querycap = lrme_querycap,
	.vidioc_enum_fmt_vid_out = lrme_enum_fmt_out,
	.vidioc_enum_framesizes = lrme_enum_framesizes,
	.vidioc_g_fmt_vid_out_mplane = lrme_g_fmt_out,
	.vidioc_try_fmt_vid_out_mplane = lrme_try_fmt_out,
	.vidioc_s_fmt_vid_out_mplane = lrme_s_fmt_out,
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

static int lrme_enum_fmt_meta(struct file *file, void *fh,
			      struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_QCOM_LRME_VECTORS;
	f->flags = V4L2_FMT_FLAG_META_LINE_BASED;
	return 0;
}

/* It follows from the format of the images */
static int lrme_g_fmt_meta(struct file *file, void *fh, struct v4l2_format *f)
{
	struct lrme_node *node = video_drvdata(file);

	f->fmt.meta = node->lrme->meta;
	return 0;
}

static const struct v4l2_ioctl_ops lrme_output_ioctl_ops = {
	.vidioc_querycap = lrme_querycap,
	.vidioc_enum_fmt_meta_cap = lrme_enum_fmt_meta,
	.vidioc_g_fmt_meta_cap = lrme_g_fmt_meta,
	.vidioc_try_fmt_meta_cap = lrme_g_fmt_meta,
	.vidioc_s_fmt_meta_cap = lrme_g_fmt_meta,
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

static const struct v4l2_file_operations lrme_fops = {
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

static const struct v4l2_subdev_ops lrme_subdev_ops = {
};

static int lrme_init_node(struct lrme *lrme, enum lrme_node_id id)
{
	struct lrme_node *node = &lrme->nodes[id];
	struct video_device *vdev = &node->vdev;
	struct vb2_queue *q = &node->queue;
	const u32 flags = MEDIA_LNK_FL_IMMUTABLE | MEDIA_LNK_FL_ENABLED;
	bool input = id == LRME_INPUT;
	int ret;

	node->lrme = lrme;
	node->id = id;
	INIT_LIST_HEAD(&node->buffers);

	q->type = input ? V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE :
			  V4L2_BUF_TYPE_META_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = node;
	q->ops = &lrme_queue_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct lrme_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->dev = lrme->dev;
	q->lock = &lrme->mutex;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	snprintf(vdev->name, sizeof(vdev->name), "%s-%s", LRME_NAME,
		 input ? "input" : "output");
	vdev->v4l2_dev = &lrme->v4l2_dev;
	vdev->fops = &lrme_fops;
	vdev->ioctl_ops = input ? &lrme_input_ioctl_ops : &lrme_output_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &lrme->mutex;
	vdev->queue = q;
	vdev->vfl_dir = input ? VFL_DIR_TX : VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_IO_MC |
			    (input ? V4L2_CAP_VIDEO_OUTPUT_MPLANE :
				     V4L2_CAP_META_CAPTURE);
	video_set_drvdata(vdev, node);

	node->pad.flags = input ? MEDIA_PAD_FL_SOURCE : MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &node->pad);
	if (ret)
		return ret;
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;

	if (input)
		ret = media_create_pad_link(&vdev->entity, 0, &lrme->sd.entity,
					    id, flags);
	else
		ret = media_create_pad_link(&lrme->sd.entity, id, &vdev->entity,
					    0, flags);
	if (ret)
		vb2_video_unregister_device(vdev);
	return ret;
}

static int lrme_register(struct lrme *lrme)
{
	int num = 0, ret;

	lrme->mdev.dev = lrme->dev;
	strscpy(lrme->mdev.model, LRME_NAME, sizeof(lrme->mdev.model));
	media_device_init(&lrme->mdev);
	lrme->v4l2_dev.mdev = &lrme->mdev;
	ret = v4l2_device_register(lrme->dev, &lrme->v4l2_dev);
	if (ret)
		goto err_media;

	v4l2_subdev_init(&lrme->sd, &lrme_subdev_ops);
	lrme->sd.owner = THIS_MODULE;
	lrme->sd.dev = lrme->dev;
	lrme->sd.entity.function = MEDIA_ENT_F_PROC_VIDEO_STATISTICS;
	strscpy(lrme->sd.name, LRME_NAME, sizeof(lrme->sd.name));
	lrme->pads[LRME_INPUT].flags = MEDIA_PAD_FL_SINK;
	lrme->pads[LRME_OUTPUT].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&lrme->sd.entity, LRME_NUM_NODES,
				     lrme->pads);
	if (ret)
		goto err_v4l2;
	ret = v4l2_device_register_subdev(&lrme->v4l2_dev, &lrme->sd);
	if (ret)
		goto err_v4l2;

	for (num = 0; num < LRME_NUM_NODES; num++) {
		ret = lrme_init_node(lrme, num);
		if (ret)
			goto err_nodes;
	}
	ret = media_device_register(&lrme->mdev);
	if (ret)
		goto err_nodes;
	return 0;

err_nodes:
	while (--num >= 0)
		vb2_video_unregister_device(&lrme->nodes[num].vdev);
	v4l2_device_unregister_subdev(&lrme->sd);
err_v4l2:
	v4l2_device_unregister(&lrme->v4l2_dev);
err_media:
	media_device_cleanup(&lrme->mdev);
	return ret;
}

static void lrme_unregister(struct lrme *lrme)
{
	int i;

	media_device_unregister(&lrme->mdev);
	for (i = LRME_NUM_NODES - 1; i >= 0; i--)
		vb2_video_unregister_device(&lrme->nodes[i].vdev);
	v4l2_device_unregister_subdev(&lrme->sd);
	v4l2_device_unregister(&lrme->v4l2_dev);
	media_device_cleanup(&lrme->mdev);
}

/* -----------------------------------------------------------------------------
 * Device
 */

static void lrme_pause(struct lrme *lrme)
{
	scoped_guard(spinlock_irqsave, &lrme->lock)
		lrme->suspended = true;
	wait_event(lrme->idle, lrme_is_idle(lrme));
}

static void lrme_continue(struct lrme *lrme)
{
	guard(spinlock_irqsave)(&lrme->lock);

	lrme->suspended = false;
	lrme_run(lrme);
}

static int lrme_suspend(struct device *dev)
{
	struct lrme *lrme = dev_get_drvdata(dev);
	int ret;

	lrme_pause(lrme);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		lrme_continue(lrme);
	return ret;
}

static int lrme_resume(struct device *dev)
{
	struct lrme *lrme = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	/* Without power the images have no vectors */
	if (ret)
		lrme->broken = true;
	lrme_continue(lrme);
	return ret;
}

static const struct dev_pm_ops lrme_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(lrme_suspend, lrme_resume)
	RUNTIME_PM_OPS(lrme_runtime_suspend, lrme_runtime_resume, NULL)
};

static int lrme_init_power(struct lrme *lrme)
{
	static const char * const names[] = { "cx", "top" };
	const struct dev_pm_domain_attach_data domains = {
		.pd_names = names,
		.num_pd_names = ARRAY_SIZE(names),
	};
	struct device *dev = lrme->dev;
	int i, ret;

	ret = devm_pm_domain_attach_list(dev, &domains, &lrme->domains);
	if (ret < 0)
		return dev_err_probe(dev, ret, "No power domains\n");

	lrme->num_clks = devm_clk_bulk_get_all(dev, &lrme->clks);
	if (lrme->num_clks < 0)
		return dev_err_probe(dev, lrme->num_clks, "No clocks\n");
	for (i = 0; i < lrme->num_clks; i++) {
		if (strcmp(lrme->clks[i].id, "lrme"))
			continue;
		ret = clk_set_rate(lrme->clks[i].clk, CLK_RATE);
		if (ret)
			return dev_err_probe(dev, ret, "No clock rate\n");
	}

	lrme->icc_cfg = devm_of_icc_get(dev, "config");
	if (IS_ERR(lrme->icc_cfg))
		return dev_err_probe(dev, PTR_ERR(lrme->icc_cfg),
				     "No path to the registers\n");
	lrme->icc_mem = devm_of_icc_get(dev, "memory");
	if (IS_ERR(lrme->icc_mem))
		return dev_err_probe(dev, PTR_ERR(lrme->icc_mem),
				     "No path to the memory\n");
	return 0;
}

static int lrme_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct lrme *lrme;
	int ret;

	lrme = devm_kzalloc(dev, sizeof(*lrme), GFP_KERNEL);
	if (!lrme)
		return -ENOMEM;
	lrme->dev = dev;
	platform_set_drvdata(pdev, lrme);
	spin_lock_init(&lrme->lock);
	init_waitqueue_head(&lrme->idle);
	init_completion(&lrme->reset_done);
	INIT_DELAYED_WORK(&lrme->watchdog, lrme_watchdog);
	ret = devm_mutex_init(dev, &lrme->mutex);
	if (ret)
		return ret;
	lrme->pix.width = 1920;
	lrme->pix.height = 1080;
	lrme_adjust_format(&lrme->pix);
	lrme_update_format(lrme);

	lrme->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(lrme->base))
		return PTR_ERR(lrme->base);
	lrme->irq = platform_get_irq(pdev, 0);
	if (lrme->irq < 0)
		return lrme->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	ret = lrme_init_power(lrme);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, lrme->irq, lrme_irq, 0, LRME_NAME, lrme);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, 500);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	ret = lrme_register(lrme);
	if (ret) {
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_disable(dev);
	}
	return ret;
}

static void lrme_remove(struct platform_device *pdev)
{
	struct lrme *lrme = platform_get_drvdata(pdev);

	lrme_unregister(lrme);
	pm_runtime_dont_use_autosuspend(lrme->dev);
	pm_runtime_disable(lrme->dev);
	if (!pm_runtime_status_suspended(lrme->dev))
		lrme_runtime_suspend(lrme->dev);
	cancel_delayed_work_sync(&lrme->watchdog);
}

/* The IOMMU stops to translate when the system goes down */
static void lrme_shutdown(struct platform_device *pdev)
{
	struct lrme *lrme = platform_get_drvdata(pdev);

	lrme_pause(lrme);
}

static const struct of_device_id lrme_of_match[] = {
	{ .compatible = "qcom,sdm845-lrme" },
	{ }
};
MODULE_DEVICE_TABLE(of, lrme_of_match);

static struct platform_driver lrme_driver = {
	.probe = lrme_probe,
	.remove = lrme_remove,
	.shutdown = lrme_shutdown,
	.driver = {
		.name = LRME_NAME,
		.of_match_table = lrme_of_match,
		.pm = pm_ptr(&lrme_pm_ops),
	},
};
module_platform_driver(lrme_driver);

MODULE_DESCRIPTION("Qualcomm Titan 170 low resolution motion estimation");
MODULE_LICENSE("GPL");
