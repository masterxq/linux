// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 JPEG encoder
 *
 * The hardware reads an image, compresses it with the Huffman tables of the
 * JPEG standard and writes the scan data. The driver adds the header.
 *
 * Based on the SM8250 JPEG encoder driver by Atanas Filipov,
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <media/jpeg.h>
#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-jpeg.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "jpeg-enc-regs.h"

#define JENC_NAME		"qcom-jpeg-enc"

#define MCU_SIZE		16
#define MIN_WIDTH		128
#define MIN_HEIGHT		96
#define MAX_SIZE		8192
#define STRIDE_ALIGN		64
#define MAX_STRIDE		(2 * MAX_SIZE)

#define MAX_QUALITY		98
#define DEFAULT_QUALITY		95

/* The scan data starts behind it and has to be aligned for the bus */
#define HEADER_SIZE		640
#define SOS_SIZE		14

#define CLK_RATE		600000000
#define RESET_TIMEOUT_MS	100
/* The largest image takes much less */
#define WATCHDOG_MS		1000

struct jenc_buffer {
	struct v4l2_m2m_buffer mb;
	/* Quality that the image has been compressed with */
	u8 quality;
};

struct jenc {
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
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m;
	struct mutex mutex;	/* ioctls */

	struct completion reset_done;
	struct delayed_work watchdog;

	spinlock_t lock;	/* all below */
	/* The one whose image is in the hardware */
	struct jenc_ctx *running;
	unsigned long deadline;
	/* The job has failed, the watchdog ends it */
	bool failed;
};

struct jenc_ctx {
	struct jenc *jenc;
	struct v4l2_fh fh;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *quality;
	struct v4l2_pix_format_mplane src;
	struct v4l2_pix_format_mplane dst;
	u32 src_sequence;
	u32 dst_sequence;
};

static struct jenc_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct jenc_ctx, fh);
}

static struct jenc_buffer *to_jenc_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct jenc_buffer, mb.vb);
}

/* -----------------------------------------------------------------------------
 * JPEG header
 */

static u8 jenc_quantizer(const u8 *table, unsigned int i, unsigned int quality)
{
	unsigned int scale = quality < 50 ? 5000 / quality : 200 - 2 * quality;

	return clamp((table[i] * scale + 50) / 100, 1, 255);
}

static u8 *jenc_put(u8 *p, const u8 *data, size_t size)
{
	memcpy(p, data, size);
	return p + size;
}

static u8 *jenc_put_segment(u8 *p, u8 marker, u16 size)
{
	*p++ = 0xff;
	*p++ = marker;
	/* The size contains itself, but not the marker */
	put_unaligned_be16(size, p);
	return p + 2;
}

static u8 *jenc_put_quantization(u8 *p, u8 id, const u8 *table,
				 unsigned int quality)
{
	int i;

	p = jenc_put_segment(p, JPEG_MARKER_DQT, 3 + V4L2_JPEG_PIXELS_IN_BLOCK);
	*p++ = id;
	for (i = 0; i < V4L2_JPEG_PIXELS_IN_BLOCK; i++)
		*p++ = jenc_quantizer(table, v4l2_jpeg_zigzag_scan_index[i],
				      quality);
	return p;
}

static u8 *jenc_put_huffman(u8 *p, u8 id, const u8 *dc, const u8 *ac)
{
	*p++ = id;
	p = jenc_put(p, dc, V4L2_JPEG_REF_HT_DC_LEN);
	*p++ = 0x10 | id;
	return jenc_put(p, ac, V4L2_JPEG_REF_HT_AC_LEN);
}

static void jenc_write_header(u8 *header, unsigned int width,
			      unsigned int height, unsigned int quality)
{
	/* Version 1.1, square pixels, no thumbnail */
	static const u8 jfif[] = {
		'J', 'F', 'I', 'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0,
	};
	/* Number, sampling and quantization table of the components */
	static const u8 components[] = {
		3, 1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1,
	};
	/* Huffman tables of the components, all coefficients in one scan */
	static const u8 scan[] = {
		3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0,
	};
	u8 *p = header;
	size_t padding;

	*p++ = 0xff;
	*p++ = JPEG_MARKER_SOI;

	p = jenc_put_segment(p, JPEG_MARKER_APP0, 2 + sizeof(jfif));
	p = jenc_put(p, jfif, sizeof(jfif));

	p = jenc_put_quantization(p, 0, v4l2_jpeg_ref_table_luma_qt, quality);
	p = jenc_put_quantization(p, 1, v4l2_jpeg_ref_table_chroma_qt, quality);

	p = jenc_put_segment(p, JPEG_MARKER_SOF0, 2 + 5 + sizeof(components));
	*p++ = 8;
	put_unaligned_be16(height, p);
	put_unaligned_be16(width, p + 2);
	p = jenc_put(p + 4, components, sizeof(components));

	p = jenc_put_segment(p, JPEG_MARKER_DHT,
			     2 + 2 * (1 + V4L2_JPEG_REF_HT_DC_LEN +
				      1 + V4L2_JPEG_REF_HT_AC_LEN));
	p = jenc_put_huffman(p, 0, v4l2_jpeg_ref_table_luma_dc_ht,
			     v4l2_jpeg_ref_table_luma_ac_ht);
	p = jenc_put_huffman(p, 1, v4l2_jpeg_ref_table_chroma_dc_ht,
			     v4l2_jpeg_ref_table_chroma_ac_ht);

	/* An empty comment fills the space up to the last segment */
	padding = header + HEADER_SIZE - SOS_SIZE - p;
	p = jenc_put_segment(p, JPEG_MARKER_COM, padding - 2);
	memset(p, 0, padding - 4);
	p += padding - 4;

	p = jenc_put_segment(p, JPEG_MARKER_SOS, 2 + sizeof(scan));
	jenc_put(p, scan, sizeof(scan));
}

/* -----------------------------------------------------------------------------
 * Hardware
 */

static void jenc_write(struct jenc *jenc, u32 reg, u32 value)
{
	writel_relaxed(value, jenc->base + reg);
}

static int jenc_reset(struct jenc *jenc)
{
	reinit_completion(&jenc->reset_done);
	jenc_write(jenc, JPEG_IRQ_MASK, 0);
	jenc_write(jenc, JPEG_IRQ_CLEAR, ~0);
	jenc_write(jenc, JPEG_IRQ_MASK, JPEG_IRQ_RESET_ACK);
	writel(JPEG_RESET_CMD_FE | JPEG_RESET_CMD_WE | JPEG_RESET_CMD_ENCODER |
	       JPEG_RESET_CMD_SCALE | JPEG_RESET_CMD_REGISTER |
	       JPEG_RESET_CMD_MISR | JPEG_RESET_CMD_CORE,
	       jenc->base + JPEG_RESET_CMD);
	if (!wait_for_completion_timeout(&jenc->reset_done,
					 msecs_to_jiffies(RESET_TIMEOUT_MS))) {
		dev_err(jenc->dev, "reset timed out\n");
		return -ETIMEDOUT;
	}
	return 0;
}

static void jenc_set_input(struct jenc *jenc,
			   const struct v4l2_pix_format_mplane *pix,
			   dma_addr_t addr)
{
	u32 stride = pix->plane_fmt[0].bytesperline;
	u32 cfg = FIELD_PREP(JPEG_FE_CFG_BURST_LENGTH, 7) |
		  FIELD_PREP(JPEG_FE_CFG_FORMAT, JPEG_FE_CFG_FORMAT_SEMIPLANAR) |
		  JPEG_FE_CFG_BOTTOM_PAD_EN | JPEG_FE_CFG_PLANE_EN(0) |
		  JPEG_FE_CFG_PLANE_EN(1) |
		  FIELD_PREP(JPEG_FE_CFG_MAL_BOUNDARY, 2) | JPEG_FE_CFG_MAL_EN;
	int i;

	if (pix->pixelformat == V4L2_PIX_FMT_NV21)
		cfg |= JPEG_FE_CFG_CRCB;
	jenc_write(jenc, JPEG_FE_CFG, cfg);

	/* The registers of the third plane repeat those of the second */
	for (i = 0; i < 3; i++) {
		u32 lines = i ? pix->height / 2 : pix->height;

		jenc_write(jenc, JPEG_FE_SIZE(i),
			   FIELD_PREP(JPEG_FE_SIZE_WIDTH, pix->width - 1) |
			   FIELD_PREP(JPEG_FE_SIZE_HEIGHT, lines - 1));
		jenc_write(jenc, JPEG_FE_STRIDE(i), stride);
		jenc_write(jenc, JPEG_FE_HINIT(i), 0);
		jenc_write(jenc, JPEG_FE_VINIT(i), 0);
		jenc_write(jenc, JPEG_FE_OFFSET(i), 0);
	}
	jenc_write(jenc, JPEG_FE_BOTTOM_PAD,
		   DIV_ROUND_UP(pix->height, MCU_SIZE) - 1);
	jenc_write(jenc, JPEG_FE_ADDR(0), lower_32_bits(addr));
	jenc_write(jenc, JPEG_FE_ADDR(1),
		   lower_32_bits(addr + stride * pix->height));
}

static void jenc_set_output(struct jenc *jenc,
			    const struct v4l2_pix_format_mplane *pix,
			    dma_addr_t addr, u32 size)
{
	/* The buffer is an image with lines of at most 32 KiB */
	u32 lines = 1 << (max(ilog2(size), 16) - 14);

	jenc_write(jenc, JPEG_WE_CFG,
		   FIELD_PREP(JPEG_WE_CFG_BURST_LENGTH, 3) | JPEG_WE_CFG_CRCB |
		   JPEG_WE_CFG_PLANE_EN(0) |
		   FIELD_PREP(JPEG_WE_CFG_MAL_BOUNDARY, 5) |
		   JPEG_WE_CFG_POP_BUFFER_ON_EOS);
	jenc_write(jenc, JPEG_WE_SIZE(0), size);
	jenc_write(jenc, JPEG_WE_STRIDE(0), size / lines);
	jenc_write(jenc, JPEG_WE_HINIT(0), 0);
	jenc_write(jenc, JPEG_WE_VINIT(0), 0);
	jenc_write(jenc, JPEG_WE_HSTEP(0), size / lines);
	jenc_write(jenc, JPEG_WE_VSTEP(0), lines);
	jenc_write(jenc, JPEG_WE_BLOCKS(0),
		   FIELD_PREP(JPEG_WE_BLOCKS_PER_ROW,
			      ALIGN(pix->width / 128, 16)) |
		   FIELD_PREP(JPEG_WE_BLOCKS_PER_COLUMN,
			      ALIGN(pix->height / 16, 16)));
	jenc_write(jenc, JPEG_WE_ADDR(0), lower_32_bits(addr));
}

static void jenc_set_encoder(struct jenc *jenc,
			     const struct v4l2_pix_format_mplane *pix)
{
	int i;

	jenc_write(jenc, JPEG_ENC_CFG,
		   FIELD_PREP(JPEG_ENC_CFG_FORMAT, JPEG_ENC_CFG_FORMAT_420) |
		   JPEG_ENC_CFG_APPLY_EOI);
	jenc_write(jenc, JPEG_ENC_IMAGE_SIZE,
		   FIELD_PREP(JPEG_ENC_IMAGE_SIZE_COLUMNS,
			      pix->width / MCU_SIZE - 1) |
		   FIELD_PREP(JPEG_ENC_IMAGE_SIZE_ROWS,
			      DIV_ROUND_UP(pix->height, MCU_SIZE) - 1));
	for (i = 0; i < 3; i++) {
		jenc_write(jenc, JPEG_SCALE_HSTEP(i), JPEG_SCALE_STEP_ONE);
		jenc_write(jenc, JPEG_SCALE_VSTEP(i), JPEG_SCALE_STEP_ONE);
	}
}

/* The hardware multiplies with the reciprocals, they are in raster order */
static void jenc_set_quantization(struct jenc *jenc, unsigned int quality)
{
	static const u8 * const tables[] = {
		v4l2_jpeg_ref_table_luma_qt, v4l2_jpeg_ref_table_chroma_qt,
	};
	int i, k;

	writel(0, jenc->base + JPEG_DMI_ADDR);
	writel(FIELD_PREP(JPEG_DMI_CFG_MEMORY,
			  JPEG_DMI_CFG_MEMORY_QUANTIZATION) |
	       JPEG_DMI_CFG_AUTO_INCREMENT, jenc->base + JPEG_DMI_CFG);
	for (i = 0; i < ARRAY_SIZE(tables); i++)
		for (k = 0; k < V4L2_JPEG_PIXELS_IN_BLOCK; k++)
			writel(min(0x10000 / jenc_quantizer(tables[i], k,
							    quality), 0xffff),
			       jenc->base + JPEG_DMI_DATA);
	writel(0, jenc->base + JPEG_DMI_CFG);
}

static void jenc_start(struct jenc *jenc, struct jenc_ctx *ctx,
		       struct vb2_buffer *src, struct vb2_buffer *dst)
{
	jenc_write(jenc, JPEG_CORE_CFG,
		   JPEG_CORE_CFG_FE_EN | JPEG_CORE_CFG_WE_EN |
		   JPEG_CORE_CFG_ENC_EN | JPEG_CORE_CFG_TESTBUS_EN |
		   JPEG_CORE_CFG_MODE);
	jenc_set_encoder(jenc, &ctx->src);
	jenc_set_quantization(jenc, to_jenc_buffer(dst)->quality);
	jenc_write(jenc, JPEG_IRQ_MASK, JPEG_IRQ_DONE | JPEG_IRQ_ERRORS);
	/* The addresses go to queues, so empty them before */
	writel(JPEG_HW_CMD_CLEAR_RD_QUEUES | JPEG_HW_CMD_CLEAR_WR_QUEUES,
	       jenc->base + JPEG_HW_CMD);
	jenc_set_input(jenc, &ctx->src, vb2_dma_contig_plane_dma_addr(src, 0));
	jenc_set_output(jenc, &ctx->src,
			vb2_dma_contig_plane_dma_addr(dst, 0) + HEADER_SIZE,
			vb2_plane_size(dst, 0) - HEADER_SIZE);
	writel(JPEG_HW_CMD_START, jenc->base + JPEG_HW_CMD);
}

static int jenc_runtime_resume(struct device *dev)
{
	struct jenc *jenc = dev_get_drvdata(dev);
	int ret;

	ret = icc_set_bw(jenc->icc_cfg, 0, MBps_to_icc(300));
	if (ret)
		return ret;
	ret = icc_set_bw(jenc->icc_mem, MBps_to_icc(640), MBps_to_icc(1280));
	if (ret)
		goto err_cfg;
	ret = clk_bulk_prepare_enable(jenc->num_clks, jenc->clks);
	if (ret)
		goto err_mem;
	dev_dbg(dev, "version %#x\n", readl(jenc->base + JPEG_HW_VERSION));
	return 0;

err_mem:
	icc_set_bw(jenc->icc_mem, 0, 0);
err_cfg:
	icc_set_bw(jenc->icc_cfg, 0, 0);
	return ret;
}

static int jenc_runtime_suspend(struct device *dev)
{
	struct jenc *jenc = dev_get_drvdata(dev);

	writel(0, jenc->base + JPEG_IRQ_MASK);
	readl(jenc->base + JPEG_IRQ_MASK);
	synchronize_irq(jenc->irq);
	clk_bulk_disable_unprepare(jenc->num_clks, jenc->clks);
	icc_set_bw(jenc->icc_mem, 0, 0);
	icc_set_bw(jenc->icc_cfg, 0, 0);
	return 0;
}

/* -----------------------------------------------------------------------------
 * Jobs
 */

/* Without a result, the size is zero */
static void jenc_end_job(struct jenc_ctx *ctx, u32 size)
{
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m_ctx);

	src->sequence = ctx->src_sequence++;
	dst->sequence = ctx->dst_sequence++;
	dst->field = V4L2_FIELD_NONE;
	v4l2_m2m_buf_copy_metadata(src, dst);
	vb2_set_plane_payload(&dst->vb2_buf, 0, size);
	v4l2_m2m_buf_done_and_job_finish(ctx->jenc->m2m, m2m_ctx,
					 size ? VB2_BUF_STATE_DONE :
						VB2_BUF_STATE_ERROR);
}

static void jenc_device_run(void *priv)
{
	struct jenc_ctx *ctx = priv;
	struct jenc *jenc = ctx->jenc;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	if (jenc_reset(jenc)) {
		jenc_end_job(ctx, 0);
		return;
	}

	to_jenc_buffer(&dst->vb2_buf)->quality = v4l2_ctrl_g_ctrl(ctx->quality);

	guard(spinlock_irqsave)(&jenc->lock);

	jenc->running = ctx;
	jenc->failed = false;
	jenc->deadline = jiffies + msecs_to_jiffies(WATCHDOG_MS);
	mod_delayed_work(system_dfl_wq, &jenc->watchdog,
			 msecs_to_jiffies(WATCHDOG_MS));
	jenc_start(jenc, ctx, &src->vb2_buf, &dst->vb2_buf);
}

static const struct v4l2_m2m_ops jenc_m2m_ops = {
	.device_run = jenc_device_run,
};

static irqreturn_t jenc_irq(int irq, void *data)
{
	struct jenc *jenc = data;
	struct jenc_ctx *ctx;
	u32 status, size;

	status = readl(jenc->base + JPEG_IRQ_STATUS);
	if (!status)
		return IRQ_NONE;
	writel(status, jenc->base + JPEG_IRQ_CLEAR);

	if (status & JPEG_IRQ_RESET_ACK)
		complete(&jenc->reset_done);

	scoped_guard(spinlock, &jenc->lock) {
		ctx = jenc->running;
		if (!ctx || jenc->failed ||
		    !(status & (JPEG_IRQ_DONE | JPEG_IRQ_ERRORS)))
			return IRQ_HANDLED;
		if (status & JPEG_IRQ_ERRORS) {
			dev_err_ratelimited(jenc->dev, "error %#x\n", status);
			/* The reset has to sleep */
			jenc->failed = true;
			mod_delayed_work(system_dfl_wq, &jenc->watchdog, 0);
			return IRQ_HANDLED;
		}
		jenc->running = NULL;
	}
	size = FIELD_GET(JPEG_ENC_OUT_SIZE_BYTES,
			 readl(jenc->base + JPEG_ENC_OUT_SIZE));
	jenc_end_job(ctx, size ? HEADER_SIZE + size : 0);
	return IRQ_HANDLED;
}

static void jenc_watchdog(struct work_struct *work)
{
	struct jenc *jenc = container_of(work, struct jenc, watchdog.work);
	struct jenc_ctx *ctx;

	scoped_guard(spinlock_irqsave, &jenc->lock) {
		ctx = jenc->running;
		/* The job may be over, or it is the next one with its own work */
		if (!ctx ||
		    (!jenc->failed && time_before(jiffies, jenc->deadline)))
			return;
		jenc->running = NULL;
	}

	dev_err(jenc->dev, "no JPEG of image %u\n", ctx->src_sequence);
	/* Afterwards the hardware does not access the buffers any more */
	jenc_reset(jenc);
	jenc_end_job(ctx, 0);
}

/* -----------------------------------------------------------------------------
 * Buffers
 */

static struct v4l2_pix_format_mplane *jenc_format(struct jenc_ctx *ctx,
						  unsigned int type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->src : &ctx->dst;
}

static int jenc_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			    unsigned int *num_planes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct jenc_ctx *ctx = vb2_get_drv_priv(q);
	u32 size = jenc_format(ctx, q->type)->plane_fmt[0].sizeimage;

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int jenc_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static int jenc_buf_prepare(struct vb2_buffer *vb)
{
	struct jenc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = jenc_format(ctx, vb->type)->plane_fmt[0].sizeimage;

	return vb2_plane_size(vb, 0) < size ? -EINVAL : 0;
}

/* Here the CPU owns the buffer, also if it is not coherent */
static void jenc_buf_finish(struct vb2_buffer *vb)
{
	struct jenc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	void *header;

	if (V4L2_TYPE_IS_OUTPUT(vb->type) || vb->state != VB2_BUF_STATE_DONE)
		return;
	header = vb2_plane_vaddr(vb, 0);
	if (header)
		jenc_write_header(header, ctx->src.width, ctx->src.height,
				  to_jenc_buffer(vb)->quality);
	else
		vb2_set_plane_payload(vb, 0, 0);
}

static void jenc_buf_queue(struct vb2_buffer *vb)
{
	struct jenc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void jenc_return_buffers(struct vb2_queue *q,
				enum vb2_buffer_state state)
{
	struct jenc_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vb;

	while ((vb = V4L2_TYPE_IS_OUTPUT(q->type) ?
			v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
			v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
		v4l2_m2m_buf_done(vb, state);
}

static int jenc_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct jenc_ctx *ctx = vb2_get_drv_priv(q);
	int ret;

	ret = pm_runtime_resume_and_get(ctx->jenc->dev);
	if (ret) {
		jenc_return_buffers(q, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	if (V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->src_sequence = 0;
	else
		ctx->dst_sequence = 0;
	return 0;
}

/* The core has waited for the running job */
static void jenc_stop_streaming(struct vb2_queue *q)
{
	struct jenc_ctx *ctx = vb2_get_drv_priv(q);

	jenc_return_buffers(q, VB2_BUF_STATE_ERROR);
	pm_runtime_put_autosuspend(ctx->jenc->dev);
}

static const struct vb2_ops jenc_queue_ops = {
	.queue_setup = jenc_queue_setup,
	.buf_out_validate = jenc_buf_out_validate,
	.buf_prepare = jenc_buf_prepare,
	.buf_finish = jenc_buf_finish,
	.buf_queue = jenc_buf_queue,
	.start_streaming = jenc_start_streaming,
	.stop_streaming = jenc_stop_streaming,
};

static int jenc_init_queue(struct jenc_ctx *ctx, struct vb2_queue *q)
{
	q->drv_priv = ctx;
	q->ops = &jenc_queue_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct jenc_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->dev = ctx->jenc->dev;
	q->lock = &ctx->jenc->mutex;
	return vb2_queue_init(q);
}

static int jenc_init_queues(void *priv, struct vb2_queue *src,
			    struct vb2_queue *dst)
{
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP | VB2_DMABUF;
	ret = jenc_init_queue(priv, src);
	if (ret)
		return ret;

	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	/*
	 * The CPU writes the header after the hardware, imported memory would
	 * lose it if its owner invalidates the cache.
	 */
	dst->io_modes = VB2_MMAP;
	dst->allow_cache_hints = true;
	return jenc_init_queue(priv, dst);
}

/* -----------------------------------------------------------------------------
 * Formats
 */

static const u32 jenc_src_formats[] = { V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV21 };

static void jenc_adjust_src(struct v4l2_pix_format_mplane *pix)
{
	struct v4l2_plane_pix_format *plane = &pix->plane_fmt[0];
	u32 stride;

	if (pix->pixelformat != V4L2_PIX_FMT_NV21)
		pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->width = clamp(pix->width, MIN_WIDTH, MAX_SIZE) & ~(MCU_SIZE - 1);
	pix->height = clamp(pix->height, MIN_HEIGHT, MAX_SIZE) & ~1;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->flags = 0;
	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT) {
		pix->colorspace = V4L2_COLORSPACE_SRGB;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
		pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
		pix->xfer_func = V4L2_XFER_FUNC_SRGB;
	}

	stride = clamp(plane->bytesperline, pix->width, MAX_STRIDE);
	plane->bytesperline = ALIGN(stride, STRIDE_ALIGN);
	plane->sizeimage = plane->bytesperline * pix->height * 3 / 2;
	memset(plane->reserved, 0, sizeof(plane->reserved));
	memset(pix->reserved, 0, sizeof(pix->reserved));
}

/* All but the size of the buffer follows from the image */
static void jenc_adjust_dst(struct v4l2_pix_format_mplane *pix,
			    const struct v4l2_pix_format_mplane *src)
{
	struct v4l2_plane_pix_format *plane = &pix->plane_fmt[0];
	u32 size = HEADER_SIZE + src->width * src->height * 3 / 2;
	/* Noise may need more at the best quality */
	u32 sizeimage = clamp(plane->sizeimage, size, 2 * size);

	*pix = *src;
	pix->pixelformat = V4L2_PIX_FMT_JPEG;
	plane->bytesperline = 0;
	plane->sizeimage = PAGE_ALIGN(sizeimage);
}

static int jenc_querycap(struct file *file, void *fh,
			 struct v4l2_capability *cap)
{
	strscpy(cap->driver, JENC_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Qualcomm JPEG encoder", sizeof(cap->card));
	return 0;
}

static int jenc_enum_fmt_src(struct file *file, void *fh,
			     struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(jenc_src_formats))
		return -EINVAL;
	f->pixelformat = jenc_src_formats[f->index];
	return 0;
}

static int jenc_enum_fmt_dst(struct file *file, void *fh,
			     struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_JPEG;
	return 0;
}

static int jenc_enum_framesizes(struct file *file, void *fh,
				struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || (fsize->pixel_format != V4L2_PIX_FMT_JPEG &&
			     fsize->pixel_format != V4L2_PIX_FMT_NV12 &&
			     fsize->pixel_format != V4L2_PIX_FMT_NV21))
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MIN_WIDTH;
	fsize->stepwise.max_width = MAX_SIZE;
	fsize->stepwise.step_width = MCU_SIZE;
	fsize->stepwise.min_height = MIN_HEIGHT;
	fsize->stepwise.max_height = MAX_SIZE;
	fsize->stepwise.step_height = 2;
	return 0;
}

static int jenc_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.pix_mp = *jenc_format(file_to_ctx(file), f->type);
	return 0;
}

static int jenc_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	if (V4L2_TYPE_IS_OUTPUT(f->type))
		jenc_adjust_src(&f->fmt.pix_mp);
	else
		jenc_adjust_dst(&f->fmt.pix_mp, &file_to_ctx(file)->src);
	return 0;
}

static int jenc_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct jenc_ctx *ctx = file_to_ctx(file);

	/* The image also determines the format of the JPEG */
	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)) ||
	    (V4L2_TYPE_IS_OUTPUT(f->type) &&
	     vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx))))
		return -EBUSY;

	jenc_try_fmt(file, fh, f);
	*jenc_format(ctx, f->type) = f->fmt.pix_mp;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->dst.plane_fmt[0].sizeimage = 0;
		jenc_adjust_dst(&ctx->dst, &ctx->src);
	}
	return 0;
}

static const struct v4l2_ioctl_ops jenc_ioctl_ops = {
	.vidioc_querycap = jenc_querycap,
	.vidioc_enum_fmt_vid_cap = jenc_enum_fmt_dst,
	.vidioc_enum_fmt_vid_out = jenc_enum_fmt_src,
	.vidioc_enum_framesizes = jenc_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = jenc_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = jenc_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = jenc_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = jenc_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = jenc_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = jenc_s_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int jenc_open(struct file *file)
{
	struct jenc *jenc = video_drvdata(file);
	struct jenc_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->jenc = jenc;
	ctx->src.width = 1920;
	ctx->src.height = 1080;
	jenc_adjust_src(&ctx->src);
	jenc_adjust_dst(&ctx->dst, &ctx->src);

	v4l2_ctrl_handler_init(&ctx->ctrls, 1);
	ctx->quality = v4l2_ctrl_new_std(&ctx->ctrls, NULL,
					 V4L2_CID_JPEG_COMPRESSION_QUALITY,
					 1, MAX_QUALITY, 1, DEFAULT_QUALITY);
	ret = ctx->ctrls.error;
	if (ret)
		goto err_ctrls;

	v4l2_fh_init(&ctx->fh, &jenc->vdev);
	ctx->fh.ctrl_handler = &ctx->ctrls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(jenc->m2m, ctx, jenc_init_queues);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_fh;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_fh:
	v4l2_fh_exit(&ctx->fh);
err_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return ret;
}

static int jenc_release(struct file *file)
{
	struct jenc_ctx *ctx = file_to_ctx(file);

	scoped_guard(mutex, &ctx->jenc->mutex)
		v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations jenc_fops = {
	.owner = THIS_MODULE,
	.open = jenc_open,
	.release = jenc_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* -----------------------------------------------------------------------------
 * Device
 */

static int jenc_register(struct jenc *jenc)
{
	struct video_device *vdev = &jenc->vdev;
	int ret;

	jenc->mdev.dev = jenc->dev;
	strscpy(jenc->mdev.model, JENC_NAME, sizeof(jenc->mdev.model));
	media_device_init(&jenc->mdev);
	jenc->v4l2_dev.mdev = &jenc->mdev;
	ret = v4l2_device_register(jenc->dev, &jenc->v4l2_dev);
	if (ret)
		goto err_media;

	jenc->m2m = v4l2_m2m_init(&jenc_m2m_ops);
	if (IS_ERR(jenc->m2m)) {
		ret = PTR_ERR(jenc->m2m);
		goto err_v4l2;
	}

	strscpy(vdev->name, JENC_NAME, sizeof(vdev->name));
	vdev->v4l2_dev = &jenc->v4l2_dev;
	vdev->fops = &jenc_fops;
	vdev->ioctl_ops = &jenc_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &jenc->mutex;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M_MPLANE;
	video_set_drvdata(vdev, jenc);
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	ret = v4l2_m2m_register_media_controller(jenc->m2m, vdev,
						 MEDIA_ENT_F_PROC_VIDEO_ENCODER);
	if (ret)
		goto err_vdev;
	ret = media_device_register(&jenc->mdev);
	if (ret)
		goto err_mc;
	return 0;

err_mc:
	v4l2_m2m_unregister_media_controller(jenc->m2m);
err_vdev:
	video_unregister_device(vdev);
err_m2m:
	v4l2_m2m_release(jenc->m2m);
err_v4l2:
	v4l2_device_unregister(&jenc->v4l2_dev);
err_media:
	media_device_cleanup(&jenc->mdev);
	return ret;
}

static void jenc_unregister(struct jenc *jenc)
{
	media_device_unregister(&jenc->mdev);
	v4l2_m2m_unregister_media_controller(jenc->m2m);
	video_unregister_device(&jenc->vdev);
	v4l2_m2m_release(jenc->m2m);
	v4l2_device_unregister(&jenc->v4l2_dev);
	media_device_cleanup(&jenc->mdev);
}

static int jenc_suspend(struct device *dev)
{
	struct jenc *jenc = dev_get_drvdata(dev);
	int ret;

	v4l2_m2m_suspend(jenc->m2m);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		v4l2_m2m_resume(jenc->m2m);
	return ret;
}

static int jenc_resume(struct device *dev)
{
	struct jenc *jenc = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	/* Without power the jobs stay in the queue */
	if (ret)
		return ret;
	v4l2_m2m_resume(jenc->m2m);
	return 0;
}

static const struct dev_pm_ops jenc_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(jenc_suspend, jenc_resume)
	RUNTIME_PM_OPS(jenc_runtime_suspend, jenc_runtime_resume, NULL)
};

static int jenc_init_power(struct jenc *jenc)
{
	static const char * const names[] = { "cx", "top" };
	const struct dev_pm_domain_attach_data domains = {
		.pd_names = names,
		.num_pd_names = ARRAY_SIZE(names),
	};
	struct device *dev = jenc->dev;
	int i, ret;

	ret = devm_pm_domain_attach_list(dev, &domains, &jenc->domains);
	if (ret < 0)
		return dev_err_probe(dev, ret, "No power domains\n");

	jenc->num_clks = devm_clk_bulk_get_all(dev, &jenc->clks);
	if (jenc->num_clks < 0)
		return dev_err_probe(dev, jenc->num_clks, "No clocks\n");
	for (i = 0; i < jenc->num_clks; i++) {
		if (strcmp(jenc->clks[i].id, "jpeg"))
			continue;
		ret = clk_set_rate(jenc->clks[i].clk, CLK_RATE);
		if (ret)
			return dev_err_probe(dev, ret, "No clock rate\n");
	}

	jenc->icc_cfg = devm_of_icc_get(dev, "config");
	if (IS_ERR(jenc->icc_cfg))
		return dev_err_probe(dev, PTR_ERR(jenc->icc_cfg),
				     "No path to the registers\n");
	jenc->icc_mem = devm_of_icc_get(dev, "memory");
	if (IS_ERR(jenc->icc_mem))
		return dev_err_probe(dev, PTR_ERR(jenc->icc_mem),
				     "No path to the memory\n");
	return 0;
}

static int jenc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct jenc *jenc;
	int ret;

	jenc = devm_kzalloc(dev, sizeof(*jenc), GFP_KERNEL);
	if (!jenc)
		return -ENOMEM;
	jenc->dev = dev;
	platform_set_drvdata(pdev, jenc);
	spin_lock_init(&jenc->lock);
	init_completion(&jenc->reset_done);
	INIT_DELAYED_WORK(&jenc->watchdog, jenc_watchdog);
	ret = devm_mutex_init(dev, &jenc->mutex);
	if (ret)
		return ret;

	jenc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(jenc->base))
		return PTR_ERR(jenc->base);
	jenc->irq = platform_get_irq(pdev, 0);
	if (jenc->irq < 0)
		return jenc->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	ret = jenc_init_power(jenc);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, jenc->irq, jenc_irq, 0, JENC_NAME, jenc);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, 500);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	ret = jenc_register(jenc);
	if (ret) {
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_disable(dev);
	}
	return ret;
}

static void jenc_remove(struct platform_device *pdev)
{
	struct jenc *jenc = platform_get_drvdata(pdev);

	jenc_unregister(jenc);
	pm_runtime_dont_use_autosuspend(jenc->dev);
	pm_runtime_disable(jenc->dev);
	if (!pm_runtime_status_suspended(jenc->dev))
		jenc_runtime_suspend(jenc->dev);
	cancel_delayed_work_sync(&jenc->watchdog);
}

/* The IOMMU stops to translate when the system goes down */
static void jenc_shutdown(struct platform_device *pdev)
{
	struct jenc *jenc = platform_get_drvdata(pdev);

	v4l2_m2m_suspend(jenc->m2m);
}

static const struct of_device_id jenc_of_match[] = {
	{ .compatible = "qcom,sdm845-jpeg-enc" },
	{ }
};
MODULE_DEVICE_TABLE(of, jenc_of_match);

static struct platform_driver jenc_driver = {
	.probe = jenc_probe,
	.remove = jenc_remove,
	.shutdown = jenc_shutdown,
	.driver = {
		.name = JENC_NAME,
		.of_match_table = jenc_of_match,
		.pm = pm_ptr(&jenc_pm_ops),
	},
};
module_platform_driver(jenc_driver);

MODULE_DESCRIPTION("Qualcomm Titan 170 JPEG encoder");
MODULE_LICENSE("GPL");
