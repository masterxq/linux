// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-170.c
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module v170
 *
 * Copyright (C) 2020-2021 Linaro Ltd.
 */

#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>

#include "camss.h"
#include "camss-vfe.h"
#include "camss-vfe-17x.h"
#include "camss-vfe-17x-isp.h"
#include "../titan-pyramid.h"

static inline void vfe_reg_set(struct vfe_device *vfe, u32 reg, u32 set_bits)
{
	u32 bits = readl_relaxed(vfe->base + reg);

	writel_relaxed(bits | set_bits, vfe->base + reg);
}

static inline u32 vfe_reg_update_bit(struct vfe_device *vfe,
				     enum vfe_line_id line_id)
{
	if (vfe_line_has_isp(&vfe->line[line_id]))
		return REG_UPDATE_CAMIF;

	return REG_UPDATE_RDI(line_id);
}

static void vfe_global_reset(struct vfe_device *vfe)
{
	u32 reset_bits = GLOBAL_RESET_CMD_CORE		|
			 GLOBAL_RESET_CMD_CAMIF		|
			 GLOBAL_RESET_CMD_BUS		|
			 GLOBAL_RESET_CMD_BUS_BDG	|
			 GLOBAL_RESET_CMD_REGISTER	|
			 GLOBAL_RESET_CMD_TESTGEN	|
			 GLOBAL_RESET_CMD_DSP		|
			 GLOBAL_RESET_CMD_IDLE_CGC	|
			 GLOBAL_RESET_CMD_RDI0		|
			 GLOBAL_RESET_CMD_RDI1		|
			 GLOBAL_RESET_CMD_RDI2		|
			 GLOBAL_RESET_CMD_RDI3;

	writel_relaxed(BIT(31), vfe->base + VFE_IRQ_MASK_0);

	/* Make sure IRQ mask has been written before resetting */
	wmb();

	writel_relaxed(reset_bits, vfe->base + VFE_GLOBAL_RESET_CMD);
}

static bool vfe_wm_is_pix(struct vfe_device *vfe, u8 wm)
{
	return vfe_has_isp(vfe) &&
	       BIT(wm) & (COMP_GRP_0_PIX_MASK | COMP_GRP_1_VIEW_MASK);
}

/* Composite group of the write masters of an image */
static unsigned int vfe_line_comp_group(struct vfe_line *line)
{
	return line->id == VFE_LINE_VIEW ? 1 : 0;
}

struct vfe_wm_image {
	/* Bytes and lines to write */
	u32 width;
	u32 lines;
	u32 stride;
	u32 packer;
};

/* What a write master of an image writes */
static void vfe_pix_wm_image(struct vfe_line *line, u8 wm,
			     struct vfe_wm_image *image)
{
	const struct v4l2_pix_format_mplane *pix =
		&line->video_out.active_fmt.fmt.pix_mp;
	struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED];
	bool is_chroma = wm == VFE_WM_FULL_C || wm == VFE_WM_VIEW_C;

	image->stride = pix->plane_fmt[0].bytesperline;

	if (wm == VFE_WM_DS4 || wm == VFE_WM_DS16) {
		const struct titan_reduced_image *r = &reduced[wm - VFE_WM_DS4];

		titan_pyramid_layout(pix->width, pix->height, image->stride,
				     reduced);
		image->width = ALIGN(r->width * 4, 16);
		image->lines = r->height / 2;
		image->stride = r->stride;
		image->packer = PACKER_FMT_PLAIN_128;
		return;
	}

	image->width = pix->width;
	image->lines = is_chroma ? pix->height / 2 : pix->height;

	switch (pix->pixelformat) {
	case V4L2_PIX_FMT_P010:
	case V4L2_PIX_FMT_QCOM_P010_DS:
		image->width *= 2;
		image->packer = PACKER_FMT_PLAIN_16_10BPP;
		break;
	case V4L2_PIX_FMT_NV21:
		image->packer = is_chroma ? PACKER_FMT_PLAIN_8_SWAP_EVEN_ODD :
					    PACKER_FMT_PLAIN_8_LSB_MSB_10;
		break;
	default:
		image->packer = PACKER_FMT_PLAIN_8_LSB_MSB_10;
	}
}

static void vfe_wm_start(struct vfe_device *vfe, u8 wm, struct vfe_line *line)
{
	u32 val;

	/*
	 * Global VFE bus registers only need programming when the first line on
	 * this VFE starts; avoid touching them while a concurrent PIX/RDI line
	 * is already actively streaming.
	 */
	if (vfe->stream_count <= 1) {
		/* Set Debug Registers */
		val = DEBUG_STATUS_CFG_STATUS0(1) |
		      DEBUG_STATUS_CFG_STATUS0(7);
		writel_relaxed(val, vfe->base + VFE_BUS_WM_DEBUG_STATUS_CFG);

		/* BUS_WM_INPUT_IF_ADDR_SYNC_FRAME_HEADER */
		writel_relaxed(0, vfe->base + VFE_BUS_WM_ADDR_SYNC_FRAME_HEADER);

		/* no clock gating at bus input */
		val = WM_CGC_OVERRIDE_ALL;
		writel_relaxed(val, vfe->base + VFE_BUS_WM_CGC_OVERRIDE);

		writel_relaxed(0x0, vfe->base + VFE_BUS_WM_TEST_BUS_CTRL);

		/* if addr_no_sync has default value then config the addr no sync reg */
		val = WM_ADDR_NO_SYNC_DEFAULT_VAL;
		writel_relaxed(val, vfe->base + VFE_BUS_WM_ADDR_SYNC_NO_SYNC);
	}

	writel_relaxed(0xf, vfe->base + VFE_BUS_WM_BURST_LIMIT(wm));

	if (vfe_line_has_isp(line)) {
		struct vfe_wm_image image;
		unsigned int i;

		/* The interrupt comes when all write masters are done */
		val = 0;
		for (i = 0; i < line->output.wm_num; i++)
			val |= BIT(line->output.wm_idx[i]);
		writel_relaxed(val, vfe->base +
			       VFE_BUS_COMP_GRP_MASK(vfe_line_comp_group(line)));

		writel_relaxed(0, vfe->base + VFE_BUS_WM_HEADER_ADDR(wm));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_HEADER_CFG(wm));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_IMAGE_ADDR_OFFSET(wm));

		vfe_pix_wm_image(line, wm, &image);
		writel_relaxed(image.width,
			       vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
		writel_relaxed(image.lines,
			       vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
		writel_relaxed(image.packer,
			       vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
		writel_relaxed(image.stride, vfe->base + VFE_BUS_WM_STRIDE(wm));

		/* Explicitly disable UBWC for plain linear images */
		writel_relaxed(0, vfe->base + VFE_BUS_WM_UBWC_MODE_CFG_0(wm));

		writel_relaxed(0, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(wm));
		writel_relaxed(1, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(wm));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_FRAMEDROP_PERIOD(wm));
		writel_relaxed(1, vfe->base + VFE_BUS_WM_FRAMEDROP_PATTERN(wm));

		/* The first buffer turns it on */
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(wm));
		line->output.gen2.idle = true;
		line->output.gen2.starting = false;
		return;
	}

	writel_relaxed(0, vfe->base + VFE_BUS_WM_HEADER_ADDR(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_HEADER_CFG(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_IMAGE_ADDR_OFFSET(wm));

	val = WM_BUFFER_DEFAULT_WIDTH;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));

	val = 0;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));

	val = 0;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_PACKER_CFG(wm));

	/* Configure stride for RDIs */
	val = WM_STRIDE_DEFAULT_STRIDE;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_STRIDE(wm));

	writel_relaxed(0, vfe->base + VFE_BUS_WM_UBWC_MODE_CFG_0(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(wm));
	writel_relaxed(1, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_FRAMEDROP_PERIOD(wm));
	writel_relaxed(1, vfe->base + VFE_BUS_WM_FRAMEDROP_PATTERN(wm));

	/* Enable WM */
	val = 1 << WM_CFG_EN |
	      MODE_MIPI_RAW << WM_CFG_MODE;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_wm_stop(struct vfe_device *vfe, u8 wm)
{
	/* Disable WM */
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(wm));

	if (vfe_wm_is_pix(vfe, wm)) {
		struct vfe_line *line = &vfe->line[vfe->wm_output_map[wm]];

		writel_relaxed(0, vfe->base +
			       VFE_BUS_COMP_GRP_MASK(vfe_line_comp_group(line)));
		if (wm == line->output.wm_idx[0])
			vfe170_isp_disable(line);
	}
}

static void vfe_wm_update(struct vfe_device *vfe, u8 wm, u32 addr,
			  struct vfe_line *line)
{
	const struct v4l2_pix_format_mplane *pix =
		&line->video_out.active_fmt.fmt.pix_mp;
	u32 frame_inc = pix->plane_fmt[0].bytesperline * pix->height;

	if (vfe_line_has_isp(line)) {
		struct vfe_output *output = &line->output;
		struct vfe_wm_image image;

		vfe_pix_wm_image(line, wm, &image);
		frame_inc = image.stride * image.lines;

		if (output->gen2.idle) {
			output->gen2.idle = false;
			output->gen2.starting = true;
		}

		/* Enable WM in plain linear mode */
		writel_relaxed((1 << WM_CFG_EN) | (MODE_QCOM_PLAIN << WM_CFG_MODE),
			       vfe->base + VFE_BUS_WM_CFG(wm));
	}

	writel_relaxed(addr, vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm));
	writel_relaxed(frame_inc, vfe->base + VFE_BUS_WM_FRAME_INC(wm));
}

static void vfe_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	vfe->reg_update |= vfe_reg_update_bit(vfe, line_id);

	/* Enforce ordering between previous reg writes and reg update */
	wmb();

	writel_relaxed(vfe->reg_update, vfe->base + VFE_REG_UPDATE_CMD);

	/* Enforce ordering between reg update and subsequent reg writes */
	wmb();
}

static inline void vfe_reg_update_clear(struct vfe_device *vfe,
					enum vfe_line_id line_id)
{
	vfe->reg_update &= ~vfe_reg_update_bit(vfe, line_id);
}

int vfe170_updates_to_wait(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	u32 status = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
	u32 updated = STATUS_0_RDI_REG_UPDATE(line_id);

	if (vfe_line_has_isp(&vfe->line[line_id]))
		updated = STATUS_0_CAMIF_REG_UPDATE;

	return status & updated ? 2 : 1;
}

static void vfe_enable_irq_common(struct vfe_device *vfe)
{
	vfe_reg_set(vfe, VFE_IRQ_MASK_0, ~0u);
	vfe_reg_set(vfe, VFE_IRQ_MASK_1, ~0u);

	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(0));
	/*
	 * With an ISP, WM 3 to WM 8 report frame completion via COMP_GRP_0
	 * and COMP_GRP_1 (STATUS0_COMP_BUF_DONE); mask their individual WM
	 * interrupts in BUS_IRQ_MASK(1) so frames are not completed more than once.
	 */
	writel_relaxed(vfe_has_isp(vfe) ?
		       ~(u32)(COMP_GRP_0_PIX_MASK | COMP_GRP_1_VIEW_MASK) : ~0u,
		       vfe->base + VFE_BUS_IRQ_MASK(1));
	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(2));
}

static void vfe_isr_halt_ack(struct vfe_device *vfe)
{
	complete(&vfe->halt_complete);
}

static void vfe_isr_read(struct vfe_device *vfe, u32 *status0, u32 *status1)
{
	*status0 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
	*status1 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_1);

	writel_relaxed(*status0, vfe->base + VFE_IRQ_CLEAR_0);
	writel_relaxed(*status1, vfe->base + VFE_IRQ_CLEAR_1);

	/* Enforce ordering between IRQ Clear and Global IRQ Clear */
	wmb();
	writel_relaxed(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
}

static void vfe_violation_read(struct vfe_device *vfe)
{
	u32 violation = readl_relaxed(vfe->base + VFE_VIOLATION_STATUS);

	pr_err_ratelimited("VFE%u: violation = 0x%08x\n", vfe->id, violation);
}

static void vfe_bus_error(struct vfe_device *vfe, u32 status)
{
	const struct vfe_output *pix = &vfe->line[VFE_LINE_PIX].output;
	const struct vfe_output *view = &vfe->line[VFE_LINE_VIEW].output;

	dev_err_ratelimited(vfe->camss->dev,
			    "VFE%u: bus error status0=0x%08x, write masters error=%#x overwrite=%#x\n",
			    vfe->id, status,
			    readl_relaxed(vfe->base + VFE_BUS_COMP_ERROR_STATUS),
			    readl_relaxed(vfe->base + VFE_BUS_COMP_OVERWRITE_STATUS));

	if (vfe_has_isp(vfe))
		dev_err_ratelimited(vfe->camss->dev,
				    "VFE%u: frame %u, pix state %d with %d buffers%s, view state %d with %d buffers%s\n",
				    vfe->id, vfe170_isp_sequence(vfe),
				    pix->state, pix->gen2.active_num,
				    pix->gen2.idle ? ", idle" : "",
				    view->state, view->gen2.active_num,
				    view->gen2.idle ? ", idle" : "");
}

/*
 * vfe_isr_return_buffers - Give the complete buffers back
 * @vfe: VFE device
 *
 * This takes the time to invalidate the caches for a whole image, about as
 * long as the blanking of a fast sensor mode. The new buffers have to reach
 * the hardware before the next frame, so do that for all outputs first.
 */
static void vfe_isr_return_buffers(struct vfe_device *vfe)
{
	struct camss_buffer *buf, *next;

	list_for_each_entry_safe(buf, next, &vfe->done_bufs, queue) {
		list_del(&buf->queue);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
	}
}

/*
 * vfe_isr - VFE module interrupt handler
 * @irq: Interrupt line
 * @dev: VFE device
 *
 * Return IRQ_HANDLED on success
 */
static irqreturn_t vfe_isr(int irq, void *dev)
{
	struct vfe_device *vfe = dev;
	u32 status0, status1, vfe_bus_status[VFE_BUS_IRQ_REG_NUM];
	int num_rdi = vfe->res->line_num;
	int i, wm;

	status0 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
	status1 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_1);

	/* With both of them the interrupt is late and the order is unknown */
	if (status0 & (STATUS_0_CAMIF_SOF | STATUS_0_CAMIF_EOF))
		vfe->blanking = !(status0 & STATUS_0_CAMIF_SOF);

	if (vfe_has_isp(vfe))
		vfe170_isp_isr_frame(vfe, status0 & STATUS_0_CAMIF_SOF,
				     status0 & STATUS_0_CAMIF_EOF,
				     status0 & STATUS_0_CAMIF_EPOCH0);

	writel_relaxed(status0, vfe->base + VFE_IRQ_CLEAR_0);
	writel_relaxed(status1, vfe->base + VFE_IRQ_CLEAR_1);

	for (i = 0; i < VFE_BUS_IRQ_REG_NUM; i++) {
		vfe_bus_status[i] = readl_relaxed(vfe->base + VFE_BUS_IRQ_STATUS(i));
		writel_relaxed(vfe_bus_status[i], vfe->base + VFE_BUS_IRQ_CLEAR(i));
	}

	/* Enforce ordering between IRQ reading and interpretation */
	wmb();

	writel_relaxed(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
	writel_relaxed(1, vfe->base + VFE_BUS_IRQ_CLEAR_GLOBAL);

	if (status0 & STATUS_0_RESET_ACK)
		vfe->isr_ops.reset_ack(vfe);

	if (status1 & STATUS_1_VIOLATION)
		vfe_violation_read(vfe);

	if (vfe_bus_status[0] & (STATUS0_COMP_ERROR | STATUS0_COMP_OVERWRITE |
				 STATUS0_OVERFLOW | STATUS0_VIOLATION))
		vfe_bus_error(vfe, vfe_bus_status[0]);

	if (vfe_has_isp(vfe)) {
		num_rdi = VFE_LINE_PIX;

		if (status0 & STATUS_0_CAMIF_REG_UPDATE) {
			vfe->isr_ops.reg_update(vfe, VFE_LINE_PIX);
			vfe->isr_ops.reg_update(vfe, VFE_LINE_VIEW);
		}
	}

	for (i = VFE_LINE_RDI0; i < num_rdi; i++) {
		if (status0 & STATUS_0_RDI_REG_UPDATE(i))
			vfe->isr_ops.reg_update(vfe, i);
		if (status1 & STATUS_1_RDI_SOF(i))
			vfe->isr_ops.sof(vfe, i);
	}

	for (i = 0; i < MSM_VFE_COMPOSITE_IRQ_NUM; i++)
		if (vfe_bus_status[0] & STATUS0_COMP_BUF_DONE(i))
			vfe->isr_ops.comp_done(vfe, i);

	for (wm = 0; wm < VFE_WM_NUM; wm++) {
		if (vfe_wm_is_pix(vfe, wm))
			continue;
		if (vfe_bus_status[1] & STATUS1_WM_CLIENT_BUF_DONE(wm))
			vfe->isr_ops.wm_done(vfe, wm);
	}

	/* A finished frame belongs in front of the start of the next one */
	if (vfe_has_isp(vfe) && vfe_bus_status[1] & STATUS1_WM_STATS)
		vfe170_isp_isr_stats_done(vfe, vfe_bus_status[1]);

	vfe_isr_return_buffers(vfe);

	if (vfe_has_isp(vfe)) {
		if (status0 & STATUS_0_CAMIF_SOF)
			vfe170_isp_isr_sof(vfe);

		if (status0 & STATUS_0_CAMIF_EPOCH0)
			vfe170_isp_isr_epoch(vfe);
	}

	return IRQ_HANDLED;
}

/*
 * vfe_halt - Trigger halt on VFE module and wait to complete
 * @vfe: VFE device
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe_halt(struct vfe_device *vfe)
{
	/* rely on vfe_disable_output() to stop the VFE */
	return 0;
}

/*
 * vfe_enable - Enable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe_enable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	int ret;

	mutex_lock(&vfe->stream_lock);

	if (vfe->failed) {
		mutex_unlock(&vfe->stream_lock);
		return -EIO;
	}

	if (!vfe->stream_count)
		vfe_enable_irq_common(vfe);

	vfe->stream_count++;

	mutex_unlock(&vfe->stream_lock);

	if (vfe_line_has_isp(line)) {
		ret = vfe170_isp_start(line);
		if (ret < 0)
			goto error_isp;
	}

	ret = vfe_get_output_v2(line);
	if (ret < 0)
		goto error_get_output;

	ret = vfe_enable_output_v2(line);
	if (ret < 0)
		goto error_enable_output;

	vfe->was_streaming = 1;

	return 0;

error_enable_output:
	vfe_put_output(line);

error_get_output:
	if (vfe_line_has_isp(line)) {
		bool last = vfe170_isp_is_last(line);
		unsigned long flags;

		spin_lock_irqsave(&vfe->output_lock, flags);
		vfe170_isp_disable(line);
		spin_unlock_irqrestore(&vfe->output_lock, flags);

		if (last) {
			vfe170_isp_drain(vfe, false);
			vfe170_isp_stopped(vfe);
		}
	}

error_isp:
	mutex_lock(&vfe->stream_lock);

	vfe->stream_count--;

	mutex_unlock(&vfe->stream_lock);

	return ret;
}

/*
 * vfe170_disable - Disable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe170_disable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	unsigned long flags;
	bool last;
	int ret;

	if (!vfe_line_has_isp(line))
		return vfe_disable(line);

	/* The other output keeps the pipeline running */
	last = vfe170_isp_is_last(line);

	/* Without another line there is a reset that clears the bus */
	if (last)
		vfe170_isp_drain(vfe, vfe->stream_count > 1 &&
				      !line->video_out.suspended);
	ret = vfe_disable(line);
	if (last)
		vfe170_isp_stopped(vfe);

	spin_lock_irqsave(&vfe->output_lock, flags);
	/* An output that has been stopped by vfe_abort() is still in use */
	vfe170_isp_remove_output(line);
	/* Number of the first frame after a system sleep */
	line->output.sequence = vfe170_isp_sequence(vfe) + 1;
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	return ret;
}

/*
 * vfe_isr_sof - Look for buffers of a stopping RDI that never complete
 * @vfe: VFE Device
 * @line_id: VFE line of the RDI
 *
 * If the report of a completion got lost there is one buffer too many. After
 * one frame for each buffer, one that was in progress and one that has started
 * before the interrupt was handled, the hardware has none left.
 */
static void vfe_isr_sof(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	struct vfe_line *line = &vfe->line[line_id];
	struct vfe_output *output = &line->output;
	unsigned long flags;

	spin_lock_irqsave(&vfe->output_lock, flags);
	if (output->state == VFE_OUTPUT_STOPPING && output->gen2.active_num &&
	    ++output->gen2.stop_frames >= ARRAY_SIZE(output->buf) + 2)
		vfe_take_back_buffers(line);
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

/*
 * vfe_isr_reg_update - Process reg update interrupt
 * @vfe: VFE Device
 * @line_id: VFE line
 */
static void vfe_isr_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	struct camss_buffer *ready_buf = NULL;
	struct vfe_output *output;
	unsigned long flags;

	spin_lock_irqsave(&vfe->output_lock, flags);
	vfe->res->hw_ops->reg_update_clear(vfe, line_id);

	output = &vfe->line[line_id].output;
	output->gen2.starting = false;

	if (output->last_buffer && !--output->gen2.hold_updates) {
		ready_buf = output->last_buffer;
		output->last_buffer = NULL;
	}

	if (output->wait_reg_update && !--output->wait_reg_update)
		complete(&output->reg_update);

	if (output->last_buffer || output->wait_reg_update)
		vfe->res->hw_ops->reg_update(vfe, line_id);

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	if (ready_buf)
		list_add_tail(&ready_buf->queue, &vfe->done_bufs);
}

/*
 * vfe_hold_last_buffer - Keep the last buffer of a line until it is safe
 * @line: VFE line
 * @buf: Buffer that has been filled
 *
 * There is no other buffer, the write masters have to be turned off. That
 * applies from the next frame on. If this frame may have started already, the
 * write masters are still on, so keep the buffer until the one after it.
 *
 * Return a buffer that is not in use any more: this one, or one that has been
 * held before
 */
static struct camss_buffer *vfe_hold_last_buffer(struct vfe_line *line,
						 struct camss_buffer *buf)
{
	struct vfe_device *vfe = to_vfe(line);
	struct vfe_output *output = &line->output;
	struct camss_buffer *old = output->last_buffer;
	unsigned int i;

	if (output->state == VFE_OUTPUT_STOPPING) {
		vfe_stop_output(line);
		output->gen2.hold_updates = output->wait_reg_update;
	} else {
		for (i = 0; i < output->wm_num; i++)
			writel_relaxed(0, vfe->base +
				       VFE_BUS_WM_CFG(output->wm_idx[i]));
		output->gen2.idle = true;
		vfe_reg_update(vfe, line->id);
		output->gen2.hold_updates = vfe170_updates_to_wait(vfe, line->id);
	}

	/* Turned off before the start of the next frame, nobody writes any more */
	if (!old && vfe->blanking &&
	    !(readl_relaxed(vfe->base + VFE_IRQ_STATUS_0) & STATUS_0_CAMIF_SOF))
		return buf;

	output->last_buffer = buf;

	return old;
}

/*
 * vfe_isr_wm_done - Process write master done interrupt
 * @vfe: VFE Device
 * @wm: Write master id
 */
static void vfe_isr_wm_done(struct vfe_device *vfe, u8 wm)
{
	struct vfe_line *line;
	struct camss_buffer *ready_buf;
	struct vfe_output *output;
	unsigned long flags;
	unsigned int w;
	u32 index;
	u64 ts = ktime_get_ns();

	spin_lock_irqsave(&vfe->output_lock, flags);

	if (vfe->wm_output_map[wm] == VFE_LINE_NONE) {
		dev_err_ratelimited(vfe->camss->dev,
				    "Received wm done for unmapped index\n");
		goto out_unlock;
	}
	line = &vfe->line[vfe->wm_output_map[wm]];
	output = &line->output;

	ready_buf = output->buf[0];
	if (!ready_buf || output->gen2.starting) {
		dev_err_ratelimited(vfe->camss->dev,
				    "Missing ready buf %d!\n", output->state);
		goto out_unlock;
	}

	ready_buf->vb.vb2_buf.timestamp = ts;
	if (vfe_line_has_isp(line))
		ready_buf->vb.sequence = vfe170_isp_sequence(vfe);
	else
		ready_buf->vb.sequence = output->sequence++;

	index = 0;
	output->buf[0] = output->buf[1];
	output->buf[1] = NULL;
	if (output->buf[0])
		index = 1;

	if (vfe_line_has_isp(line)) {
		vfe170_isp_buffer_done(line);

		if (output->gen2.resync) {
			/* It may be of a different frame, fill it again */
			vfe_buf_add_pending(output, ready_buf);
			if (!--output->gen2.active_num)
				vfe_take_back_buffers(line);
			goto out_unlock;
		}
	}

	if (output->state == VFE_OUTPUT_ON) {
		/* With another one left, the next frame does it */
		if (!index || !vfe_line_has_isp(line) ||
		    vfe170_isp_can_update(vfe))
			output->buf[index] = vfe_buf_get_pending(output);

		if (output->buf[index]) {
			if (vfe_line_has_isp(line))
				vfe170_isp_buffer_queued(line, index);
			for (w = 0; w < output->wm_num; w++)
				vfe_wm_update(vfe, output->wm_idx[w],
					      output->buf[index]->addr[w], line);
			vfe_reg_update(vfe, line->id);
		} else {
			output->gen2.active_num--;
		}
	} else {
		if (output->gen2.active_num)
			output->gen2.active_num--;
		if (output->state == VFE_OUTPUT_STOPPING &&
		    !output->gen2.active_num && !vfe_line_has_isp(line))
			vfe_stop_output(line);
	}

	if (vfe_line_has_isp(line) && !output->gen2.active_num &&
	    (output->state == VFE_OUTPUT_ON ||
	     output->state == VFE_OUTPUT_STOPPING))
		ready_buf = vfe_hold_last_buffer(line, ready_buf);

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	if (ready_buf)
		list_add_tail(&ready_buf->queue, &vfe->done_bufs);

	return;

out_unlock:
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

/*
 * vfe170_isr_comp_done - Process composite image done interrupt
 * @vfe: VFE Device
 * @comp: Composite image id
 */
static void vfe170_isr_comp_done(struct vfe_device *vfe, u8 comp)
{
	static const u8 wm[] = { VFE_WM_FULL_Y, VFE_WM_VIEW_Y };

	if (comp < ARRAY_SIZE(wm) && vfe->wm_output_map[wm[comp]] != VFE_LINE_NONE)
		vfe_isr_wm_done(vfe, wm[comp]);
}

static const struct vfe_isr_ops vfe_isr_ops_170 = {
	.reset_ack = vfe_isr_reset_ack,
	.halt_ack = vfe_isr_halt_ack,
	.reg_update = vfe_isr_reg_update,
	.sof = vfe_isr_sof,
	.comp_done = vfe170_isr_comp_done,
	.wm_done = vfe_isr_wm_done,
};

static const struct camss_video_ops vfe_video_ops_170 = {
	.queue_buffer = vfe_queue_buffer_v2,
	.flush_buffers = vfe_flush_buffers,
	.requeue_buffers = vfe_requeue_buffers,
};

static void vfe_subdev_init(struct device *dev, struct vfe_device *vfe)
{
	vfe->isr_ops = vfe_isr_ops_170;
	vfe->video_ops = vfe_video_ops_170;
	INIT_LIST_HEAD(&vfe->done_bufs);
}

const struct vfe_hw_ops vfe_ops_170 = {
	.drains = true,
	.global_reset = vfe_global_reset,
	.hw_version = vfe_hw_version,
	.isr_read = vfe_isr_read,
	.isr = vfe_isr,
	.pm_domain_off = vfe_pm_domain_off,
	.pm_domain_on = vfe_pm_domain_on,
	.reg_update_clear = vfe_reg_update_clear,
	.reg_update = vfe_reg_update,
	.subdev_init = vfe_subdev_init,
	.vfe_disable = vfe170_disable,
	.vfe_enable = vfe_enable,
	.vfe_halt = vfe_halt,
	.violation_read = vfe_violation_read,
	.vfe_wm_start = vfe_wm_start,
	.vfe_wm_stop = vfe_wm_stop,
	.vfe_wm_update = vfe_wm_update,
};
