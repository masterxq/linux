/* SPDX-License-Identifier: GPL-2.0 */
/*
 * camss-vfe.h
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module
 *
 * Copyright (c) 2013-2015, The Linux Foundation. All rights reserved.
 * Copyright (C) 2015-2018 Linaro Ltd.
 */
#ifndef QC_MSM_CAMSS_VFE_H
#define QC_MSM_CAMSS_VFE_H

#include <linux/clk.h>
#include <linux/spinlock_types.h>
#include <media/media-entity.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#include "camss-video.h"
#include "camss-vfe-gen1.h"

#define MSM_VFE_PAD_SINK 0
#define MSM_VFE_PAD_SRC 1
#define MSM_VFE_PADS_NUM 2
/* Additional pads of a PIX line with an ISP */
#define MSM_VFE_PAD_PARAMS 2
#define MSM_VFE_PAD_STATS 3
#define MSM_VFE_ISP_PADS_NUM 4

#define MSM_VFE_IMAGE_MASTERS_NUM 7

/* Write masters of the full size YUV output of the VFE 170 PIX path */
#define VFE_WM_FULL_Y 3
#define VFE_WM_FULL_C 4
/* The same reduced to 1/4 and 1/16 */
#define VFE_WM_DS4 5
#define VFE_WM_DS16 6
/* Second output of the image with a scaler of its own */
#define VFE_WM_VIEW_Y 7
#define VFE_WM_VIEW_C 8
/* Write masters that belong to a line */
#define VFE_WM_NUM 9
#define VFE_WM_STATS_HDR_BE 11
#define VFE_WM_STATS_HDR_BHIST 12
#define VFE_WM_STATS_TINTLESS_BG 13
#define VFE_WM_STATS_BF 14
#define VFE_WM_STATS_AWB_BG 15
#define VFE_WM_STATS_BHIST 16
#define VFE_WM_STATS_RS 17

#define MSM_VFE_COMPOSITE_IRQ_NUM 4

/* VFE halt timeout */
#define VFE_HALT_TIMEOUT_MS 100
/* Time for the queued frames of a line to complete */
#define VFE_DRAIN_TIMEOUT_MS 500
#define VFE_DRAIN_TIMEOUT_MAX_MS 5000
/* Frame drop value. VAL + UPDATES - 1 should not exceed 31 */
#define VFE_FRAME_DROP_VAL 30

#define vfe_line_array(ptr_line)	\
	((const struct vfe_line (*)[]) &(ptr_line)[-(ptr_line)->id])

#define to_vfe(ptr_line)	\
	container_of(vfe_line_array(ptr_line), struct vfe_device, line)

enum vfe_output_state {
	VFE_OUTPUT_OFF,
	VFE_OUTPUT_RESERVED,
	VFE_OUTPUT_SINGLE,
	VFE_OUTPUT_CONTINUOUS,
	VFE_OUTPUT_IDLE,
	VFE_OUTPUT_STOPPING,
	VFE_OUTPUT_ON,
};

enum vfe_line_id {
	VFE_LINE_NONE = -1,
	VFE_LINE_RDI0 = 0,
	VFE_LINE_RDI1 = 1,
	VFE_LINE_RDI2 = 2,
	VFE_LINE_PIX = 3,
	VFE_LINE_VIEW = 4, /* second output of the PIX interface */
	VFE_LINE_NUM_MAX = 5
};

struct vfe_output {
	u8 wm_num;
	u8 wm_idx[4];

	struct camss_buffer *buf[2];
	struct camss_buffer *last_buffer;
	struct list_head pending_bufs;

	unsigned int drop_update_idx;

	union {
		struct {
			int active_buf;
			int wait_sof;
		} gen1;
		struct {
			int active_num;
			/* Without buffers the write masters are off */
			bool idle;
			/* On again, but not taken over yet */
			bool starting;
			/* Register updates until last_buffer is given back */
			int hold_updates;
			/* A completion is missing, wait for the hardware */
			bool resync;
			/* Frames since the output is about to stop */
			unsigned int stop_frames;
		} gen2;
	};
	enum vfe_output_state state;
	unsigned int sequence;

	int wait_reg_update;
	struct completion sof;
	struct completion reg_update;
};

struct vfe_line {
	enum vfe_line_id id;
	struct v4l2_subdev subdev;
	struct media_pad pads[MSM_VFE_ISP_PADS_NUM];
	struct v4l2_mbus_framefmt fmt[MSM_VFE_ISP_PADS_NUM];
	struct v4l2_rect compose;
	struct v4l2_rect crop;
	struct camss_video video_out;
	struct vfe_output output;
	const struct camss_format_info *formats;
	unsigned int nformats;
};

struct vfe_device;
struct vfe170_isp;

struct vfe_hw_ops {
	/* A line can stop while others go on, see vfe_disable_output() */
	bool drains;
	void (*enable_irq)(struct vfe_device *vfe);
	void (*global_reset)(struct vfe_device *vfe);
	u32 (*hw_version)(struct vfe_device *vfe);
	irqreturn_t (*isr)(int irq, void *dev);
	void (*isr_read)(struct vfe_device *vfe, u32 *value0, u32 *value1);
	void (*pm_domain_off)(struct vfe_device *vfe);
	int (*pm_domain_on)(struct vfe_device *vfe);
	void (*reg_update)(struct vfe_device *vfe, enum vfe_line_id line_id);
	void (*reg_update_clear)(struct vfe_device *vfe,
				 enum vfe_line_id line_id);
	void (*subdev_init)(struct device *dev, struct vfe_device *vfe);
	int (*vfe_disable)(struct vfe_line *line);
	int (*vfe_enable)(struct vfe_line *line);
	int (*vfe_halt)(struct vfe_device *vfe);
	void (*violation_read)(struct vfe_device *vfe);
	void (*vfe_wm_start)(struct vfe_device *vfe, u8 wm,
			     struct vfe_line *line);
	void (*vfe_wm_stop)(struct vfe_device *vfe, u8 wm);
	void (*vfe_buf_done)(struct vfe_device *vfe, int port_id);
	void (*vfe_wm_update)(struct vfe_device *vfe, u8 wm, u32 addr,
			      struct vfe_line *line);
};

struct vfe_isr_ops {
	void (*reset_ack)(struct vfe_device *vfe);
	void (*halt_ack)(struct vfe_device *vfe);
	void (*reg_update)(struct vfe_device *vfe, enum vfe_line_id line_id);
	void (*sof)(struct vfe_device *vfe, enum vfe_line_id line_id);
	void (*comp_done)(struct vfe_device *vfe, u8 comp);
	void (*wm_done)(struct vfe_device *vfe, u8 wm);
};

struct vfe_subdev_resources {
	bool is_lite;
	/* The image processing pipeline is supported */
	bool has_isp;
	u8 line_num;
	/* Interconnect path of the write masters, 0 if there is a fixed vote */
	u8 icc_path;
	bool has_pd;
	char *pd_name;
	bool has_vbif;
	char *vbif_name;
	const struct vfe_hw_ops *hw_ops;
	const struct camss_formats *formats_rdi;
	const struct camss_formats *formats_pix;
	const struct camss_formats *formats_view;
};

struct vfe_device {
	struct camss *camss;
	u8 id;
	void __iomem *base;
	void __iomem *vbif_base;
	u32 irq;
	char irq_name[30];
	struct camss_clock *clock;
	int nclocks;
	struct completion reset_complete;
	struct completion halt_complete;
	struct mutex power_lock;
	int power_count;
	struct mutex stream_lock;
	int stream_count;
	bool failed; /* no start before a reset without active streams */
	bool blanking; /* between two frames of the PIX interface, set by the ISR */
	spinlock_t output_lock;
	enum vfe_line_id wm_output_map[VFE_WM_NUM];
	struct list_head done_bufs; /* complete, used by the ISR only */
	struct vfe_line line[VFE_LINE_NUM_MAX];
	u32 reg_update;
	u8 was_streaming;
	struct vfe170_isp *isp;
	const struct vfe_subdev_resources *res;
	const struct vfe_hw_ops_gen1 *ops_gen1;
	struct vfe_isr_ops isr_ops;
	struct camss_video_ops video_ops;
	struct device *genpd;
	struct device_link *genpd_link;
};

struct camss_subdev_resources;

int msm_vfe_subdev_init(struct camss *camss, struct vfe_device *vfe,
			const struct camss_subdev_resources *res, u8 id);

void msm_vfe_genpd_cleanup(struct vfe_device *vfe);

int msm_vfe_register_entities(struct vfe_device *vfe,
			      struct v4l2_device *v4l2_dev);

void msm_vfe_unregister_entities(struct vfe_device *vfe);

/*
 * vfe_buf_add_pending - Add output buffer to list of pending
 * @output: VFE output
 * @buffer: Video buffer
 */
void vfe_buf_add_pending(struct vfe_output *output, struct camss_buffer *buffer);

struct camss_buffer *vfe_buf_get_pending(struct vfe_output *output);

int vfe_flush_buffers(struct camss_video *vid, enum vb2_buffer_state state);

/*
 * vfe_requeue_buffers - Take back the buffers of a stopped stream
 * @vid: Video device structure
 *
 * The buffers given to the hardware are the first ones of the next start, which
 * continues with the number of the next frame.
 */
void vfe_requeue_buffers(struct camss_video *vid);

/*
 * vfe_isr_comp_done - Process composite image done interrupt
 * @vfe: VFE Device
 * @comp: Composite image id
 */
void vfe_isr_comp_done(struct vfe_device *vfe, u8 comp);

void vfe_isr_reset_ack(struct vfe_device *vfe);
int vfe_put_output(struct vfe_line *line);
int vfe_release_wm(struct vfe_device *vfe, u8 wm);
int vfe_reserve_wm(struct vfe_device *vfe, enum vfe_line_id line_id);

/*
 * vfe_reset - Trigger reset on VFE module and wait to complete
 * @vfe: VFE device
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_reset(struct vfe_device *vfe);

/*
 * msm_vfe_drains - Check for a VFE whose lines can stop one by one
 * @video: Video node of the VFE
 */
bool msm_vfe_drains(struct camss_video *video);

/*
 * vfe_drain_timeout - Time to wait for the hardware to fill its buffers
 * @line: VFE line
 *
 * Return the time in milliseconds
 */
unsigned int vfe_drain_timeout(struct vfe_line *line);

/*
 * msm_vfe_video_bandwidth - Get the data rate of a video node
 * @video: Video node
 * @rate: Highest rate in kilobytes per second, 0 when it is not known
 *
 * Return the index of the interconnect path, 0 if there is a fixed vote
 */
unsigned int msm_vfe_video_bandwidth(struct camss_video *video, u64 *rate);

/*
 * vfe_abort - Reset a VFE that does not give its buffers back
 * @vfe: VFE device
 *
 * After the reset no memory is written any more. All streams of the VFE end with
 * an error and have to be stopped before the next start. A VFE that does not
 * answer the reset has to be powered down as well, until then only the IOMMU
 * keeps it from writing to freed buffers.
 */
void vfe_abort(struct vfe_device *vfe);

/*
 * vfe_disable - Disable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_disable(struct vfe_line *line);

void vfe_stop_output(struct vfe_line *line);
void vfe_take_back_buffers(struct vfe_line *line);

/*
 * vfe_fill_output - Give pending buffers to the hardware
 * @line: VFE line
 *
 * Called with the output lock held.
 */
void vfe_fill_output(struct vfe_line *line);

/*
 * vfe170_updates_to_wait - Register updates until one is known to be over
 * @vfe: VFE device
 * @line_id: VFE line of a register update that has just been requested
 *
 * An interrupt that has not been handled yet may belong to an earlier one.
 *
 * Return the number of register update interrupts to wait for
 */
int vfe170_updates_to_wait(struct vfe_device *vfe, enum vfe_line_id line_id);

/*
 * vfe_pm_domain_off - Disable power domains specific to this VFE.
 * @vfe: VFE Device
 */
void vfe_pm_domain_off(struct vfe_device *vfe);

/*
 * vfe_pm_domain_on - Enable power domains specific to this VFE.
 * @vfe: VFE Device
 */
int vfe_pm_domain_on(struct vfe_device *vfe);

extern const struct camss_formats vfe_formats_rdi_8x16;
extern const struct camss_formats vfe_formats_pix_8x16;
extern const struct camss_formats vfe_formats_rdi_8x96;
extern const struct camss_formats vfe_formats_pix_8x96;
extern const struct camss_formats vfe_formats_rdi_845;
extern const struct camss_formats vfe_formats_pix_845;
extern const struct camss_formats vfe_formats_pix_170;
extern const struct camss_formats vfe_formats_view_170;

extern const struct vfe_hw_ops vfe_ops_4_1;
extern const struct vfe_hw_ops vfe_ops_4_7;
extern const struct vfe_hw_ops vfe_ops_4_8;
extern const struct vfe_hw_ops vfe_ops_170;
extern const struct vfe_hw_ops vfe_ops_340;
extern const struct vfe_hw_ops vfe_ops_480;
extern const struct vfe_hw_ops vfe_ops_680;
extern const struct vfe_hw_ops vfe_ops_gen3;

int vfe_get(struct vfe_device *vfe);
void vfe_put(struct vfe_device *vfe);

/*
 * vfe_is_lite - Return if VFE is VFE lite.
 * @vfe: VFE Device
 *
 * Some VFE lites have a different register layout.
 *
 * Return whether VFE is VFE lite
 */
bool vfe_is_lite(struct vfe_device *vfe);

static inline bool vfe_line_is_pix(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);

	return line->id >= VFE_LINE_PIX && !vfe->res->is_lite;
}

/*
 * vfe_has_isp - Check for a VFE whose image processing pipeline is supported
 * @vfe: VFE device
 */
bool vfe_has_isp(struct vfe_device *vfe);

static inline bool vfe_line_has_isp(struct vfe_line *line)
{
	return line->id >= VFE_LINE_PIX && vfe_has_isp(to_vfe(line));
}

/*
 * msm_vfe_same_input - Check for two outputs of the same image
 * @a: Media entity
 * @b: Media entity
 */
bool msm_vfe_same_input(struct media_entity *a, struct media_entity *b);

/*
 * vfe_hw_version - Process write master done interrupt
 * @vfe: VFE Device
 *
 * Return vfe hw version
 */
u32 vfe_hw_version(struct vfe_device *vfe);
/*
 * vfe_enable - Enable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_enable_v2(struct vfe_line *line);

/*
 * vfe_buf_done - Process write master done interrupt
 * @vfe: VFE Device
 * @wm: Write master id
 */
void vfe_buf_done(struct vfe_device *vfe, int wm);

/*
 * vfe_get_output_v2 - Get vfe output line
 * line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_get_output_v2(struct vfe_line *line);

/*
 * vfe_enable_output_v2 - Enable vfe output line
 * line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_enable_output_v2(struct vfe_line *line);

/*
 * vfe_queue_buffer_v2 - Add empty buffer
 * @vid: Video device structure
 * @buf: Buffer to be enqueued
 *
 * Add an empty buffer - depending on the current number of buffers it will be
 * put in pending buffer queue or directly given to the hardware to be filled.
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_queue_buffer_v2(struct camss_video *vid,
			struct camss_buffer *buf);

#endif /* QC_MSM_CAMSS_VFE_H */
