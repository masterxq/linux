/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm Titan 170 IPE - image processing engine */

#ifndef __QCOM_IPE_H__
#define __QCOM_IPE_H__

#include <linux/clk.h>
#include <linux/interconnect.h>
#include <linux/media/v4l2-isp.h>
#include <linux/pm_domain.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <media/media-device.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "bps-params.h"
#include "ipe-hfi.h"
#include "ipe-packet.h"
#include "ipe-params.h"

/* Video nodes */
enum ipe_node_id {
	IPE_NODE_INPUT,
	IPE_NODE_OUTPUT0,
	/* The second size of the IPE, the image for the registration of the BPS */
	IPE_NODE_OUTPUT1,
	IPE_NODE_PARAMS,
	IPE_NUM_NODES
};

struct ipe_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	/* Copy of the parameters that user space can not change */
	struct v4l2_isp_params_buffer *params;
	/* Position in a sequence, for parameters of a context that blends */
	enum ipe170_sequence_position position;
};

struct ipe_node {
	struct ipe_context *ctx;
	enum ipe_node_id id;
	struct video_device vdev;
	struct media_pad pad;
	struct vb2_queue queue;
	/* Serializes the ioctls of the node and its queue */
	struct mutex lock;
	struct v4l2_format format;
	/* Buffers that wait for a job, protected by ipe->lock */
	struct list_head buffers;
	bool streaming;
};

/* Jobs of a context */
#define IPE_NUM_JOBS		3

/* What an engine moves and calculates */
struct ipe_load {
	u64 bytes;
	u64 cycles;
};

struct ipe_job {
	bool busy;
	/* The engine has done the pass before, the next one can start */
	bool waiting;
	/* Runs of the engine for the frame, and the current one */
	unsigned int num_passes;
	unsigned int pass;
	/* Differs for each pass, to find late answers */
	u32 cookie;
	ktime_t start;
	struct ipe_buffer *buffers[IPE_NUM_NODES];

	/* Packet and register programs, readable by the processor */
	void *packet;
	u32 packet_dma;
	/* Images between the stages, for the cores only */
	void *scratch;
	dma_addr_t scratch_dma;
	struct ipe_load load;
	/* It needs the result of the job before */
	bool ordered;
	/* More frames of the context are in the engine or wait */
	bool late;
};

/* Address of an image for the hardware */
static inline u32 job_address(const struct ipe_job *job, enum ipe_node_id id)
{
	return vb2_dma_contig_plane_dma_addr(&job->buffers[id]->vb.vb2_buf, 0);
}

/*
 * A context has got nodes, formats, parameters and references of its own. Those of
 * the IPE share the engine in turns, the live one first. The others only get to
 * have a single frame in the engine, so that a live frame never waits for more than
 * that. Those of the BPS share it as well, and run beside the ones of the IPE.
 *
 * A photo of several exposures goes through all but the live one: the BPS turns
 * each exposure into an image, they are blended, the result goes through the noise
 * reduction of the BPS, and the offline context does the rest.
 */
enum ipe_context_id {
	IPE_CONTEXT_LIVE,
	IPE_CONTEXT_OFFLINE,
	IPE_CONTEXT_BLEND,
	IPE_CONTEXT_BPS,
	IPE_CONTEXT_DENOISE,
	IPE_NUM_CONTEXTS
};

union ipe_config_io {
	struct ipe_fw_config_io ipe;
	struct bps_fw_config_io bps;
};

/* What is different for the frames of the IPE and the BPS */
struct ipe_engine {
	const char *card;
	u32 params_format;
	/* Bytes of all blocks */
	size_t max_params;
	const struct v4l2_isp_params_block_type_info *params;
	unsigned int num_params;

	/* Switch all blocks off */
	void (*reset_params)(struct ipe_context *ctx);
	/* Forget the parameters that only apply to one frame, optional */
	void (*new_frame)(struct ipe_context *ctx);
	void (*store_params)(struct ipe_context *ctx, unsigned int type,
			     const void *block);
	/* Describe the images of a pass for the firmware */
	void (*get_io)(struct ipe_context *ctx, struct ipe_job *job,
		       union ipe_config_io *io);
	void (*get_sizes)(const union ipe_config_io *io, size_t *packet,
			  size_t *programs);
	/* Allocate memory for new images, the firmware needs @scratch bytes */
	int (*alloc)(struct ipe_context *ctx, unsigned int num_jobs,
		     u32 scratch);
	/* Fill in the packet and the load */
	int (*build)(struct ipe_context *ctx, struct ipe_job *job);
};

extern const struct ipe_engine ipe_engine;
extern const struct ipe_engine ipe_blend_engine;
extern const struct ipe_engine bps_engine;
extern const struct ipe_engine bps_denoise_engine;

struct ipe_context {
	struct ipe *ipe;
	enum ipe_context_id id;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_subdev sd;
	struct media_pad pads[IPE_NUM_NODES];
	struct ipe_node nodes[IPE_NUM_NODES];

	/* These are protected by ipe->lock */
	struct ipe_job jobs[IPE_NUM_JOBS];
	unsigned int next_job;
	u32 sequence;
	/* Its frames have made the firmware fail too often, no jobs any more */
	bool broken;
	ktime_t last_failure;

	/* All below is only used by the worker and while it can't run */
	bool configured;
	/* Clock rate that its frames need, and when it has had the last one */
	unsigned long rate;
	ktime_t last_frame;
	u32 handle;
	union ipe_config_io io;
	size_t scratch_size;
	size_t packet_size;
	size_t programs_size;
	union {
		struct ipe_params ipe;
		struct bps_params bps;
	} params;

	/*
	 * Results for the temporal filter of the next frame, or of the exposures
	 * that are blended so far. The last frame has written, or still writes, the
	 * one at last_reference.
	 */
	void *references[2];
	dma_addr_t references_dma[2];
	size_t reference_size;
	unsigned int last_reference;
	bool reference_valid;
};

/* What ipe-record.c gives to user space for debugging, native byte order */
#define IPE_RECORD_MAGIC	'K'

enum ipe_record_type {
	/* Followed by CONFIG_IO, the packet and the programs, as the firmware gets them */
	IPE_RECORD_FRAME,
	IPE_RECORD_DONE,
	/* Followed by a line of the log of the firmware */
	IPE_RECORD_LOG,
};

struct ipe_record_header {
	u32 magic;
	u32 sequence;
	/* Bytes behind this field */
	u32 size;

	u32 type;
	u32 context;
	u32 cookie;
	u32 pass;
	s32 error;
	/* Address of the packet, the programs follow it */
	u32 packet_dma;
	u32 io_size;
	u32 packet_size;
	/* Records since the start that there was no space for */
	u32 lost;
	u64 time;
	/* Of the image in the input */
	u64 timestamp;
};

struct ipe_record;

enum ipe_clock_id {
	/* Both cores of the IPE */
	IPE_CLOCK_IPE,
	IPE_CLOCK_BPS,
	IPE_NUM_CLOCKS,
};

#define IPE_MAX_STEPS		4
/* Frames a second to select the clock and the bandwidth of the BPS for */
#define BPS_FRAME_RATE		30

struct ipe_clock {
	struct clk *clks[2];
	unsigned int num_clks;
	/* Rates from the slowest on, with the performance state of CX they need */
	struct {
		unsigned long rate;
		unsigned int level;
	} steps[IPE_MAX_STEPS];
	unsigned int num_steps;
	unsigned int step;
	/* Since the last late one */
	unsigned int frames_in_time;
};

struct ipe {
	struct device *dev;
	void __iomem *cpas;
	void __iomem *camnoc;
	struct clk_bulk_data *clks;
	int num_clks;
	struct ipe_clock clocks[IPE_NUM_CLOCKS];
	/* Performance state of CX for them */
	unsigned int level;
	struct dev_pm_domain_list *gdscs;
	struct dev_pm_domain_list *opp_domains;
	struct icc_path *icc_mem;
	struct icc_path *icc_cfg;
	bool powered;
	/* The cores may use the bus, the power must stay on */
	bool stuck;

	struct ipe_hfi hfi;

	struct ipe_context contexts[IPE_NUM_CONTEXTS];
	/* Jobs with memory for a packet */
	unsigned int num_packets;

	/* Protects the lists of buffers, the state of the nodes and jobs */
	spinlock_t lock;
	u32 next_cookie;
	bool suspended;
	bool failed;
	/* Can't be used any more */
	bool broken;
	/* Last failure that did not belong to a frame */
	ktime_t last_failure;
	wait_queue_head_t idle;

	/* All below is only used by the worker and while it can't run */
	struct workqueue_struct *wq;
	struct work_struct work;
	struct delayed_work watchdog;
	union ipe_config_io *io_shared;
	u32 io_dma;
	struct ipe_stripe_work *stripe_work;
	/* The firmware has failed when it was told about these formats */
	struct ipe_context *culprit;

	struct ipe_record *record;
};

int ipe_video_init(struct ipe *ipe);
void ipe_video_unregister(struct ipe *ipe);
void ipe_video_cleanup(struct ipe *ipe);
void ipe_video_frame_done(struct ipe *ipe, u32 cookie, int error);
void ipe_video_failed(struct ipe *ipe);
void ipe_video_powered_off(struct ipe *ipe);
void ipe_video_suspend(struct ipe *ipe);
void ipe_video_resume(struct ipe *ipe, bool failed);

int ipe_power_on(struct ipe *ipe);
int ipe_power_off(struct ipe *ipe);
int ipe_restart(struct ipe *ipe);
int ipe_set_idle(struct ipe *ipe, enum ipe_clock_id id);
int ipe_set_rate(struct ipe *ipe, enum ipe_clock_id id, unsigned long needed,
		 bool late);
int ipe_set_bandwidth(struct ipe *ipe, const struct ipe_load *ipe_load,
		      const struct ipe_load *bps_load);

void ipe_frame_free(struct ipe_context *ctx);

void ipe_record_init(struct ipe *ipe);
void ipe_record_cleanup(struct ipe *ipe);
void ipe_record_frame(struct ipe_context *ctx, const struct ipe_job *job);
void ipe_record_done(struct ipe_context *ctx, const struct ipe_job *job, int error);
void ipe_record_log(struct ipe *ipe, const char *text);

#endif
