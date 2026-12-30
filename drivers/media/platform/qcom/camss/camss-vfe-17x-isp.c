// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-17x-isp.c
 *
 * Qualcomm MSM Camera Subsystem - image processing pipeline of VFE v170
 *
 * The PIX line turns Bayer frames into YUV. The values for the processing
 * blocks come from userspace in parameter buffers, one per frame at most, and
 * the statistics needed to calculate them go back in statistics buffers.
 *
 * All registers of the pipeline are shadowed: what is written while a frame is
 * processed gets active with the start of the next one after a register update
 * was requested. The LUTs exist twice and the unused one is written.
 */

#include <linux/bitfield.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/media/qcom/vfe170-config.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <media/media-entity.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-isp.h>
#include <media/videobuf2-dma-sg.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#include "camss.h"
#include "camss-vfe.h"
#include "camss-vfe-17x.h"
#include "camss-vfe-17x-isp.h"
#include "../titan-lsc.h"
#include "../titan-pyramid.h"

/* Statistics buffers handed to the hardware in advance */
#define ISP_STATS_ACTIVE		2

/* Time for the statistics of the last frames to complete */

#define ISP_PARAMS_SIZE			v4l2_isp_buffer_size(VFE170_PARAMS_MAX_SIZE)
#define ISP_STATS_SIZE			v4l2_isp_buffer_size(VFE170_STATS_MAX_SIZE)

#define LIN_LUT_LEN			(VFE170_LIN_SEGMENTS * VFE170_NUM_CH)
#define LSC_LUT_LEN			(VFE170_LSC_ROWS * VFE170_LSC_COLUMNS)
/* Line in which the registers written before are in use for sure */
#define ISP_EPOCH_LINE			20

#define GAMMA_LUT_LEN			(VFE170_GAMMA_POINTS - 1)

/* Border the focus filters leave out */
#define ISP_FOCUS_BORDER_X		64
#define ISP_FOCUS_BORDER_Y		32

/* The hardware lists colours as G, B, R */
static const u8 isp_color_order[3] = { 1, 2, 0 };

enum isp_lut {
	ISP_LUT_LINEARIZATION,
	ISP_LUT_NOISE_CURVE,
	ISP_LUT_LENS_SHADING,
	ISP_LUT_TONE_MAPPING,
	ISP_LUT_GAMMA,
	ISP_LUT_FOCUS_ROI,
	ISP_NUM_LUTS
};

#define ISP_NUM_BLOCKS			(VFE170_PARAMS_ROW_STATS + 1)

/* The registers set by the parameters are all below this offset */
#define ISP_NUM_REGS			(0x1000 / 4)

/* Content of a block in the hardware */
enum isp_block_state {
	ISP_BLOCK_UNKNOWN,
	ISP_BLOCK_DEFAULT,
	ISP_BLOCK_PARAMS,
};

/* Setup of the statistics as reported along with them */
struct isp_stats_setup {
	struct vfe170_grid grid[2];
	u16 ae_flags;
	struct vfe170_hist_config hist;
	u32 num_focus;
	struct vfe170_grid shading;
	struct vfe170_color_hist_config color_hist;
	struct vfe170_row_config row;
};

struct isp_params_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head queue;
	struct v4l2_isp_params_buffer *config;
};

struct isp_stats_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head queue;
	dma_addr_t addr;
	void *vaddr;
	/* Write masters that have completed */
	u32 done;
	/* Number of the frame it is going to be filled with, or one more */
	u32 frame;
	struct isp_stats_setup setup;
};

struct isp_node {
	struct vfe170_isp *isp;
	struct video_device vdev;
	struct vb2_queue queue;
	struct media_pad pad;
	/* Serializes the ioctls and the queue */
	struct mutex lock;
	struct list_head pending;
	u32 format;
	u32 size;
};

struct vfe170_isp {
	struct vfe_device *vfe;
	struct vfe_line *line;
	struct isp_node params;
	struct isp_node stats;

	/*
	 * The parameters are written by a thread of its own, it takes too long
	 * for the interrupt.
	 */
	struct kthread_worker *worker;
	struct kthread_work params_work;

	/* Held while parameters are written, protects the state up to the next comment */
	struct mutex apply_lock;
	u32 lens_en;
	u32 color_en;
	u8 bank[ISP_NUM_LUTS];
	u32 phase_map[VFE170_PHASE_MAP_SIZE];
	bool phase_map_valid;
	/* Values of the registers and those of them still to be written */
	u32 reg[ISP_NUM_REGS];
	DECLARE_BITMAP(reg_valid, ISP_NUM_REGS);
	DECLARE_BITMAP(reg_dirty, ISP_NUM_REGS);
	/* Last parameters of each block */
	enum isp_block_state block_state[ISP_NUM_BLOCKS];
	void *block_params[ISP_NUM_BLOCKS];
	struct isp_stats_setup new_setup;

	/* All below is protected by the output lock of the VFE */
	/* Lines that are running, the first one sets up the input */
	unsigned long outputs;
	struct v4l2_mbus_framefmt input;
	u32 zoom_en;
	bool streaming;
	u32 sequence;
	/* Frames that have started, but are not in the number yet */
	u32 starts;
	/* Parameters being written, and whether only the registers are missing */
	struct isp_params_buffer *params_buf;
	bool params_ready;
	/* The last parameters are in use, the other banks of the LUTs are free */
	bool bank_free;
	/* Set by the interrupt handler without the lock */
	bool frame_over;

	/* Only used by the interrupt handler */
	/* The frame of the epoch being handled has ended already */
	bool frame_ended;
	ktime_t epoch_time;
	s64 epoch_to_eof;
	/* The start of the current frame has been seen */
	bool frame_started;
	/* Time stamp of the last start */
	u32 frame_start;
	bool frame_start_valid;

	struct isp_stats_buffer *active[ISP_STATS_ACTIVE];
	/* A completion is missing, wait until the hardware has no buffer left */
	bool resync;
	bool stopping;
	struct completion drained;
	struct isp_stats_setup setup;
	struct isp_stats_setup next_setup;
};

/* -----------------------------------------------------------------------------
 * Hardware access
 */

static void isp_write(struct vfe170_isp *isp, u32 reg, u32 val)
{
	writel_relaxed(val, isp->vfe->base + reg);
}

/* Set a register that takes effect with the register update */
static void isp_set(struct vfe170_isp *isp, u32 reg, u32 val)
{
	unsigned int i = reg / 4;

	if (test_bit(i, isp->reg_valid) && isp->reg[i] == val)
		return;

	isp->reg[i] = val;
	__set_bit(i, isp->reg_valid);
	__set_bit(i, isp->reg_dirty);
}

/* Write the registers that have changed */
static void isp_write_changed(struct vfe170_isp *isp)
{
	unsigned int i;

	for_each_set_bit(i, isp->reg_dirty, ISP_NUM_REGS)
		isp_write(isp, i * 4, isp->reg[i]);
	bitmap_zero(isp->reg_dirty, ISP_NUM_REGS);
}

/*
 * The LUTs are written through one window. Accesses to the same device stay in
 * order without barriers, the one of the register update is enough.
 */
static void isp_dmi_start(struct vfe170_isp *isp, u8 lut)
{
	isp_write(isp, VFE_DMI_CFG, VFE_DMI_CFG_AUTO_INC | lut);
	isp_write(isp, VFE_DMI_ADDR, 0);
}

static void isp_dmi_write(struct vfe170_isp *isp, u32 val)
{
	isp_write(isp, VFE_DMI_DATA_LO, val);
}

/* The low word completes an entry */
static void isp_dmi_write64(struct vfe170_isp *isp, u64 val)
{
	isp_write(isp, VFE_DMI_DATA_HI, upper_32_bits(val));
	isp_write(isp, VFE_DMI_DATA_LO, lower_32_bits(val));
}

static void isp_dmi_end(struct vfe170_isp *isp)
{
	isp_write(isp, VFE_DMI_CFG, 0);
}

/* Switch to the unused bank of a LUT, to be written next */
static u8 isp_next_bank(struct vfe170_isp *isp, enum isp_lut lut)
{
	isp->bank[lut] ^= 1;

	return isp->bank[lut];
}

static const struct v4l2_mbus_framefmt *isp_input(struct vfe170_isp *isp)
{
	return isp->outputs ? &isp->input : &isp->line->fmt[MSM_VFE_PAD_SINK];
}

/* One of the running lines, to find the sensor */
static struct vfe_line *isp_running_line(struct vfe170_isp *isp)
{
	unsigned long outputs = READ_ONCE(isp->outputs);

	return outputs ? &isp->vfe->line[__ffs(outputs)] : isp->line;
}

/* -----------------------------------------------------------------------------
 * Processing blocks
 */

static void isp_linearization(struct vfe170_isp *isp, const void *block)
{
	static const u16 regs[VFE170_NUM_CH] = {
		VFE_BLACK_INTERP_R(0), VFE_BLACK_INTERP_GR(0),
		VFE_BLACK_INTERP_GB(0), VFE_BLACK_INTERP_B(0),
	};
	const struct vfe170_params_linearization *cfg = block;
	u8 bank = isp_next_bank(isp, ISP_LUT_LINEARIZATION);
	unsigned int ch, i;

	/* The bank applies to the LUT only, the knee points have no second set */
	for (ch = 0; ch < VFE170_NUM_CH; ch++)
		for (i = 0; i < VFE170_LIN_KNEES; i += 2)
			isp_set(isp, regs[ch] + i * 2,
				  cfg->knee[ch][i] << 16 | cfg->knee[ch][i + 1]);

	isp_dmi_start(isp, DMI_BLACK_LUT(bank));
	for (i = 0; i < VFE170_LIN_SEGMENTS; i++)
		for (ch = 0; ch < VFE170_NUM_CH; ch++)
			isp_dmi_write64(isp, (u64)cfg->slope[ch][i] << 14 |
					cfg->base[ch][i]);
	isp_dmi_end(isp);

	isp_set(isp, VFE_BLACK_CFG, bank);
}

static void isp_black_level(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_black_level *cfg = block;

	isp_set(isp, VFE_BLACK_LEVEL_CFG,
		  FIELD_PREP(BLACK_LEVEL_CFG_OFFSET, cfg->offset) |
		  FIELD_PREP(BLACK_LEVEL_CFG_GAIN, cfg->gain));
}

/* Turn one of the blocks on or off that have no neutral setting */
static void isp_lens_enable(struct vfe170_isp *isp, u32 module, bool enable)
{
	if (enable)
		isp->lens_en |= module;
	else
		isp->lens_en &= ~module;

	isp_set(isp, VFE_MODULE_LENS_EN, isp->lens_en);
}

static void isp_phase_pixels(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_phase_pixels *cfg = block;
	unsigned int i;

	isp_set(isp, VFE_PDPC_CFG, PDPC_CFG_EN |
		  FIELD_PREP(PDPC_CFG_BLACK_LEVEL, cfg->black_level));
	isp_set(isp, VFE_PDPC_EXPOSURE_RATIO, PDPC_EXPOSURE_RATIO_ONE);
	isp_set(isp, VFE_PDPC_LIMIT,
		  FIELD_PREP(PDPC_LIMIT_MAX, cfg->max_ratio) |
		  FIELD_PREP(PDPC_LIMIT_MIN, cfg->min_ratio));
	isp_set(isp, VFE_PDPC_PHASE_OFFSET,
		  cfg->phase_offset[0] << 16 | cfg->phase_offset[1]);
	isp_set(isp, VFE_PDPC_NOISE_OFFSET,
		  cfg->noise_offset[0] << 16 | cfg->noise_offset[1]);
	isp_set(isp, VFE_PDPC_RATIO_R_G, cfg->ratio.r_g);
	isp_set(isp, VFE_PDPC_RATIO_B_G, cfg->ratio.b_g);
	isp_set(isp, VFE_PDPC_RATIO_G_R, cfg->ratio.g_r);
	isp_set(isp, VFE_PDPC_RATIO_G_B, cfg->ratio.g_b);
	isp_set(isp, VFE_PDPC_START, cfg->top << 16 | cfg->left);
	isp_set(isp, VFE_PDPC_END, cfg->bottom << 16 | cfg->right);

	/*
	 * There is only one bank, a write takes effect at once. The map belongs
	 * to the mode of the sensor, leave it alone while it stays the same.
	 */
	if (!isp->phase_map_valid ||
	    memcmp(isp->phase_map, cfg->map, sizeof(cfg->map))) {
		isp_dmi_start(isp, DMI_PDPC_MAP);
		for (i = 0; i < VFE170_PHASE_MAP_SIZE; i++)
			isp_dmi_write(isp, cfg->map[i]);
		isp_dmi_end(isp);

		memcpy(isp->phase_map, cfg->map, sizeof(cfg->map));
		isp->phase_map_valid = true;
	}

	isp_lens_enable(isp, LENS_EN_PDPC, true);
}

static void isp_defect_pixels(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_defect_pixels *cfg = block;

	isp_set(isp, VFE_BPC_CFG, FIELD_PREP(BPC_CFG_FLAGS, cfg->flags) |
		  FIELD_PREP(BPC_CFG_BLACK_LEVEL, cfg->black_level));
	isp_set(isp, VFE_BPC_RATIO_R_G, cfg->ratio.r_g);
	isp_set(isp, VFE_BPC_RATIO_B_G, cfg->ratio.b_g);
	isp_set(isp, VFE_BPC_RATIO_G_R, cfg->ratio.g_r);
	isp_set(isp, VFE_BPC_RATIO_G_B, cfg->ratio.g_b);
	isp_set(isp, VFE_BPC_OFFSET,
		  FIELD_PREP(BPC_OFFSET_CROSS, cfg->cross_offset) |
		  FIELD_PREP(BPC_OFFSET_SAME, cfg->same_offset));
	isp_set(isp, VFE_BPC_LIMIT, FIELD_PREP(BPC_LIMIT_MAX, cfg->max_ratio) |
		  FIELD_PREP(BPC_LIMIT_MIN, cfg->min_ratio) |
		  FIELD_PREP(BPC_LIMIT_THRESHOLD, cfg->threshold));
	isp_set(isp, VFE_BPC_RESERVED, 0);

	isp_lens_enable(isp, LENS_EN_BPC, true);
}

/* Slope between the two strengths, with as many fractional bits as fit */
static u32 isp_noise_strength(const struct vfe170_params_noise_reduction *cfg,
			      unsigned int plane)
{
	int range = cfg->activity_end - cfg->activity_start;
	int diff = cfg->strength_high[plane] - cfg->strength_low[plane];
	unsigned int shift = 10;

	while (shift && abs(diff) << shift > range << 8)
		shift--;

	return FIELD_PREP(ABF_STRENGTH_LOW, cfg->strength_low[plane]) |
	       FIELD_PREP(ABF_STRENGTH_SLOPE,
			  clamp(diff * (1 << shift) / range, -256, 256) &
			  GENMASK(9, 0)) |
	       FIELD_PREP(ABF_STRENGTH_SHIFT, shift);
}

static void isp_noise_reduction(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_noise_reduction *cfg = block;
	u8 bank = isp_next_bank(isp, ISP_LUT_NOISE_CURVE);
	u32 val = ABF_CFG_EN;
	unsigned int i, p;

	isp_dmi_start(isp, DMI_ABF_CURVE(bank));
	for (i = 0; i < VFE170_NOISE_CURVE_POINTS - 1; i++)
		isp_dmi_write(isp, abs(cfg->curve[i + 1] - cfg->curve[i]) << 9 |
			      cfg->curve[i]);
	isp_dmi_end(isp);

	for (i = 0; i < ARRAY_SIZE(cfg->preserve); i++)
		isp_set(isp, VFE_ABF_PRESERVE(i), cfg->preserve[i]);

	/* The same strength in the whole image */
	isp_set(isp, VFE_ABF_RADIAL_CENTER, 0);
	isp_set(isp, VFE_ABF_RADIAL_R2_INIT, 0);
	isp_set(isp, VFE_ABF_RADIAL_R2_SHIFT, 0);
	for (p = 0; p < 2; p++) {
		isp_set(isp, VFE_ABF_RADIAL_ANCHOR(p), 0);
		for (i = 0; i < 4; i++)
			isp_set(isp, VFE_ABF_RADIAL_SEGMENT(p, i),
				  ABF_RADIAL_BASE);
	}

	/* Without the directional smoothing the edge detection is not used */
	isp_set(isp, VFE_ABF_EDGE_0, 0);
	isp_set(isp, VFE_ABF_EDGE_1,
		  FIELD_PREP(ABF_EDGE_1_BLACK_LEVEL, cfg->black_level));
	isp_set(isp, VFE_ABF_ACTIVITY,
		  FIELD_PREP(ABF_ACTIVITY_START, cfg->activity_start) |
		  FIELD_PREP(ABF_ACTIVITY_RANGE,
			     cfg->activity_end - cfg->activity_start));

	for (p = 0; p < 2; p++) {
		isp_set(isp, VFE_ABF_STRENGTH(p), isp_noise_strength(cfg, p));
		val |= field_prep(ABF_CFG_DISTANCE_NEAR(p), cfg->distance[p][0]) |
		       field_prep(ABF_CFG_DISTANCE_MID(p), cfg->distance[p][1]) |
		       field_prep(ABF_CFG_DISTANCE_FAR(p), cfg->distance[p][2]);
	}
	if (cfg->cross_plane)
		val |= ABF_CFG_CROSS_PLANE;
	if (bank)
		val |= ABF_CFG_BANK;
	isp_set(isp, VFE_ABF_CFG, val);

	isp_lens_enable(isp, LENS_EN_ABF, true);
}

static void isp_channel_gain(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_channel_gain *cfg = block;
	const u16 *gain = cfg->gain;
	u32 green, blue_red;

	/* Green is given for the even and the odd lines */
	switch (isp_input(isp)->code) {
	case MEDIA_BUS_FMT_SGBRG8_1X8:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	case MEDIA_BUS_FMT_SGBRG12_1X12:
	case MEDIA_BUS_FMT_SBGGR8_1X8:
	case MEDIA_BUS_FMT_SBGGR10_1X10:
	case MEDIA_BUS_FMT_SBGGR12_1X12:
		green = gain[VFE170_CH_GR] << 16 | gain[VFE170_CH_GB];
		break;
	default:
		green = gain[VFE170_CH_GB] << 16 | gain[VFE170_CH_GR];
		break;
	}
	blue_red = gain[VFE170_CH_R] << 16 | gain[VFE170_CH_B];

	isp_set(isp, VFE_DEMUX_GAIN_0, green);
	isp_set(isp, VFE_DEMUX_GAIN_1, blue_red);
	isp_set(isp, VFE_DEMUX_RIGHT_GAIN_0, green);
	isp_set(isp, VFE_DEMUX_RIGHT_GAIN_1, blue_red);
}

static void isp_lens_shading(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_lens_shading *cfg = block;
	struct titan_lsc_mesh m;
	unsigned int i;
	u32 val;
	u8 bank;

	titan_lsc_mesh_init(isp_input(isp)->width, isp_input(isp)->height, &m);

	bank = isp_next_bank(isp, ISP_LUT_LENS_SHADING);

	isp_dmi_start(isp, DMI_ROLLOFF_GR_R(bank));
	for (i = 0; i < LSC_LUT_LEN; i++)
		isp_dmi_write(isp, cfg->gain[VFE170_CH_GR][0][i] << 13 |
			      cfg->gain[VFE170_CH_R][0][i]);
	isp_dmi_start(isp, DMI_ROLLOFF_GB_B(bank));
	for (i = 0; i < LSC_LUT_LEN; i++)
		isp_dmi_write(isp, cfg->gain[VFE170_CH_GB][0][i] << 13 |
			      cfg->gain[VFE170_CH_B][0][i]);
	isp_dmi_end(isp);

	val = FIELD_PREP(ROLLOFF_CFG_LAST_COLUMN, TITAN_LSC_CELLS_X - 1) |
	      FIELD_PREP(ROLLOFF_CFG_LAST_ROW, TITAN_LSC_CELLS_Y - 1) |
	      FIELD_PREP(ROLLOFF_CFG_BANK, bank);
	isp_set(isp, VFE_ROLLOFF_CFG, val);

	val = FIELD_PREP(ROLLOFF_GRID_0_CELL_W, m.cell_w - 1) |
	      FIELD_PREP(ROLLOFF_GRID_0_CELL_H, m.cell_h - 1);
	isp_set(isp, VFE_ROLLOFF_GRID_CFG_0, val);
	isp_set(isp, VFE_ROLLOFF_RIGHT_GRID_CFG_0, val);

	val = FIELD_PREP(ROLLOFF_GRID_1_SUBDIV, m.subdiv) |
	      FIELD_PREP(ROLLOFF_GRID_1_DELTA_Y, m.delta_y) |
	      FIELD_PREP(ROLLOFF_GRID_1_SUB_H, m.sub_h - 1);
	isp_set(isp, VFE_ROLLOFF_GRID_CFG_1, val);
	isp_set(isp, VFE_ROLLOFF_RIGHT_GRID_CFG_1, val);

	val = FIELD_PREP(ROLLOFF_GRID_2_DELTA_X, m.delta_x) |
	      FIELD_PREP(ROLLOFF_GRID_2_SUB_W, m.sub_w - 1);
	isp_set(isp, VFE_ROLLOFF_GRID_CFG_2, val);
	isp_set(isp, VFE_ROLLOFF_RIGHT_GRID_CFG_2, val);

	val = FIELD_PREP(ROLLOFF_STRIPE_0_COLUMN, m.column) |
	      FIELD_PREP(ROLLOFF_STRIPE_0_ROW, m.row) |
	      FIELD_PREP(ROLLOFF_STRIPE_0_Y_DELTA, m.delta_y * m.y);
	isp_set(isp, VFE_ROLLOFF_STRIPE_CFG_0, val);
	isp_set(isp, VFE_ROLLOFF_RIGHT_STRIPE_CFG_0, val);

	val = FIELD_PREP(ROLLOFF_STRIPE_1_X, m.x) |
	      FIELD_PREP(ROLLOFF_STRIPE_1_Y, m.y) |
	      FIELD_PREP(ROLLOFF_STRIPE_1_SUB_X, m.sub_column) |
	      FIELD_PREP(ROLLOFF_STRIPE_1_SUB_Y, m.sub_row);
	isp_set(isp, VFE_ROLLOFF_STRIPE_CFG_1, val);
	isp_set(isp, VFE_ROLLOFF_RIGHT_STRIPE_CFG_1, val);

	isp_lens_enable(isp, LENS_EN_ROLLOFF, true);
}

static void isp_white_balance(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_white_balance *cfg = block;

	isp_set(isp, VFE_WB_GAIN_0, cfg->gain[isp_color_order[1]] << 16 |
		  cfg->gain[isp_color_order[0]]);
	isp_set(isp, VFE_WB_GAIN_1, cfg->gain[isp_color_order[2]]);
}

static void isp_color_correction(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_color_correction *cfg = block;
	unsigned int row, col;

	for (row = 0; row < 3; row++) {
		const s16 *coeff = cfg->coeff[isp_color_order[row]];

		for (col = 0; col < 3; col++)
			isp_set(isp, VFE_COLOR_CORRECT_C(row * 3 + col),
				  coeff[isp_color_order[col]] & GENMASK(11, 0));

		isp_set(isp, VFE_COLOR_CORRECT_OFFSET(row),
			  cfg->offset[isp_color_order[row]] & GENMASK(10, 0));
	}

	isp_set(isp, VFE_COLOR_CORRECT_SHIFT, cfg->shift);
}

static void isp_tone_mapping(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_tone_mapping *cfg = block;
	u8 bank = isp_next_bank(isp, ISP_LUT_TONE_MAPPING);
	unsigned int i;

	isp_dmi_start(isp, DMI_TONE_MAPPING(bank));
	for (i = 0; i < VFE170_TONE_SEGMENTS; i++)
		isp_dmi_write64(isp, (u64)(cfg->slope[i] & GENMASK(25, 0)) << 32 |
				cfg->base[i]);
	isp_dmi_end(isp);

	isp_set(isp, VFE_TONE_MAPPING_CFG, bank);
	isp->color_en |= COLOR_EN_TONE_MAPPING;
	isp_set(isp, VFE_MODULE_COLOR_EN, isp->color_en);
}

static void isp_gamma(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_gamma *cfg = block;
	u8 bank = isp_next_bank(isp, ISP_LUT_GAMMA);
	const u8 luts[3] = {
		DMI_RGBLUT_R(bank), DMI_RGBLUT_G(bank), DMI_RGBLUT_B(bank),
	};
	unsigned int c, i;

	for (c = 0; c < 3; c++) {
		const u16 *lut = cfg->lut[c];

		isp_dmi_start(isp, luts[c]);
		for (i = 0; i < GAMMA_LUT_LEN; i++) {
			u32 delta = (lut[i + 1] - lut[i]) & GENMASK(10, 0);

			isp_dmi_write(isp, delta << 10 | lut[i]);
		}
	}
	isp_dmi_end(isp);

	/* One bit per colour */
	isp_set(isp, VFE_RGBLUT_CFG, bank ? GENMASK(2, 0) : 0);
}

static void isp_color_conversion(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_color_conversion *cfg = block;
	unsigned int row;

	for (row = 0; row < 3; row++) {
		const s16 *coeff = cfg->coeff[row];

		isp_set(isp, VFE_COLOR_XFORM_CH(row, 0),
			  (coeff[isp_color_order[1]] & GENMASK(12, 0)) << 16 |
			  (coeff[isp_color_order[0]] & GENMASK(12, 0)));
		isp_set(isp, VFE_COLOR_XFORM_CH(row, 1),
			  coeff[isp_color_order[2]] & GENMASK(12, 0));
		isp_set(isp, VFE_COLOR_XFORM_CH(row, 2),
			  cfg->offset[row] << 16);
		isp_set(isp, VFE_COLOR_XFORM_CH(row, 3),
			  cfg->max[row] << 16 | cfg->min[row]);
	}
}

/* -----------------------------------------------------------------------------
 * Statistics blocks
 */

static void isp_grid_stats(struct vfe170_isp *isp, const struct vfe170_grid *grid,
			   u32 base, u32 cfg_reg, u32 y_reg)
{
	u32 min, max;
	unsigned int i;

	isp_set(isp, base + GRID_STATS_OFFSET,
		  FIELD_PREP(GRID_STATS_OFFSET_X, grid->left) |
		  FIELD_PREP(GRID_STATS_OFFSET_Y, grid->top));
	isp_set(isp, base + GRID_STATS_COUNT,
		  FIELD_PREP(GRID_STATS_COUNT_X, grid->columns - 1) |
		  FIELD_PREP(GRID_STATS_COUNT_Y, grid->rows - 1));
	isp_set(isp, base + GRID_STATS_SIZE,
		  FIELD_PREP(GRID_STATS_SIZE_W, grid->width - 1) |
		  FIELD_PREP(GRID_STATS_SIZE_H, grid->height - 1));

	max = FIELD_PREP(GRID_STATS_LEVEL_LO, grid->max_level) |
	      FIELD_PREP(GRID_STATS_LEVEL_HI, grid->max_level);
	min = FIELD_PREP(GRID_STATS_LEVEL_LO, grid->min_level) |
	      FIELD_PREP(GRID_STATS_LEVEL_HI, grid->min_level);
	for (i = 0; i < 2; i++) {
		isp_set(isp, base + GRID_STATS_MAX(i), max);
		isp_set(isp, base + GRID_STATS_MIN(i), min);
	}

	isp_set(isp, cfg_reg, GRID_STATS_CFG_FIXED);
	isp_set(isp, y_reg, 0);
}

/* Several statistics share the register */
static void isp_stats_input(struct vfe170_isp *isp, u32 mask, u32 val)
{
	val |= isp->reg[VFE_STATS_INPUT_CFG / 4] & ~mask;
	isp_set(isp, VFE_STATS_INPUT_CFG, val | STATS_INPUT_FIXED);
}

static void isp_awb_stats(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_grid_stats *cfg = block;

	isp->new_setup.grid[VFE170_STATS_AWB] = cfg->grid;
	isp_grid_stats(isp, &cfg->grid, VFE_STATS_AWB_BG, VFE_STATS_AWB_BG_CFG,
		       VFE_STATS_AWB_BG_Y_CFG);
}

static void isp_ae_stats(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_grid_stats *cfg = block;

	u16 flags = cfg->header.flags & VFE170_GRID_FL_CORRECTED;

	isp->new_setup.grid[VFE170_STATS_AE] = cfg->grid;
	isp->new_setup.ae_flags = flags;
	isp_stats_input(isp, STATS_INPUT_HDR_BE_CORRECTED,
			flags ? STATS_INPUT_HDR_BE_CORRECTED : 0);
	isp_grid_stats(isp, &cfg->grid, VFE_STATS_HDR_BE, VFE_STATS_HDR_BE_CFG,
		       VFE_STATS_HDR_BE_Y_CFG);
}

static void isp_hist_stats(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_hist_stats *cfg = block;
	const struct vfe170_hist_config *hist = &cfg->config;

	isp->new_setup.hist = *hist;

	isp_set(isp, VFE_STATS_BHIST_OFFSET, hist->top << 16 | hist->left);
	isp_set(isp, VFE_STATS_BHIST_COUNT, (hist->height / 2 - 1) << 16 |
		  (hist->width / 2 - 1));
	isp_stats_input(isp, STATS_INPUT_BHIST_CHANNEL,
			FIELD_PREP(STATS_INPUT_BHIST_CHANNEL, hist->channel));
}

static void isp_shading_stats(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_grid_stats *cfg = block;

	isp->new_setup.shading = cfg->grid;
	isp_grid_stats(isp, &cfg->grid, VFE_STATS_TINTLESS_BG,
		       VFE_STATS_TINTLESS_BG_CFG, VFE_STATS_TINTLESS_BG_Y_CFG);
}

static void isp_color_hist_stats(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_color_hist_stats *cfg = block;
	const struct vfe170_color_hist_config *hist = &cfg->config;

	isp->new_setup.color_hist = *hist;

	isp_set(isp, VFE_STATS_HDR_BHIST_OFFSET,
		FIELD_PREP(HDR_BHIST_OFFSET_X, hist->left) |
		FIELD_PREP(HDR_BHIST_OFFSET_Y, hist->top));
	isp_set(isp, VFE_STATS_HDR_BHIST_COUNT,
		FIELD_PREP(HDR_BHIST_COUNT_X, hist->width / 2 - 1) |
		FIELD_PREP(HDR_BHIST_COUNT_Y, hist->height / 2 - 1));
	isp_stats_input(isp, STATS_INPUT_HDR_BHIST_FIELD |
			STATS_INPUT_HDR_BHIST_CHANNEL,
			FIELD_PREP(STATS_INPUT_HDR_BHIST_CHANNEL, hist->green));
}

static void isp_row_stats(struct vfe170_isp *isp, const void *block)
{
	const struct vfe170_params_row_stats *cfg = block;
	struct vfe170_row_config *row = &isp->new_setup.row;
	int shift;

	*row = cfg->config;
	shift = fls(row->width / 2 * row->height) + RS_SAMPLE_BITS - RS_SUM_BITS;
	row->shift = max(shift, 0);

	isp_set(isp, VFE_STATS_RS_OFFSET,
		FIELD_PREP(RS_OFFSET_X, row->left / 2) |
		FIELD_PREP(RS_OFFSET_Y, row->top));
	isp_set(isp, VFE_STATS_RS_COUNT,
		FIELD_PREP(RS_COUNT_X, row->columns - 1) |
		FIELD_PREP(RS_COUNT_Y, row->rows - 1));
	isp_set(isp, VFE_STATS_RS_SIZE,
		FIELD_PREP(RS_SIZE_W, row->width / 2 - 1) |
		FIELD_PREP(RS_SIZE_H, row->height - 1));
	isp_stats_input(isp, STATS_INPUT_RS_CHANNEL | STATS_INPUT_RS_SHIFT,
			STATS_INPUT_RS_CHANNEL |
			FIELD_PREP(STATS_INPUT_RS_SHIFT, row->shift));
}

static u32 isp_iir_pair(s16 lo, s16 hi)
{
	return (u16)hi << 16 | (u16)lo;
}

static void isp_focus_iir(struct vfe170_isp *isp, const struct vfe170_focus_iir *iir,
			  const u16 regs[5])
{
	isp_set(isp, regs[0], isp_iir_pair(iir->b1[0], iir->b1[1]));
	isp_set(isp, regs[1], isp_iir_pair(iir->b1[2], iir->b2[2]));
	isp_set(isp, regs[2], isp_iir_pair(iir->a1[0], iir->a1[1]));
	isp_set(isp, regs[3], isp_iir_pair(iir->b2[0], iir->b2[1]));
	isp_set(isp, regs[4], isp_iir_pair(iir->a2[0], iir->a2[1]));
}

static void isp_focus_coring(struct vfe170_isp *isp,
			     const struct vfe170_focus_coring *coring, u32 reg)
{
	unsigned int i, val = 0;

	isp_set(isp, reg, coring->threshold);
	for (i = 0; i < VFE170_FOCUS_CORING_POINTS; i++) {
		val |= coring->lut[i] << (i % 5 * 6);
		if (i % 5 == 4 || i == VFE170_FOCUS_CORING_POINTS - 1) {
			isp_set(isp, reg + 4 + i / 5 * 4, val);
			val = 0;
		}
	}
}

static u64 isp_focus_region(const struct vfe170_focus_region *r, unsigned int id)
{
	return (u64)id << 54 | (u64)r->left << 41 | (u64)r->top << 27 |
	       (u64)(r->width - 1) << 14 | (r->height - 1);
}

static void isp_focus_stats(struct vfe170_isp *isp, const void *block)
{
	static const u16 h_iir[] = {
		VFE_STATS_BF_H_IIR(0), VFE_STATS_BF_H_IIR(1),
		VFE_STATS_BF_H_IIR(2), VFE_STATS_BF_H_IIR(3),
		VFE_STATS_BF_H_IIR(4),
	};
	static const u16 v_iir[] = {
		VFE_STATS_BF_V_IIR_0(0), VFE_STATS_BF_V_IIR_0(1),
		VFE_STATS_BF_V_IIR_0(2), VFE_STATS_BF_V_IIR_1(0),
		VFE_STATS_BF_V_IIR_1(1),
	};
	const struct v4l2_mbus_framefmt *input = isp_input(isp);
	const struct vfe170_params_focus_stats *cfg = block;
	u8 bank = isp_next_bank(isp, ISP_LUT_FOCUS_ROI);
	unsigned int i;
	u32 val;

	isp->new_setup.num_focus = cfg->num_regions;

	val = BF_CFG_LUMA_INPUT | FIELD_PREP(BF_CFG_ROI_BANK, bank);
	if (cfg->flags & VFE170_FOCUS_FL_H_FIR)
		val |= BF_CFG_H_FIR;
	if (cfg->flags & VFE170_FOCUS_FL_H_IIR)
		val |= BF_CFG_H_IIR;
	if (cfg->flags & VFE170_FOCUS_FL_V_IIR)
		val |= BF_CFG_V_IIR;
	isp_set(isp, VFE_STATS_BF_CFG, val);

	isp_set(isp, VFE_STATS_BF_LUMA_0,
		  (cfg->luma[1] & GENMASK(11, 0)) << 16 |
		  (cfg->luma[0] & GENMASK(11, 0)));
	isp_set(isp, VFE_STATS_BF_LUMA_1, cfg->luma[2] & GENMASK(11, 0));

	for (i = 0, val = 0; i < VFE170_FOCUS_FIR_TAPS; i++) {
		val |= (cfg->h_fir[i] & GENMASK(5, 0)) << (i % 4 * 8);
		if (i % 4 == 3 || i == VFE170_FOCUS_FIR_TAPS - 1) {
			isp_set(isp, VFE_STATS_BF_H_FIR(i / 4), val);
			val = 0;
		}
	}
	isp_focus_iir(isp, &cfg->h_iir, h_iir);
	isp_focus_iir(isp, &cfg->v_iir, v_iir);

	isp_set(isp, VFE_STATS_BF_SHIFT,
		  (cfg->v_shift & GENMASK(3, 0)) << 16 |
		  (cfg->h_shift & GENMASK(3, 0)));
	isp_focus_coring(isp, &cfg->h_coring, VFE_STATS_BF_H_CORING(0));
	isp_focus_coring(isp, &cfg->v_coring, VFE_STATS_BF_V_CORING(0));
	isp_set(isp, VFE_STATS_BF_H_GAIN, cfg->h_coring.gain);
	isp_set(isp, VFE_STATS_BF_V_GAIN, cfg->v_coring.gain);

	isp_set(isp, VFE_STATS_BF_WINDOW_0,
		  ISP_FOCUS_BORDER_Y << 16 | ISP_FOCUS_BORDER_X);
	isp_set(isp, VFE_STATS_BF_WINDOW_1,
		  (input->height - ISP_FOCUS_BORDER_Y) << 16 |
		  (input->width - ISP_FOCUS_BORDER_X));

	/* The list starts and ends with an empty entry */
	isp_dmi_start(isp, DMI_BF_ROI(bank));
	isp_dmi_write64(isp, 0);
	for (i = 0; i < cfg->num_regions; i++)
		isp_dmi_write64(isp, isp_focus_region(&cfg->regions[i], i));
	isp_dmi_write64(isp, 0);
	isp_dmi_end(isp);
}

/* -----------------------------------------------------------------------------
 * Defaults
 */

static const struct vfe170_params_black_level isp_no_black_level = {
	.gain = 1 << 11,
};

static const struct vfe170_params_channel_gain isp_unity_channel_gain = {
	.gain = { 1 << 10, 1 << 10, 1 << 10, 1 << 10 },
};

static const struct vfe170_params_white_balance isp_unity_white_balance = {
	.gain = { 1 << 7, 1 << 7, 1 << 7 },
};

static const struct vfe170_params_color_correction isp_unity_color_correction = {
	.coeff = { { 1 << 7, 0, 0 }, { 0, 1 << 7, 0 }, { 0, 0, 1 << 7 } },
};

/* BT.601, full range */
static const struct vfe170_params_color_conversion isp_bt601 = {
	.coeff = {
		{ 306, 601, 117 },
		{ -173, -339, 512 },
		{ 512, -429, -83 },
	},
	.offset = { 0, 512, 512 },
	.max = { 1023, 1023, 1023 },
};

static void isp_default_linearization(struct vfe170_isp *isp)
{
	struct vfe170_params_linearization cfg = {};
	unsigned int ch, i;

	for (ch = 0; ch < VFE170_NUM_CH; ch++) {
		for (i = 0; i < VFE170_LIN_KNEES; i++)
			cfg.knee[ch][i] = (i + 1) << 11;
		cfg.knee[ch][VFE170_LIN_KNEES - 1]--;

		for (i = 0; i < VFE170_LIN_SEGMENTS; i++) {
			cfg.base[ch][i] = i ? cfg.knee[ch][i - 1] : 0;
			cfg.slope[ch][i] = 1 << 11;
		}
	}

	isp_linearization(isp, &cfg);
}

static void isp_no_phase_pixels(struct vfe170_isp *isp)
{
	isp_lens_enable(isp, LENS_EN_PDPC, false);
}

static void isp_no_defect_pixels(struct vfe170_isp *isp)
{
	isp_lens_enable(isp, LENS_EN_BPC, false);
}

static void isp_no_noise_reduction(struct vfe170_isp *isp)
{
	isp_lens_enable(isp, LENS_EN_ABF, false);
}

static void isp_no_lens_shading(struct vfe170_isp *isp)
{
	isp_lens_enable(isp, LENS_EN_ROLLOFF, false);
}

static void isp_no_tone_mapping(struct vfe170_isp *isp)
{
	isp->color_en &= ~COLOR_EN_TONE_MAPPING;
	isp_set(isp, VFE_MODULE_COLOR_EN, isp->color_en);
}

static void isp_default_gamma(struct vfe170_isp *isp)
{
	struct vfe170_params_gamma cfg;
	unsigned int c, i;

	for (c = 0; c < 3; c++)
		for (i = 0; i < VFE170_GAMMA_POINTS; i++)
			cfg.lut[c][i] = i << 4;

	isp_gamma(isp, &cfg);
}

static struct vfe170_grid isp_default_grid(struct vfe170_isp *isp,
					   u32 columns, u32 rows)
{
	const struct v4l2_mbus_framefmt *input = isp_input(isp);
	struct vfe170_grid grid = { .max_level = GENMASK(13, 0) };

	grid.columns = min(input->width / 6, columns);
	grid.rows = min(input->height / 2, rows);
	grid.width = min((input->width / grid.columns) & ~1, 390U);
	grid.height = min((input->height / grid.rows) & ~1, 512U);
	grid.left = ((input->width - grid.columns * grid.width) / 2) & ~1;
	grid.top = ((input->height - grid.rows * grid.height) / 2) & ~1;

	return grid;
}

static void isp_default_awb_stats(struct vfe170_isp *isp)
{
	struct vfe170_params_grid_stats cfg = {
		.grid = isp_default_grid(isp, 64, 48),
	};

	isp_awb_stats(isp, &cfg);
}

static void isp_default_ae_stats(struct vfe170_isp *isp)
{
	struct vfe170_params_grid_stats cfg = {
		.grid = isp_default_grid(isp, 64, 48),
	};

	isp_ae_stats(isp, &cfg);
}

static void isp_default_hist_stats(struct vfe170_isp *isp)
{
	const struct v4l2_mbus_framefmt *input = isp_input(isp);
	struct vfe170_params_hist_stats cfg = {
		.config = {
			.width = input->width & ~1,
			.height = input->height & ~1,
		},
	};

	isp_hist_stats(isp, &cfg);
}

static void isp_default_shading_stats(struct vfe170_isp *isp)
{
	struct vfe170_params_grid_stats cfg = {
		.grid = isp_default_grid(isp, 32, 24),
	};

	isp_shading_stats(isp, &cfg);
}

static void isp_default_color_hist_stats(struct vfe170_isp *isp)
{
	const struct v4l2_mbus_framefmt *input = isp_input(isp);
	struct vfe170_params_color_hist_stats cfg = {
		.config = {
			.width = input->width & ~1,
			.height = input->height & ~1,
		},
	};

	isp_color_hist_stats(isp, &cfg);
}

static void isp_default_row_stats(struct vfe170_isp *isp)
{
	const struct v4l2_mbus_framefmt *input = isp_input(isp);
	struct vfe170_params_row_stats cfg = {
		.config = {
			.columns = 8,
			.width = (input->width / 8) & ~1,
			.height = clamp(DIV_ROUND_UP(input->height,
						     VFE170_ROW_MAX_ROWS), 1, 16),
		},
	};

	cfg.config.rows = min(input->height / cfg.config.height,
			      VFE170_ROW_MAX_ROWS);
	isp_row_stats(isp, &cfg);
}

/* One region in the middle and the difference between neighbouring pixels */
static const struct vfe170_params_focus_stats isp_focus_template = {
	.flags = VFE170_FOCUS_FL_H_FIR | VFE170_FOCUS_FL_V_IIR,
	.num_regions = 1,
	.luma = { 435, 1465, 148 },	/* Rec. 709 */
	.h_fir = { [5] = -8, [6] = 16, [7] = -8 },
	.h_iir = { .b1 = { 1 << 14 }, .b2 = { 1 << 14 } },
	.v_iir = { .b1 = { 1 << 13, -(1 << 13) }, .b2 = { 1 << 14 } },
	.h_coring = {
		.lut = { 16, 16, 16, 16, 16, 16, 16, 16, 16,
			 16, 16, 16, 16, 16, 16, 16, 16 },
		.gain = 128,
	},
	.v_coring = {
		.lut = { 16, 16, 16, 16, 16, 16, 16, 16, 16,
			 16, 16, 16, 16, 16, 16, 16, 16 },
		.gain = 128,
	},
};

static void isp_default_focus_stats(struct vfe170_isp *isp)
{
	const struct v4l2_mbus_framefmt *input = isp_input(isp);
	struct vfe170_params_focus_stats *cfg;

	/* Too large for the stack */
	cfg = kmemdup(&isp_focus_template, sizeof(*cfg), GFP_ATOMIC);
	if (!cfg)
		return;

	cfg->regions[0].width = (input->width / 4) & ~1;
	cfg->regions[0].height = (input->height / 4) & ~1;
	cfg->regions[0].left = (input->width * 3 / 8) & ~1;
	cfg->regions[0].top = (input->height * 3 / 8) & ~1;

	isp_focus_stats(isp, cfg);
	kfree(cfg);
}

/* -----------------------------------------------------------------------------
 * Parameter buffers
 */

static int isp_invalid(struct device *dev, const char *what)
{
	dev_dbg(dev, "Invalid ISP parameters: %s\n", what);

	return -EINVAL;
}

static int isp_check_linearization(struct device *dev,
				   const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_linearization *cfg =
		container_of(block, typeof(*cfg), header);
	unsigned int ch, i;

	for (ch = 0; ch < VFE170_NUM_CH; ch++) {
		for (i = 0; i < VFE170_LIN_KNEES; i++)
			if (cfg->knee[ch][i] > GENMASK(13, 0) ||
			    (i && cfg->knee[ch][i] < cfg->knee[ch][i - 1]))
				return isp_invalid(dev, "linearization knee");

		for (i = 0; i < VFE170_LIN_SEGMENTS; i++)
			if (cfg->base[ch][i] > GENMASK(13, 0) ||
			    cfg->slope[ch][i] > GENMASK(17, 0))
				return isp_invalid(dev, "linearization segment");
	}

	return 0;
}

static int isp_check_black_level(struct device *dev,
				 const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_black_level *cfg =
		container_of(block, typeof(*cfg), header);

	if (cfg->offset > GENMASK(13, 0) || cfg->gain > GENMASK(16, 0))
		return isp_invalid(dev, "black level");

	return 0;
}

static int isp_check_max(struct device *dev, const char *what, const u16 *val,
			 unsigned int num, u16 max)
{
	unsigned int i;

	for (i = 0; i < num; i++)
		if (val[i] > max)
			return isp_invalid(dev, what);

	return 0;
}

static int isp_check_signed(struct device *dev, const char *what, const s16 *val,
			    unsigned int num, unsigned int bits)
{
	unsigned int i;

	for (i = 0; i < num; i++)
		if (val[i] < -(1 << (bits - 1)) || val[i] >= 1 << (bits - 1))
			return isp_invalid(dev, what);

	return 0;
}

static int isp_check_ratio(struct device *dev,
			   const struct vfe170_color_ratio *ratio)
{
	if (ratio->r_g > GENMASK(16, 0) || ratio->b_g > GENMASK(16, 0) ||
	    ratio->g_r > GENMASK(16, 0) || ratio->g_b > GENMASK(16, 0))
		return isp_invalid(dev, "colour ratio");

	return 0;
}

static int isp_check_phase_pixels(struct device *dev,
				  const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_phase_pixels *cfg =
		container_of(block, typeof(*cfg), header);

	if (cfg->right > GENMASK(13, 0) || cfg->bottom > GENMASK(13, 0) ||
	    cfg->left > cfg->right || cfg->top > cfg->bottom)
		return isp_invalid(dev, "phase detection pixel region");

	if (cfg->black_level > GENMASK(11, 0))
		return isp_invalid(dev, "phase detection pixel black level");

	return isp_check_ratio(dev, &cfg->ratio) ?:
	       isp_check_max(dev, "phase detection pixel offset",
			     cfg->noise_offset, 2, GENMASK(14, 0)) ?:
	       isp_check_max(dev, "phase detection pixel offset",
			     cfg->phase_offset, 2, GENMASK(14, 0));
}

static int isp_check_defect_pixels(struct device *dev,
				   const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_defect_pixels *cfg =
		container_of(block, typeof(*cfg), header);

	if (cfg->flags > FIELD_MAX(BPC_CFG_FLAGS) ||
	    cfg->max_ratio < 64 || cfg->max_ratio > FIELD_MAX(BPC_LIMIT_MAX) ||
	    cfg->min_ratio > 64 ||
	    cfg->cross_offset > FIELD_MAX(BPC_OFFSET_CROSS) ||
	    cfg->same_offset > FIELD_MAX(BPC_OFFSET_SAME) ||
	    cfg->threshold > FIELD_MAX(BPC_LIMIT_THRESHOLD) ||
	    cfg->black_level > FIELD_MAX(BPC_CFG_BLACK_LEVEL))
		return isp_invalid(dev, "defect pixel correction");

	return isp_check_ratio(dev, &cfg->ratio);
}

static int isp_check_noise_reduction(struct device *dev,
				     const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_noise_reduction *cfg =
		container_of(block, typeof(*cfg), header);
	unsigned int i;

	for (i = 0; i < 2; i++)
		if (cfg->distance[i][0] > 4 || cfg->distance[i][1] > 2 ||
		    cfg->distance[i][2] > 1)
			return isp_invalid(dev, "noise reduction distance");

	for (i = 0; i < ARRAY_SIZE(cfg->preserve); i++)
		if (cfg->preserve[i] > 64)
			return isp_invalid(dev, "noise reduction preserve");

	if (cfg->activity_end > GENMASK(9, 0) ||
	    cfg->activity_start >= cfg->activity_end)
		return isp_invalid(dev, "noise reduction activity");

	if (cfg->black_level > GENMASK(11, 0))
		return isp_invalid(dev, "noise reduction black level");

	return isp_check_max(dev, "noise reduction curve", cfg->curve,
			     VFE170_NOISE_CURVE_POINTS, GENMASK(8, 0)) ?:
	       isp_check_max(dev, "noise reduction strength",
			     cfg->strength_low, 2, 256) ?:
	       isp_check_max(dev, "noise reduction strength",
			     cfg->strength_high, 2, 256);
}

static int isp_check_channel_gain(struct device *dev,
				  const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_channel_gain *cfg =
		container_of(block, typeof(*cfg), header);

	return isp_check_max(dev, "channel gain", cfg->gain, VFE170_NUM_CH,
			     GENMASK(14, 0));
}

static int isp_check_lens_shading(struct device *dev,
				  const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_lens_shading *cfg =
		container_of(block, typeof(*cfg), header);

	return isp_check_max(dev, "lens shading gain", cfg->gain[0][0],
			     VFE170_NUM_CH * LSC_LUT_LEN, GENMASK(12, 0));
}

static int isp_check_white_balance(struct device *dev,
				   const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_white_balance *cfg =
		container_of(block, typeof(*cfg), header);

	return isp_check_max(dev, "white balance gain", cfg->gain, 3,
			     GENMASK(11, 0));
}

static int isp_check_color_correction(struct device *dev,
				      const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_color_correction *cfg =
		container_of(block, typeof(*cfg), header);

	if (cfg->shift > 3)
		return isp_invalid(dev, "colour correction shift");

	return isp_check_signed(dev, "colour correction", cfg->coeff[0], 9, 12) ?:
	       isp_check_signed(dev, "colour offset", cfg->offset, 3, 11);
}

static int isp_check_tone_mapping(struct device *dev,
				  const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_tone_mapping *cfg =
		container_of(block, typeof(*cfg), header);
	unsigned int i;

	for (i = 0; i < VFE170_TONE_SEGMENTS; i++) {
		if (cfg->base[i] > GENMASK(17, 0))
			return isp_invalid(dev, "tone mapping gain");
		if (cfg->slope[i] < -(int)BIT(25) ||
		    cfg->slope[i] >= (int)BIT(25))
			return isp_invalid(dev, "tone mapping slope");
	}

	return 0;
}

static int isp_check_gamma(struct device *dev,
			   const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_gamma *cfg =
		container_of(block, typeof(*cfg), header);
	unsigned int c;

	for (c = 0; c < 3; c++)
		if (isp_check_max(dev, "gamma", cfg->lut[c], GAMMA_LUT_LEN,
				  GENMASK(9, 0)) ||
		    cfg->lut[c][GAMMA_LUT_LEN] > BIT(10))
			return -EINVAL;

	return 0;
}

static int isp_check_color_conversion(struct device *dev,
				      const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_color_conversion *cfg =
		container_of(block, typeof(*cfg), header);

	return isp_check_signed(dev, "colour conversion", cfg->coeff[0], 9, 13) ?:
	       isp_check_max(dev, "colour conversion offset", cfg->offset, 3,
			     GENMASK(9, 0)) ?:
	       isp_check_max(dev, "colour conversion limit", cfg->min, 3,
			     GENMASK(9, 0)) ?:
	       isp_check_max(dev, "colour conversion limit", cfg->max, 3,
			     GENMASK(9, 0));
}

static int isp_check_grid_stats(struct device *dev,
				const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_grid_stats *cfg =
		container_of(block, typeof(*cfg), header);
	const struct vfe170_grid *g = &cfg->grid;

	if (!g->columns || g->columns > 256 || !g->rows || g->rows > 128 ||
	    g->columns * g->rows > (block->type == VFE170_PARAMS_SHADING_STATS ?
				    VFE170_SHADING_MAX_REGIONS :
				    VFE170_GRID_MAX_REGIONS))
		return isp_invalid(dev, "number of regions");

	if (g->width < 6 || g->width > 390 || g->height < 2 || g->height > 512 ||
	    (g->left | g->top | g->width | g->height) & 1)
		return isp_invalid(dev, "region size");

	if (block->flags & VFE170_GRID_FL_CORRECTED &&
	    block->type != VFE170_PARAMS_AE_STATS)
		return isp_invalid(dev, "input");

	if (g->min_level > GENMASK(13, 0) || g->max_level > GENMASK(13, 0))
		return isp_invalid(dev, "region level");

	return 0;
}

static int isp_check_hist_stats(struct device *dev,
				const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_hist_stats *cfg =
		container_of(block, typeof(*cfg), header);
	const struct vfe170_hist_config *h = &cfg->config;

	if (!h->width || !h->height || h->channel > 4 ||
	    (h->left | h->top | h->width | h->height) & 1)
		return isp_invalid(dev, "histogram region");

	return 0;
}

static int isp_check_color_hist_stats(struct device *dev,
				      const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_color_hist_stats *cfg =
		container_of(block, typeof(*cfg), header);
	const struct vfe170_color_hist_config *h = &cfg->config;

	if (h->width < 8 || h->height < 4 ||
	    h->green > VFE170_COLOR_HIST_GB || (h->left | h->top) & 3 ||
	    (h->width | h->height) & 1)
		return isp_invalid(dev, "colour histogram region");

	return 0;
}

static int isp_check_row_stats(struct device *dev,
			       const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_row_stats *cfg =
		container_of(block, typeof(*cfg), header);
	const struct vfe170_row_config *r = &cfg->config;

	if (!r->columns || r->columns > VFE170_ROW_MAX_COLUMNS ||
	    !r->rows || r->rows > VFE170_ROW_MAX_ROWS)
		return isp_invalid(dev, "number of row sums");

	if (!r->width || r->width > 16384 || !r->height || r->height > 16 ||
	    (r->left | r->top | r->width) & 1)
		return isp_invalid(dev, "region of the row sums");

	return 0;
}

static int isp_check_focus_stats(struct device *dev,
				 const struct v4l2_isp_block_header *block)
{
	const struct vfe170_params_focus_stats *cfg =
		container_of(block, typeof(*cfg), header);
	const struct vfe170_focus_coring *coring[] = {
		&cfg->h_coring, &cfg->v_coring,
	};
	unsigned int i, j;

	if (!cfg->num_regions || cfg->num_regions > VFE170_FOCUS_MAX_REGIONS)
		return isp_invalid(dev, "number of focus regions");

	if (isp_check_signed(dev, "focus luma", cfg->luma, 3, 12))
		return -EINVAL;

	if (cfg->h_shift < -8 || cfg->h_shift > 7 ||
	    cfg->v_shift < -8 || cfg->v_shift > 7)
		return isp_invalid(dev, "focus shift");

	for (i = 0; i < VFE170_FOCUS_FIR_TAPS; i++)
		if (cfg->h_fir[i] < -32 || cfg->h_fir[i] > 31)
			return isp_invalid(dev, "focus filter");

	for (i = 0; i < ARRAY_SIZE(coring); i++) {
		if (coring[i]->threshold > GENMASK(16, 0) ||
		    coring[i]->gain > GENMASK(9, 0))
			return isp_invalid(dev, "focus coring");
		for (j = 0; j < VFE170_FOCUS_CORING_POINTS; j++)
			if (coring[i]->lut[j] > 16)
				return isp_invalid(dev, "focus coring");
	}

	for (i = 0; i < cfg->num_regions; i++) {
		const struct vfe170_focus_region *r = &cfg->regions[i];

		if ((r->left | r->top | r->width | r->height) & 1 ||
		    r->width < 8 || r->height < 8 ||
		    r->width > 4096 || r->height > 4096)
			return isp_invalid(dev, "focus region size");

		if (i && (r->top < r[-1].top ||
			  (r->top == r[-1].top && r->left <= r[-1].left)))
			return isp_invalid(dev, "order of focus regions");

		for (j = 0; j < i; j++) {
			const struct vfe170_focus_region *o = &cfg->regions[j];

			if (r->left < o->left + o->width &&
			    o->left < r->left + r->width &&
			    r->top < o->top + o->height)
				return isp_invalid(dev, "overlapping focus regions");
		}

		/* The hardware can work on 21 regions at a time */
		if (i >= 21 && cfg->regions[i - 21].top +
			       cfg->regions[i - 21].height > r->top)
			return isp_invalid(dev, "too many focus regions in a line");
	}

	return 0;
}

/* The size of the image can change after a buffer was checked and queued */
static bool isp_lens_shading_fits(const struct v4l2_mbus_framefmt *input,
				  const void *block)
{
	const struct vfe170_params_lens_shading *cfg = block;
	struct titan_lsc_mesh m;

	return titan_lsc_mesh_init(input->width, input->height, &m) &&
	       cfg->cell_width == m.cell_w && cfg->cell_height == m.cell_h;
}

static bool isp_grid_stats_fits(const struct v4l2_mbus_framefmt *input,
				const void *block)
{
	const struct vfe170_params_grid_stats *cfg = block;
	const struct vfe170_grid *g = &cfg->grid;

	return g->left + g->columns * g->width <= input->width &&
	       g->top + g->rows * g->height <= input->height;
}

static bool isp_hist_stats_fits(const struct v4l2_mbus_framefmt *input,
				const void *block)
{
	const struct vfe170_params_hist_stats *cfg = block;
	const struct vfe170_hist_config *h = &cfg->config;

	return h->left + h->width <= input->width &&
	       h->top + h->height <= input->height;
}

static bool isp_color_hist_stats_fits(const struct v4l2_mbus_framefmt *input,
				      const void *block)
{
	const struct vfe170_params_color_hist_stats *cfg = block;
	const struct vfe170_color_hist_config *h = &cfg->config;

	return h->left + h->width <= input->width &&
	       h->top + h->height <= input->height;
}

static bool isp_row_stats_fits(const struct v4l2_mbus_framefmt *input,
			       const void *block)
{
	const struct vfe170_params_row_stats *cfg = block;
	const struct vfe170_row_config *r = &cfg->config;

	return r->left + r->columns * r->width <= input->width &&
	       r->top + r->rows * r->height <= input->height;
}

static bool isp_focus_stats_fits(const struct v4l2_mbus_framefmt *input,
				 const void *block)
{
	const struct vfe170_params_focus_stats *cfg = block;
	unsigned int i;

	for (i = 0; i < cfg->num_regions; i++) {
		const struct vfe170_focus_region *r = &cfg->regions[i];

		if (r->width > input->width / 2 || r->height > input->height / 2 ||
		    r->left + r->width + 12 > input->width ||
		    r->top + r->height + 4 > input->height)
			return false;
	}

	return true;
}

struct isp_block {
	int (*check)(struct device *dev, const struct v4l2_isp_block_header *block);
	bool (*fits)(const struct v4l2_mbus_framefmt *input, const void *block);
	void (*apply)(struct vfe170_isp *isp, const void *block);
	/* State without parameters, one of them */
	const void *def;
	void (*apply_default)(struct vfe170_isp *isp);
};

static const struct isp_block isp_blocks[] = {
	[VFE170_PARAMS_LINEARIZATION] = {
		.check = isp_check_linearization,
		.apply = isp_linearization,
		.apply_default = isp_default_linearization,
	},
	[VFE170_PARAMS_BLACK_LEVEL] = {
		.check = isp_check_black_level,
		.apply = isp_black_level,
		.def = &isp_no_black_level,
	},
	[VFE170_PARAMS_PHASE_PIXELS] = {
		.check = isp_check_phase_pixels,
		.apply = isp_phase_pixels,
		.apply_default = isp_no_phase_pixels,
	},
	[VFE170_PARAMS_CHANNEL_GAIN] = {
		.check = isp_check_channel_gain,
		.apply = isp_channel_gain,
		.def = &isp_unity_channel_gain,
	},
	[VFE170_PARAMS_DEFECT_PIXELS] = {
		.check = isp_check_defect_pixels,
		.apply = isp_defect_pixels,
		.apply_default = isp_no_defect_pixels,
	},
	[VFE170_PARAMS_NOISE_REDUCTION] = {
		.check = isp_check_noise_reduction,
		.apply = isp_noise_reduction,
		.apply_default = isp_no_noise_reduction,
	},
	[VFE170_PARAMS_LENS_SHADING] = {
		.check = isp_check_lens_shading,
		.fits = isp_lens_shading_fits,
		.apply = isp_lens_shading,
		.apply_default = isp_no_lens_shading,
	},
	[VFE170_PARAMS_WHITE_BALANCE] = {
		.check = isp_check_white_balance,
		.apply = isp_white_balance,
		.def = &isp_unity_white_balance,
	},
	[VFE170_PARAMS_COLOR_CORRECTION] = {
		.check = isp_check_color_correction,
		.apply = isp_color_correction,
		.def = &isp_unity_color_correction,
	},
	[VFE170_PARAMS_GAMMA] = {
		.check = isp_check_gamma,
		.apply = isp_gamma,
		.apply_default = isp_default_gamma,
	},
	[VFE170_PARAMS_COLOR_CONVERSION] = {
		.check = isp_check_color_conversion,
		.apply = isp_color_conversion,
		.def = &isp_bt601,
	},
	[VFE170_PARAMS_AWB_STATS] = {
		.check = isp_check_grid_stats,
		.fits = isp_grid_stats_fits,
		.apply = isp_awb_stats,
		.apply_default = isp_default_awb_stats,
	},
	[VFE170_PARAMS_AE_STATS] = {
		.check = isp_check_grid_stats,
		.fits = isp_grid_stats_fits,
		.apply = isp_ae_stats,
		.apply_default = isp_default_ae_stats,
	},
	[VFE170_PARAMS_HIST_STATS] = {
		.check = isp_check_hist_stats,
		.fits = isp_hist_stats_fits,
		.apply = isp_hist_stats,
		.apply_default = isp_default_hist_stats,
	},
	[VFE170_PARAMS_FOCUS_STATS] = {
		.check = isp_check_focus_stats,
		.fits = isp_focus_stats_fits,
		.apply = isp_focus_stats,
		.apply_default = isp_default_focus_stats,
	},
	[VFE170_PARAMS_TONE_MAPPING] = {
		.check = isp_check_tone_mapping,
		.apply = isp_tone_mapping,
		.apply_default = isp_no_tone_mapping,
	},
	[VFE170_PARAMS_SHADING_STATS] = {
		.check = isp_check_grid_stats,
		.fits = isp_grid_stats_fits,
		.apply = isp_shading_stats,
		.apply_default = isp_default_shading_stats,
	},
	[VFE170_PARAMS_COLOR_HIST_STATS] = {
		.check = isp_check_color_hist_stats,
		.fits = isp_color_hist_stats_fits,
		.apply = isp_color_hist_stats,
		.apply_default = isp_default_color_hist_stats,
	},
	[VFE170_PARAMS_ROW_STATS] = {
		.check = isp_check_row_stats,
		.fits = isp_row_stats_fits,
		.apply = isp_row_stats,
		.apply_default = isp_default_row_stats,
	},
};

/* A block that is going to be disabled does not need any content */
static int isp_check_block(struct device *dev,
			   const struct v4l2_isp_block_header *block)
{
	if (block->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE)
		return 0;

	return isp_blocks[block->type].check(dev, block);
}

#define ISP_PARAMS_INFO(type, name)					\
	[VFE170_PARAMS_##type] = {					\
		.size = sizeof(struct vfe170_params_##name),		\
		.block_validate = isp_check_block,			\
	}

static const struct v4l2_isp_params_block_type_info isp_params_info[] = {
	ISP_PARAMS_INFO(LINEARIZATION, linearization),
	ISP_PARAMS_INFO(BLACK_LEVEL, black_level),
	ISP_PARAMS_INFO(PHASE_PIXELS, phase_pixels),
	ISP_PARAMS_INFO(CHANNEL_GAIN, channel_gain),
	ISP_PARAMS_INFO(DEFECT_PIXELS, defect_pixels),
	ISP_PARAMS_INFO(NOISE_REDUCTION, noise_reduction),
	ISP_PARAMS_INFO(LENS_SHADING, lens_shading),
	ISP_PARAMS_INFO(WHITE_BALANCE, white_balance),
	ISP_PARAMS_INFO(COLOR_CORRECTION, color_correction),
	ISP_PARAMS_INFO(GAMMA, gamma),
	ISP_PARAMS_INFO(COLOR_CONVERSION, color_conversion),
	ISP_PARAMS_INFO(AWB_STATS, grid_stats),
	ISP_PARAMS_INFO(AE_STATS, grid_stats),
	ISP_PARAMS_INFO(HIST_STATS, hist_stats),
	ISP_PARAMS_INFO(FOCUS_STATS, focus_stats),
	ISP_PARAMS_INFO(TONE_MAPPING, tone_mapping),
	ISP_PARAMS_INFO(SHADING_STATS, grid_stats),
	ISP_PARAMS_INFO(COLOR_HIST_STATS, color_hist_stats),
	ISP_PARAMS_INFO(ROW_STATS, row_stats),
};

static_assert(ARRAY_SIZE(isp_params_info) == ISP_NUM_BLOCKS);

static void isp_apply_default(struct vfe170_isp *isp, unsigned int type)
{
	const struct isp_block *block = &isp_blocks[type];

	if (isp->block_state[type] == ISP_BLOCK_DEFAULT)
		return;

	if (block->apply_default)
		block->apply_default(isp);
	else
		block->apply(isp, block->def);
	isp->block_state[type] = ISP_BLOCK_DEFAULT;
}

/* Userspace may send all blocks all the time, spare those that are the same */
static void isp_apply_block(struct vfe170_isp *isp,
			    const struct v4l2_isp_block_header *header)
{
	unsigned int type = header->type;

	if (isp->block_state[type] == ISP_BLOCK_PARAMS &&
	    !memcmp(isp->block_params[type], header, header->size))
		return;

	isp_blocks[type].apply(isp, header);
	memcpy(isp->block_params[type], header, header->size);
	isp->block_state[type] = ISP_BLOCK_PARAMS;
}

static void isp_apply_params(struct vfe170_isp *isp,
			     const struct v4l2_isp_params_buffer *config)
{
	const struct v4l2_isp_block_header *header;
	size_t offset;

	for (offset = 0; offset < config->data_size; offset += header->size) {
		const struct isp_block *block;

		header = (const void *)&config->data[offset];
		block = &isp_blocks[header->type];

		if (header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE ||
		    (block->fits && !block->fits(isp_input(isp), header)))
			isp_apply_default(isp, header->type);
		else
			isp_apply_block(isp, header);
	}
}

static struct isp_params_buffer *isp_first_params(struct vfe170_isp *isp)
{
	return list_first_entry_or_null(&isp->params.pending,
					struct isp_params_buffer, queue);
}

/*
 * Write the registers that belong to the parameters, to be used from frame
 * @sequence on. The LUTs have been written before. Called with both locks held.
 */
static void isp_finish_params(struct vfe170_isp *isp, u32 sequence)
{
	struct isp_params_buffer *buf = isp->params_buf;

	isp_write_changed(isp);
	isp->next_setup = isp->new_setup;
	isp->params_buf = NULL;
	isp->params_ready = false;
	isp->bank_free = false;

	if (!buf)
		return;

	buf->vb.sequence = sequence;
	buf->vb.vb2_buf.timestamp = ktime_get_ns();
	vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

/*
 * The interrupt handler sets the flag before it clears the status, so one of
 * them tells that the frame has ended, even if the handler is still running.
 */
static bool isp_frame_is_over(struct vfe170_isp *isp)
{
	u32 status = readl_relaxed(isp->vfe->base + VFE_IRQ_STATUS_0);

	/* Read the status before the flag */
	rmb();

	return status & STATUS_0_CAMIF_EOF || READ_ONCE(isp->frame_over);
}

/*
 * Every buffer belongs to a frame, and the write masters report its completion
 * with one status bit. A report can get lost: two of them before the interrupt
 * is handled look like one. Each later report would be taken for the buffer
 * before then, all images come a frame late and the last one is never complete.
 *
 * So remember which frame a buffer is going to be filled with. If it is not
 * complete when the next one is underway, a report is missing. There is no way
 * to know what the hardware has done. Do not give it any more buffers until it
 * has used up those it has, one frame after the last of them, and start again.
 * The frames in between are lost.
 *
 * If the interrupt was so late that a start of a frame is missing as well, the
 * numbers do not tell at once. The hardware has a buffer less than expected,
 * though. New ones are only handed over while a frame lasts, so that it goes
 * without one in the next frame, and it shows after that.
 */
static bool isp_before(u32 a, u32 b)
{
	return (s32)(a - b) < 0;
}

/*
 * The frame that uses the addresses written now. During the blanking the next
 * one may have started already, the completion of the buffer in front of it
 * corrects the number.
 */
static u32 isp_next_frame(struct vfe170_isp *isp)
{
	return isp->sequence + 1 + max_t(u32, isp->starts, isp_frame_is_over(isp));
}

/*
 * vfe170_isp_buffer_queued - Note the frame of an image buffer
 * @line: Line of the output
 * @index: Which one of the buffers of the hardware
 *
 * Called with the output lock held.
 */
void vfe170_isp_buffer_queued(struct vfe_line *line, unsigned int index)
{
	struct camss_buffer **buf = line->output.buf;

	buf[index]->frame = isp_next_frame(to_vfe(line)->isp);
	if (index && isp_before(buf[index]->frame, buf[0]->frame + 1))
		buf[index]->frame = buf[0]->frame + 1;
}

/*
 * vfe170_isp_buffer_done - Correct the frame of the buffer after a complete one
 * @line: Line of the output
 *
 * Called with the output lock held.
 */
void vfe170_isp_buffer_done(struct vfe_line *line)
{
	struct camss_buffer *next = line->output.buf[0];
	u32 frame = to_vfe(line)->isp->sequence + 1;

	if (next && isp_before(frame, next->frame))
		next->frame = frame;
}

/* Images that miss a completion. Called with the output lock held. */
static void isp_recover_output(struct vfe170_isp *isp, struct vfe_line *line)
{
	struct vfe_output *output = &line->output;
	int i = output->gen2.active_num;

	if (!i || output->state < VFE_OUTPUT_STOPPING)
		return;

	if (!output->gen2.resync &&
	    isp_before(output->buf[0]->frame, isp->sequence)) {
		dev_dbg(isp->vfe->camss->dev,
			"VFE%u: line %d: image of frame %u incomplete\n",
			isp->vfe->id, line->id, output->buf[0]->frame);
		output->gen2.resync = true;
	}

	if (output->gen2.resync &&
	    !isp_before(isp->sequence, output->buf[i - 1]->frame + 2))
		vfe_take_back_buffers(line);
}

/*
 * vfe170_isp_can_update - Whether the outputs can be given new buffers
 * @vfe: VFE device
 *
 * An image and the statistics take several write masters. When the next frame
 * starts while they are written, only some of them have the new address and
 * they get out of step. The blanking is longer than it takes to write them, so
 * that it is safe while a frame lasts. Called with the output lock held.
 */
bool vfe170_isp_can_update(struct vfe_device *vfe)
{
	return !isp_frame_is_over(vfe->isp);
}

/*
 * isp_params_work - Write the next parameters
 *
 * The LUTs go to the banks that are not in use. That can take any time, a
 * register update for the image buffers in between does no harm. The registers
 * switch to the new banks and have to be taken over as a whole: write them in
 * one go, and only while the frame lasts. The blanking after it is longer than
 * it takes to write them. If it is too late they wait for the next frame.
 */
static void isp_params_work(struct kthread_work *work)
{
	struct vfe170_isp *isp = container_of(work, struct vfe170_isp, params_work);
	struct vfe_device *vfe = isp->vfe;
	unsigned long flags;

	mutex_lock(&isp->apply_lock);
	spin_lock_irqsave(&vfe->output_lock, flags);

	if (!isp->streaming || !isp->bank_free)
		goto unlock;

	if (!isp->params_ready) {
		struct isp_params_buffer *buf = isp_first_params(isp);

		if (!buf)
			goto unlock;

		list_del(&buf->queue);
		isp->params_buf = buf;
		spin_unlock_irqrestore(&vfe->output_lock, flags);

		isp_apply_params(isp, buf->config);

		spin_lock_irqsave(&vfe->output_lock, flags);
		isp->params_ready = true;
	}

	if (isp->streaming && !isp_frame_is_over(isp)) {
		isp_finish_params(isp, isp->sequence + 1);
		vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);
	}

unlock:
	spin_unlock_irqrestore(&vfe->output_lock, flags);
	mutex_unlock(&isp->apply_lock);
}

/* -----------------------------------------------------------------------------
 * Statistics buffers
 */

struct isp_stats_output {
	u8 wm;
	u8 packer;
	size_t offset;
	size_t size;
};

#define ISP_STATS_OFFSET(field)						\
	(offsetof(struct isp_stats_layout, field) +			\
	 offsetof(struct v4l2_isp_buffer, data))

/* All blocks with the parts the hardware writes aligned to 64 bytes */
struct isp_stats_layout {
	struct vfe170_stats_grid awb;
	struct vfe170_stats_grid ae;
	struct vfe170_stats_hist hist;
	struct vfe170_stats_focus focus;
	struct vfe170_stats_shading shading;
	struct vfe170_stats_color_hist color_hist;
	struct vfe170_stats_row row;
};

static_assert(sizeof(struct isp_stats_layout) == VFE170_STATS_MAX_SIZE);
static_assert(ISP_STATS_OFFSET(awb.region) % 64 == 0);
static_assert(ISP_STATS_OFFSET(ae.region) % 64 == 0);
static_assert(ISP_STATS_OFFSET(hist.bin) % 64 == 0);
static_assert(ISP_STATS_OFFSET(focus.hw_header) % 64 == 0);
static_assert(ISP_STATS_OFFSET(shading.region) % 64 == 0);
static_assert(ISP_STATS_OFFSET(color_hist.bin) % 64 == 0);
static_assert(ISP_STATS_OFFSET(row.sum) % 64 == 0);

static const struct isp_stats_output isp_stats_outputs[] = {
	{ VFE_WM_STATS_AWB_BG, PACKER_FMT_PLAIN_64, ISP_STATS_OFFSET(awb.region),
	  sizeof_field(struct vfe170_stats_grid, region) },
	{ VFE_WM_STATS_HDR_BE, PACKER_FMT_PLAIN_64, ISP_STATS_OFFSET(ae.region),
	  sizeof_field(struct vfe170_stats_grid, region) },
	{ VFE_WM_STATS_BHIST, PACKER_FMT_PLAIN_64, ISP_STATS_OFFSET(hist.bin),
	  sizeof_field(struct vfe170_stats_hist, bin) },
	{ VFE_WM_STATS_BF, PACKER_FMT_PLAIN_64, ISP_STATS_OFFSET(focus.hw_header),
	  sizeof_field(struct vfe170_stats_focus, hw_header) +
	  sizeof_field(struct vfe170_stats_focus, result) },
	{ VFE_WM_STATS_TINTLESS_BG, PACKER_FMT_PLAIN_64,
	  ISP_STATS_OFFSET(shading.region),
	  sizeof_field(struct vfe170_stats_shading, region) },
	{ VFE_WM_STATS_HDR_BHIST, PACKER_FMT_PLAIN_64,
	  ISP_STATS_OFFSET(color_hist.bin),
	  sizeof_field(struct vfe170_stats_color_hist, bin) },
	{ VFE_WM_STATS_RS, PACKER_FMT_PLAIN_16_16BPP, ISP_STATS_OFFSET(row.sum),
	  sizeof_field(struct vfe170_stats_row, sum) },
};

#define ISP_STATS_ALL		GENMASK(ARRAY_SIZE(isp_stats_outputs) - 1, 0)

static void isp_stats_wm_start(struct vfe170_isp *isp)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(isp_stats_outputs); i++) {
		const struct isp_stats_output *out = &isp_stats_outputs[i];

		isp_write(isp, VFE_BUS_WM_HEADER_ADDR(out->wm), 0);
		isp_write(isp, VFE_BUS_WM_HEADER_CFG(out->wm), 0);
		isp_write(isp, VFE_BUS_WM_IMAGE_ADDR_OFFSET(out->wm), 0);
		isp_write(isp, VFE_BUS_WM_BURST_LIMIT(out->wm), 0xf);
		isp_write(isp, VFE_BUS_WM_BUFFER_WIDTH_CFG(out->wm), 0);
		isp_write(isp, VFE_BUS_WM_BUFFER_HEIGHT_CFG(out->wm), 0);
		isp_write(isp, VFE_BUS_WM_PACKER_CFG(out->wm), out->packer);
		isp_write(isp, VFE_BUS_WM_STRIDE(out->wm), 1);
		isp_write(isp, VFE_BUS_WM_FRAME_INC(out->wm), out->size);
		isp_write(isp, VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(out->wm), 0);
		isp_write(isp, VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(out->wm), 1);
		isp_write(isp, VFE_BUS_WM_FRAMEDROP_PERIOD(out->wm), 0);
		isp_write(isp, VFE_BUS_WM_FRAMEDROP_PATTERN(out->wm), 1);
		isp_write(isp, VFE_BUS_WM_CFG(out->wm),
			  BIT(WM_CFG_EN) | MODE_MIPI_RAW << WM_CFG_MODE);
	}
}

/* Hand pending buffers to the hardware */
static void isp_stats_fill(struct vfe170_isp *isp)
{
	unsigned int slot, i;

	if (isp->resync || isp->stopping)
		return;

	for (slot = 0; slot < ISP_STATS_ACTIVE; slot++) {
		struct isp_stats_buffer *buf;

		if (isp->active[slot])
			continue;

		buf = list_first_entry_or_null(&isp->stats.pending,
					       struct isp_stats_buffer, queue);
		if (!buf)
			return;

		list_del(&buf->queue);
		buf->done = 0;
		buf->frame = isp_next_frame(isp);
		if (slot && isp_before(buf->frame, isp->active[0]->frame + 1))
			buf->frame = isp->active[0]->frame + 1;
		isp->active[slot] = buf;

		for (i = 0; i < ARRAY_SIZE(isp_stats_outputs); i++)
			isp_write(isp, VFE_BUS_WM_IMAGE_ADDR(isp_stats_outputs[i].wm),
				  buf->addr + isp_stats_outputs[i].offset);

		isp->vfe->res->hw_ops->reg_update(isp->vfe, VFE_LINE_PIX);
	}
}

/* Put the buffers of the hardware back in front of the pending ones */
static void isp_stats_take_back(struct vfe170_isp *isp)
{
	int slot;

	for (slot = ISP_STATS_ACTIVE - 1; slot >= 0; slot--) {
		if (!isp->active[slot])
			continue;

		list_add(&isp->active[slot]->queue, &isp->stats.pending);
		isp->active[slot] = NULL;
	}
	isp->resync = false;
}

/* Statistics that miss a completion, see isp_before(). With the output lock held. */
static void isp_stats_recover(struct vfe170_isp *isp)
{
	struct isp_stats_buffer *first = isp->active[0];
	struct isp_stats_buffer *last = isp->active[1] ?: first;

	if (!first)
		return;

	if (!isp->resync && isp_before(first->frame, isp->sequence)) {
		dev_dbg(isp->vfe->camss->dev,
			"VFE%u: statistics of frame %u incomplete, got %#x of %#lx\n",
			isp->vfe->id, first->frame, first->done, ISP_STATS_ALL);
		isp->resync = true;
	}

	if (!isp->resync || isp_before(isp->sequence, last->frame + 2))
		return;

	isp_stats_take_back(isp);
	if (!isp->streaming)
		complete(&isp->drained);
}

/* Describe the statistics, the results are already in place */
static void isp_stats_finish(struct vfe170_isp *isp, struct isp_stats_buffer *buf)
{
	static const struct v4l2_isp_stats_block_type_info info[] = {
		[VFE170_STATS_AWB] = { sizeof(struct vfe170_stats_grid) },
		[VFE170_STATS_AE] = { sizeof(struct vfe170_stats_grid) },
		[VFE170_STATS_HIST] = { sizeof(struct vfe170_stats_hist) },
		[VFE170_STATS_FOCUS] = { sizeof(struct vfe170_stats_focus) },
		[VFE170_STATS_SHADING] = { sizeof(struct vfe170_stats_shading) },
		[VFE170_STATS_COLOR_HIST] = { sizeof(struct vfe170_stats_color_hist) },
		[VFE170_STATS_ROW] = { sizeof(struct vfe170_stats_row) },
	};
	struct v4l2_isp_buffer *data = buf->vaddr;
	struct isp_stats_layout *layout = (void *)data->data;
	unsigned int i;

	v4l2_isp_stats_init_buffer(data, V4L2_ISP_VERSION_V1);
	for (i = 0; i < ARRAY_SIZE(info); i++)
		v4l2_isp_stats_init_block(isp->vfe->camss->dev, data, info,
					  ARRAY_SIZE(info), i,
					  VFE170_STATS_MAX_SIZE);

	layout->awb.grid = buf->setup.grid[VFE170_STATS_AWB];
	layout->ae.grid = buf->setup.grid[VFE170_STATS_AE];
	layout->ae.header.flags = buf->setup.ae_flags;
	layout->hist.config = buf->setup.hist;
	layout->focus.num_regions = buf->setup.num_focus;
	layout->shading.grid = buf->setup.shading;
	layout->color_hist.config = buf->setup.color_hist;
	layout->row.config = buf->setup.row;
}

/* -----------------------------------------------------------------------------
 * Interrupts
 */

u32 vfe170_isp_sequence(struct vfe_device *vfe)
{
	return vfe->isp->sequence;
}

/*
 * vfe170_isp_isr_stats_done - Process finished statistics
 * @vfe: VFE device
 * @wms: Write masters that have finished
 */
void vfe170_isp_isr_stats_done(struct vfe_device *vfe, u32 wms)
{
	struct vfe170_isp *isp = vfe->isp;
	struct isp_stats_buffer *ready = NULL;
	unsigned int i, slot;

	spin_lock(&vfe->output_lock);

	for (i = 0; i < ARRAY_SIZE(isp_stats_outputs); i++) {
		if (!(wms & BIT(isp_stats_outputs[i].wm)))
			continue;

		for (slot = 0; slot < ISP_STATS_ACTIVE; slot++) {
			struct isp_stats_buffer *buf = isp->active[slot];

			if (buf && !(buf->done & BIT(i))) {
				buf->done |= BIT(i);
				break;
			}
		}
	}

	if (isp->active[0] && isp->active[0]->done == ISP_STATS_ALL) {
		ready = isp->active[0];
		isp->active[0] = isp->active[1];
		isp->active[1] = NULL;
		if (isp->active[0] &&
		    isp_before(isp->sequence + 1, isp->active[0]->frame))
			isp->active[0]->frame = isp->sequence + 1;

		if (isp->resync) {
			/* The parts may be of different frames */
			list_add_tail(&ready->queue, &isp->stats.pending);
			ready = NULL;
			isp->resync = isp->active[0];
		} else {
			ready->setup = isp->setup;
			ready->vb.sequence = isp->sequence;
			ready->vb.vb2_buf.timestamp = ktime_get_ns();
		}

		/* Otherwise the next frame does it, see vfe170_isp_isr_epoch() */
		if (isp->streaming && !isp_frame_is_over(isp))
			isp_stats_fill(isp);
		else if (!isp->streaming && !isp->active[0])
			complete(&isp->drained);
	}

	spin_unlock(&vfe->output_lock);

	if (ready)
		vb2_buffer_done(&ready->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

static void isp_read_starts(struct vfe170_isp *isp, u32 *last, u32 *previous)
{
	struct vfe_device *vfe = isp->vfe;
	struct csid_device *csid = &vfe->camss->csid[vfe->id];

	csid->res->hw_ops->pix_frame_starts(csid, last, previous);
}

/*
 * A late interrupt may stand for the starts of more than one frame. The CSID
 * keeps the time of the last two.
 */
static u32 isp_count_starts(struct vfe170_isp *isp)
{
	u32 start = isp->frame_start;
	bool valid = isp->frame_start_valid;
	u32 previous;

	isp_read_starts(isp, &isp->frame_start, &previous);
	isp->frame_start_valid = true;
	if (!valid || previous == start || isp->frame_start == start ||
	    isp->frame_start == previous)
		return 1;

	return max(DIV_ROUND_CLOSEST(isp->frame_start - start,
				     isp->frame_start - previous), 2);
}

/*
 * vfe170_isp_isr_sof - Process the start of a frame
 * @vfe: VFE device
 */
void vfe170_isp_isr_sof(struct vfe_device *vfe)
{
	struct vfe170_isp *isp = vfe->isp;
	struct v4l2_event event = {
		.type = V4L2_EVENT_FRAME_SYNC,
	};

	spin_lock(&vfe->output_lock);
	if (!isp->starts) {
		/* Processed together with the end of the frame */
		spin_unlock(&vfe->output_lock);
		return;
	}
	isp->sequence += isp->starts;
	isp->starts = 0;
	isp->frame_started = true;
	isp->setup = isp->next_setup;
	event.u.frame_sync.frame_sequence = isp->sequence;
	spin_unlock(&vfe->output_lock);

	v4l2_event_queue(isp->line->subdev.devnode, &event);
}

static void isp_set_starts(struct vfe170_isp *isp, u32 starts)
{
	spin_lock(&isp->vfe->output_lock);
	isp->starts = starts;
	spin_unlock(&isp->vfe->output_lock);
}

/*
 * vfe170_isp_isr_frame - Process the start and the end of frames
 * @vfe: VFE device
 * @sof: There is a start of frame interrupt
 * @eof: There is an end of frame interrupt
 * @epoch: There is an epoch interrupt
 *
 * To be called before the interrupt status is cleared, and before the images
 * and statistics are processed that are complete. If the start of the frame
 * that ends has not been seen yet, process it at once, they belong to it.
 *
 * If the interrupt is late, the end of a frame and the epoch of the next one
 * come together. With no start left, or if so much time has passed that the
 * next frame has ended as well, the epoch is of a frame that is over. That
 * takes longer than two times the time from the epoch to the end.
 */
void vfe170_isp_isr_frame(struct vfe_device *vfe, bool sof, bool eof, bool epoch)
{
	struct vfe170_isp *isp = vfe->isp;
	s64 time = ktime_us_delta(ktime_get(), isp->epoch_time);
	u32 starts = sof ? isp_count_starts(isp) : 0;
	bool late = starts && eof && !isp->frame_started;

	if (late) {
		isp_set_starts(isp, 1);
		vfe170_isp_isr_sof(vfe);
		starts--;
	}
	isp_set_starts(isp, starts);

	if (!eof)
		return;

	if (epoch)
		isp->frame_ended = !starts || (!late && starts == 1 &&
					       time >= 2 * isp->epoch_to_eof);
	else if (!isp->epoch_to_eof)
		isp->epoch_to_eof = time;
	else
		isp->epoch_to_eof += (time - isp->epoch_to_eof) >> 3;

	isp->frame_started = false;
	WRITE_ONCE(isp->frame_over, true);

	/* Set the flag before the status is cleared */
	wmb();
}

/*
 * vfe170_isp_isr_epoch - Process the first lines of a frame
 * @vfe: VFE device
 *
 * The registers written during the last frame have been taken over by now.
 */
void vfe170_isp_isr_epoch(struct vfe_device *vfe)
{
	struct vfe170_isp *isp = vfe->isp;
	u32 previous;

	isp->epoch_time = ktime_get();
	/* The time stamp may have been late for the start of the frame */
	isp_read_starts(isp, &isp->frame_start, &previous);

	spin_lock(&vfe->output_lock);
	if (!isp->frame_ended)
		WRITE_ONCE(isp->frame_over, false);
	isp->frame_ended = false;
	isp->bank_free = true;
	isp_stats_recover(isp);
	isp_recover_output(isp, &vfe->line[VFE_LINE_PIX]);
	isp_recover_output(isp, &vfe->line[VFE_LINE_VIEW]);
	if (!isp_frame_is_over(isp)) {
		vfe_fill_output(&vfe->line[VFE_LINE_PIX]);
		vfe_fill_output(&vfe->line[VFE_LINE_VIEW]);
		if (isp->streaming)
			isp_stats_fill(isp);
		/*
		 * Not only with something new: a composite group does not report
		 * the end of a frame that started without a register update if
		 * there is none until then. If the next frame starts without one
		 * as well, all later reports of the group come a frame late.
		 */
		vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);
	}
	if (isp->streaming && (isp->params_ready || isp_first_params(isp)))
		kthread_queue_work(isp->worker, &isp->params_work);
	spin_unlock(&vfe->output_lock);
}

/* -----------------------------------------------------------------------------
 * Start and stop
 */

static u32 isp_scaler_phase_cfg(u32 in_dim, u32 out_dim)
{
	u32 reso;
	u64 step;

	/* More fractional bits for smaller ratios */
	if (in_dim < 4 * out_dim)
		reso = 3;
	else if (in_dim < 8 * out_dim)
		reso = 2;
	else if (in_dim < 16 * out_dim)
		reso = 1;
	else
		reso = 0;

	step = div_u64((u64)in_dim << (reso + 14), out_dim);
	return (reso << 28) | ((u32)step & 0x0fffffff);
}

static void isp_scale_dim(struct vfe170_isp *isp, u32 reg, u32 in, u32 out)
{
	isp_write(isp, reg + SCALE_SIZE, FIELD_PREP(SCALE_SIZE_IN, in - 1) |
		  FIELD_PREP(SCALE_SIZE_OUT, out - 1));
	isp_write(isp, reg + SCALE_PHASE, isp_scaler_phase_cfg(in, out));
	isp_write(isp, reg + SCALE_STRIPE_0, 0);
	isp_write(isp, reg + SCALE_STRIPE_1, 0);
	isp_write(isp, reg + SCALE_PAD, in - 1);
}

/* Scale luma, and chroma to half the size */
static void isp_scale(struct vfe170_isp *isp, u32 base,
		      const struct v4l2_mbus_framefmt *in,
		      const struct v4l2_rect *out)
{
	unsigned int i;

	for (i = 0; i < 2; i++) {
		u32 reg = base + i * SCALE_CHROMA;

		isp_write(isp, reg + SCALE_CFG, SCALE_CFG_H_EN | SCALE_CFG_V_EN);
		isp_scale_dim(isp, reg + SCALE_H, in->width, out->width >> i);
		isp_scale_dim(isp, reg + SCALE_V, in->height, out->height >> i);
	}
}

static void isp_decode_bayer(u32 mbus_code, u32 *pattern, u32 *demux_even,
			     u32 *demux_odd)
{
	switch (mbus_code) {
	case MEDIA_BUS_FMT_SRGGB8_1X8:
	case MEDIA_BUS_FMT_SRGGB10_1X10:
	case MEDIA_BUS_FMT_SRGGB12_1X12:
		*pattern = CFG_PIXEL_PATTERN_RGRGRG;
		*demux_even = 0x000000c9;
		*demux_odd = 0x000000ac;
		break;
	case MEDIA_BUS_FMT_SGRBG8_1X8:
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SGRBG12_1X12:
		*pattern = CFG_PIXEL_PATTERN_GRGRGR;
		*demux_even = 0x0000009c;
		*demux_odd = 0x000000ca;
		break;
	case MEDIA_BUS_FMT_SGBRG8_1X8:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	case MEDIA_BUS_FMT_SGBRG12_1X12:
		*pattern = CFG_PIXEL_PATTERN_GBGBGB;
		*demux_even = 0x000000ac;
		*demux_odd = 0x000000c9;
		break;
	case MEDIA_BUS_FMT_SBGGR8_1X8:
	case MEDIA_BUS_FMT_SBGGR10_1X10:
	case MEDIA_BUS_FMT_SBGGR12_1X12:
	default:
		*pattern = CFG_PIXEL_PATTERN_BGBGBG;
		*demux_even = 0x000000ca;
		*demux_odd = 0x0000009c;
		break;
	}
}

static u32 isp_format(struct vfe170_isp *isp)
{
	return isp->line->video_out.active_fmt.fmt.pix_mp.pixelformat;
}

/* Crop luma, or chroma: Cb and Cr take turns in a line, half as many lines */
static void isp_write_crop(struct vfe170_isp *isp, u32 reg,
			   const struct v4l2_rect *crop, bool chroma)
{
	isp_write(isp, reg + CROP_LINE,
		  FIELD_PREP(CROP_FIRST, crop->top >> chroma) |
		  FIELD_PREP(CROP_LAST,
			     ((crop->top + crop->height) >> chroma) - 1));
	isp_write(isp, reg + CROP_PIXEL,
		  FIELD_PREP(CROP_FIRST, crop->left) |
		  FIELD_PREP(CROP_LAST, crop->left + crop->width - 1));
}

/* Crop the image, round and clamp it to the bits that are written */
static void isp_crop(struct vfe170_isp *isp, u32 base, const struct v4l2_rect *crop,
		     unsigned int bits)
{
	unsigned int i;

	for (i = 0; i < 2; i++) {
		u32 reg = base + i * OUT_CHROMA;

		isp_write(isp, reg + OUT_CFG, OUT_CFG_VAL);
		isp_write_crop(isp, reg + OUT_CROP, crop, i);
		isp_write(isp, reg + OUT_CLAMP,
			  FIELD_PREP(OUT_CLAMP_MAX, BIT(bits) - 1));
		isp_write(isp, reg + OUT_ROUND, OUT_ROUND_FIXED |
			  FIELD_PREP(OUT_ROUND_DROP_BITS, 10 - bits) |
			  (i ? OUT_ROUND_CHROMA : 0));
	}
}

static u32 isp_output_enable_bits(struct vfe170_isp *isp, struct vfe_line *line)
{
	if (line->id == VFE_LINE_VIEW)
		return ZOOM_EN_SCALE_VIEW;

	if (isp_format(isp) == V4L2_PIX_FMT_QCOM_P010_DS)
		return ZOOM_EN_SCALE_FULL | ZOOM_EN_DS_IN_CROP |
		       ZOOM_EN_DS(0) | ZOOM_EN_DS(1);

	return ZOOM_EN_SCALE_FULL;
}

static void isp_configure_output(struct vfe170_isp *isp, struct vfe_line *line)
{
	const struct v4l2_rect *crop = &line->crop;
	struct titan_reduced_image reduced[TITAN_PYRAMID_REDUCED];
	u32 height = crop->height;
	unsigned int i;

	if (line->id == VFE_LINE_VIEW) {
		isp_scale(isp, VFE_VIEW_SCALE, isp_input(isp), &line->compose);
		isp_crop(isp, VFE_VIEW_OUT, crop, 8);
		return;
	}

	isp_scale(isp, VFE_FULL_SCALE, isp_input(isp), &line->compose);

	if (isp_format(isp) == V4L2_PIX_FMT_NV12 ||
	    isp_format(isp) == V4L2_PIX_FMT_NV21) {
		isp_crop(isp, VFE_FULL_OUT, crop, 8);
		return;
	}

	isp_crop(isp, VFE_FULL_OUT, crop, 10);
	if (isp_format(isp) != V4L2_PIX_FMT_QCOM_P010_DS)
		return;

	/*
	 * The crop above does not apply to the reduced images. They get the
	 * scaled image as well and need the same crop in front of them, with
	 * more columns than they expect the output stops.
	 */
	isp_write_crop(isp, VFE_DS_IN_CROP, crop, false);
	isp_write_crop(isp, VFE_DS_IN_CROP + OUT_CHROMA, crop, true);

	/* Each reduced image is made from the next larger one */
	titan_pyramid_layout(crop->width, crop->height, 0, reduced);
	for (i = 0; i < TITAN_PYRAMID_REDUCED; i++) {
		const struct v4l2_rect all = {
			.width = reduced[i].width,
			.height = reduced[i].height,
		};

		isp_write(isp, VFE_DS_Y_CFG(i), DS_CFG_FIXED(i) |
			  FIELD_PREP(DS_CFG_HEIGHT, height));
		isp_write(isp, VFE_DS_COEFF(i), DS_COEFF_VAL);
		isp_write(isp, VFE_DS_C_CFG(i), DS_CFG_FIXED(i) |
			  FIELD_PREP(DS_CFG_HEIGHT, height / 2));
		isp_write(isp, VFE_DS_PACKER_CFG(i), DS_CFG_FIXED(i));
		isp_crop(isp, VFE_DS_OUT(i), &all, 10);
		height = reduced[i].height;
	}
}

static void isp_configure(struct vfe170_isp *isp, struct vfe_line *line)
{
	const struct v4l2_mbus_framefmt *sink = isp_input(isp);
	u32 pattern, demux_even, demux_odd;
	unsigned int i;

	isp_decode_bayer(sink->code, &pattern, &demux_even, &demux_odd);

	/* The LUTs can only be written with the clocks of their blocks on */
	isp_write(isp, VFE_MODULE_LENS_CGC_OVERRIDE, ~0);
	isp_write(isp, VFE_MODULE_STATS_CGC_OVERRIDE, ~0);
	isp_write(isp, VFE_MODULE_COLOR_CGC_OVERRIDE, ~0);
	isp_write(isp, VFE_MODULE_ZOOM_CGC_OVERRIDE, ~0);
	isp_write(isp, VFE_MODULE_BUS_CGC_OVERRIDE, ~0);

	/* Make sure that the clocks are on before the blocks are set up */
	wmb();

	isp->color_en = COLOR_EN_COLOR_CORRECT | COLOR_EN_RGB_LUT;
	isp->lens_en = LENS_EN_BLACK | LENS_EN_DEMUX | LENS_EN_DEMOSAIC |
		       LENS_EN_BLACK_LEVEL;
	isp_write(isp, VFE_MODULE_LENS_EN, isp->lens_en);
	isp_write(isp, VFE_MODULE_STATS_EN, STATS_EN_AWB_BG | STATS_EN_HDR_BE |
		  STATS_EN_BHIST | STATS_EN_BF | STATS_EN_TINTLESS_BG |
		  STATS_EN_HDR_BHIST | STATS_EN_RS);
	isp_write(isp, VFE_MODULE_COLOR_EN, isp->color_en);
	isp->zoom_en = ZOOM_EN_CST | isp_output_enable_bits(isp, line);
	isp_write(isp, VFE_MODULE_ZOOM_EN, isp->zoom_en);
	isp_write(isp, VFE_CORE_CFG, pattern);
	isp_write(isp, VFE_DSP_TO_SEL, 0);

	/* CAMIF */
	isp_write(isp, VFE_CAMIF_CMD, CMD_CLEAR_CAMIF_STATUS);
	isp_write(isp, VFE_CAMIF_CFG,
		  CFG_VFE_OUTPUT_EN | CFG_BUS_OUTPUT_EN | CFG_RAW_CROP_EN);
	isp_write(isp, VFE_CAMIF_LINE_SKIP_PATTERN, 0);
	isp_write(isp, VFE_CAMIF_PIXEL_SKIP_PATTERN, 0);
	isp_write(isp, VFE_CAMIF_SKIP_PERIOD, 0xf0f);
	isp_write(isp, VFE_CAMIF_IRQ_SUBSAMPLE_PATTERN, 1);
	isp_write(isp, VFE_CAMIF_EPOCH_IRQ, ISP_EPOCH_LINE << 16 | ISP_EPOCH_LINE);
	isp_write(isp, VFE_CAMIF_RAW_CROP_WIDTH_CFG, 0);
	isp_write(isp, VFE_CAMIF_RAW_CROP_HEIGHT_CFG, 0);

	/* Fixed part of the blocks set up by the parameters */
	isp_write(isp, VFE_DEMUX_CFG, 1);
	isp_write(isp, VFE_DEMUX_EVEN_CFG, demux_even);
	isp_write(isp, VFE_DEMUX_ODD_CFG, demux_odd);
	isp_write(isp, VFE_BLACK_LEVEL_THR_0, 0);
	isp_write(isp, VFE_BLACK_LEVEL_THR_1, 0);
	isp_write(isp, VFE_DEMOSAIC_CFG, 0x100);
	isp_write(isp, VFE_WB_OFFSET_0, 0);
	isp_write(isp, VFE_WB_OFFSET_1, 0);
	isp_write(isp, VFE_DEMOSAIC_CLASSIFIER_CFG, 0x8000);
	isp_write(isp, VFE_DEMOSAIC_INTERP_CFG, 0x8000066);
	for (i = 0; i < 6; i++)
		isp_write(isp, VFE_STATS_BF_SCALE(i), 0);

	isp_configure_output(isp, line);
}

/* Turn on another output of the running pipeline from the next frame on */
static int isp_add_output(struct vfe170_isp *isp, struct vfe_line *line)
{
	const struct v4l2_mbus_framefmt *sink = &line->fmt[MSM_VFE_PAD_SINK];
	unsigned long flags;

	if (sink->width != isp->input.width ||
	    sink->height != isp->input.height || sink->code != isp->input.code)
		return -EPIPE;

	isp_configure_output(isp, line);

	spin_lock_irqsave(&isp->vfe->output_lock, flags);
	isp->outputs |= BIT(line->id);
	isp->zoom_en |= isp_output_enable_bits(isp, line);
	isp_write(isp, VFE_MODULE_ZOOM_EN, isp->zoom_en);
	isp->vfe->res->hw_ops->reg_update(isp->vfe, line->id);
	spin_unlock_irqrestore(&isp->vfe->output_lock, flags);

	return 0;
}

/*
 * vfe170_isp_start - Set up the pipeline for a new stream
 * @line: Line of one of the outputs
 *
 * The first output starts the pipeline with neutral settings, or the last ones
 * after a system sleep, and the first parameters queued so far.
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe170_isp_start(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct vfe170_isp *isp = vfe->isp;
	u32 sequence = line->video_out.sequence;
	enum isp_block_state last[ISP_NUM_BLOCKS];
	struct isp_params_buffer *buf;
	unsigned long flags;
	unsigned int i;

	if (isp->outputs)
		return isp_add_output(isp, line);

	mutex_lock(&isp->apply_lock);

	spin_lock_irqsave(&vfe->output_lock, flags);
	isp->input = line->fmt[MSM_VFE_PAD_SINK];
	isp->outputs = BIT(line->id);
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	memcpy(last, isp->block_state, sizeof(last));

	isp->phase_map_valid = false;
	bitmap_zero(isp->reg_valid, ISP_NUM_REGS);
	bitmap_zero(isp->reg_dirty, ISP_NUM_REGS);
	memset(isp->block_state, 0, sizeof(isp->block_state));

	isp_configure(isp, line);
	for (i = 0; i < ARRAY_SIZE(isp_blocks); i++) {
		if (line->video_out.suspended && last[i] == ISP_BLOCK_PARAMS) {
			isp_blocks[i].apply(isp, isp->block_params[i]);
			isp->block_state[i] = ISP_BLOCK_PARAMS;
		} else {
			isp_apply_default(isp, i);
		}
	}

	spin_lock_irqsave(&vfe->output_lock, flags);
	buf = isp_first_params(isp);
	if (buf)
		list_del(&buf->queue);
	isp->params_buf = buf;
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	if (buf)
		isp_apply_params(isp, buf->config);

	spin_lock_irqsave(&vfe->output_lock, flags);

	isp->sequence = sequence - 1;
	isp->starts = 0;
	isp->frame_over = true;
	isp->frame_ended = false;
	isp->epoch_to_eof = 0;
	isp->frame_started = false;
	isp->frame_start_valid = false;
	reinit_completion(&isp->drained);
	isp_finish_params(isp, sequence);

	isp_stats_wm_start(isp);
	isp->streaming = true;
	isp_stats_fill(isp);

	/* Without any buffer yet, the first frame has to start all the same */
	vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);

	spin_unlock_irqrestore(&vfe->output_lock, flags);
	mutex_unlock(&isp->apply_lock);

	return 0;
}

/*
 * vfe170_isp_is_last - Check for the only output that is running
 * @line: Line of the output
 */
bool vfe170_isp_is_last(struct vfe_line *line)
{
	return READ_ONCE(to_vfe(line)->isp->outputs) == BIT(line->id);
}

/*
 * vfe170_isp_remove_output - Forget an output that does not run any more
 * @line: Line of the output
 *
 * The first output that starts after the last one has been removed sets up the
 * pipeline. Called with the output lock held.
 */
void vfe170_isp_remove_output(struct vfe_line *line)
{
	to_vfe(line)->isp->outputs &= ~BIT(line->id);
}

/*
 * vfe170_isp_disable - Turn off an output from the next frame on
 * @line: Line of the output
 *
 * The last one turns off the pipeline. Called with the output lock held.
 */
void vfe170_isp_disable(struct vfe_line *line)
{
	struct vfe170_isp *isp = to_vfe(line)->isp;
	unsigned int i;

	vfe170_isp_remove_output(line);
	if (isp->outputs) {
		isp->zoom_en &= ~isp_output_enable_bits(isp, line);
		isp_write(isp, VFE_MODULE_ZOOM_EN, isp->zoom_en);
		return;
	}

	for (i = 0; i < ARRAY_SIZE(isp_stats_outputs); i++)
		isp_write(isp, VFE_BUS_WM_CFG(isp_stats_outputs[i].wm), 0);

	isp_write(isp, VFE_CAMIF_CFG, 0);
	isp_write(isp, VFE_MODULE_LENS_EN, 0);
	isp_write(isp, VFE_MODULE_STATS_EN, 0);
	isp_write(isp, VFE_MODULE_COLOR_EN, 0);
	isp_write(isp, VFE_MODULE_ZOOM_EN, 0);
}

/*
 * vfe170_isp_drain - Stop feeding the hardware with parameters and buffers
 * @vfe: VFE device
 * @wait: Wait for the ones it already has
 */
void vfe170_isp_drain(struct vfe_device *vfe, bool wait)
{
	struct vfe170_isp *isp = vfe->isp;
	unsigned int timeout = wait ? vfe_drain_timeout(isp_running_line(isp)) : 0;
	unsigned long flags;
	u32 done = 0;
	u32 frames;
	bool busy;

	spin_lock_irqsave(&vfe->output_lock, flags);
	isp->streaming = false;
	busy = isp->active[0];
	if (busy)
		done = isp->active[0]->done;
	frames = isp->sequence;
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	/* Without streaming it is not queued again */
	kthread_cancel_work_sync(&isp->params_work);

	if (wait && busy &&
	    !wait_for_completion_timeout(&isp->drained,
					 msecs_to_jiffies(timeout))) {
		u32 now;

		spin_lock_irqsave(&vfe->output_lock, flags);
		now = isp->active[0] ? isp->active[0]->done : ISP_STATS_ALL;
		frames = isp->sequence - frames;
		spin_unlock_irqrestore(&vfe->output_lock, flags);

		dev_warn(vfe->camss->dev,
			 "VFE%u: statistics did not complete, got %#x and then %#x of %#lx in %u frames\n",
			 vfe->id, done, now, ISP_STATS_ALL, frames);
		vfe_abort(vfe);
	}
}

/*
 * vfe170_isp_stopped - Take back the buffers the hardware did not fill
 * @vfe: VFE device
 */
void vfe170_isp_stopped(struct vfe_device *vfe)
{
	struct vfe170_isp *isp = vfe->isp;
	unsigned long flags;

	spin_lock_irqsave(&vfe->output_lock, flags);
	isp_stats_take_back(isp);
	if (isp->params_buf)
		list_add(&isp->params_buf->queue, &isp->params.pending);
	isp->params_buf = NULL;
	isp->params_ready = false;
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

/* -----------------------------------------------------------------------------
 * Video nodes
 */

static struct isp_params_buffer *to_params_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct isp_params_buffer, vb);
}

static struct isp_stats_buffer *to_stats_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct isp_stats_buffer, vb);
}

static int isp_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			   unsigned int *num_planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct isp_node *node = vb2_get_drv_priv(q);

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < node->size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = node->size;

	return 0;
}

static int isp_params_buf_init(struct vb2_buffer *vb)
{
	struct isp_params_buffer *buf = to_params_buffer(vb);

	buf->config = kvmalloc(ISP_PARAMS_SIZE, GFP_KERNEL);

	return buf->config ? 0 : -ENOMEM;
}

static void isp_params_buf_cleanup(struct vb2_buffer *vb)
{
	kvfree(to_params_buffer(vb)->config);
}

static int isp_params_buf_prepare(struct vb2_buffer *vb)
{
	struct isp_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct isp_params_buffer *buf = to_params_buffer(vb);
	struct v4l2_isp_params_buffer *config = buf->config;
	struct device *dev = node->isp->vfe->camss->dev;
	const struct v4l2_isp_block_header *header;
	size_t offset;
	int ret;

	ret = v4l2_isp_params_validate_buffer_size(dev, vb, ISP_PARAMS_SIZE);
	if (ret)
		return ret;

	/* Check what is going to be used, userspace can still write its copy */
	memcpy(config, vb2_plane_vaddr(vb, 0), vb2_get_plane_payload(vb, 0));

	ret = v4l2_isp_params_validate_buffer(dev, vb, config, isp_params_info,
					      ARRAY_SIZE(isp_params_info));
	if (ret)
		return ret;

	for (offset = 0; offset < config->data_size; offset += header->size) {
		const struct isp_block *block;

		header = (const void *)&config->data[offset];
		block = &isp_blocks[header->type];

		if (!(header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) &&
		    block->fits && !block->fits(isp_input(node->isp), header)) {
			dev_dbg(dev, "ISP parameters of type %u do not fit the image size\n",
				header->type);
			return -EINVAL;
		}
	}

	return 0;
}

static void isp_params_buf_queue(struct vb2_buffer *vb)
{
	struct isp_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct vfe170_isp *isp = node->isp;
	spinlock_t *lock = &isp->vfe->output_lock;
	unsigned long flags;

	spin_lock_irqsave(lock, flags);
	list_add_tail(&to_params_buffer(vb)->queue, &node->pending);
	if (isp->streaming)
		kthread_queue_work(isp->worker, &isp->params_work);
	spin_unlock_irqrestore(lock, flags);
}

static void isp_params_stop_streaming(struct vb2_queue *q)
{
	struct isp_node *node = vb2_get_drv_priv(q);
	struct vfe170_isp *isp = node->isp;
	spinlock_t *lock = &isp->vfe->output_lock;
	struct isp_params_buffer *buf, *tmp;
	unsigned long flags;

	/* Do not take a buffer away while it is read */
	mutex_lock(&isp->apply_lock);
	spin_lock_irqsave(lock, flags);

	/* The parameters are used all the same if they wait for the next frame */
	if (isp->params_buf)
		vb2_buffer_done(&isp->params_buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	isp->params_buf = NULL;

	list_for_each_entry_safe(buf, tmp, &node->pending, queue) {
		list_del(&buf->queue);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}

	spin_unlock_irqrestore(lock, flags);
	mutex_unlock(&isp->apply_lock);
}

static const struct vb2_ops isp_params_queue_ops = {
	.queue_setup = isp_queue_setup,
	.buf_init = isp_params_buf_init,
	.buf_cleanup = isp_params_buf_cleanup,
	.buf_prepare = isp_params_buf_prepare,
	.buf_queue = isp_params_buf_queue,
	.stop_streaming = isp_params_stop_streaming,
};

static int isp_stats_buf_init(struct vb2_buffer *vb)
{
	struct isp_stats_buffer *buf = to_stats_buffer(vb);
	struct sg_table *sgt = vb2_dma_sg_plane_desc(vb, 0);

	buf->addr = sg_dma_address(sgt->sgl);
	buf->vaddr = vb2_plane_vaddr(vb, 0);

	return buf->vaddr ? 0 : -EINVAL;
}

static int isp_stats_buf_prepare(struct vb2_buffer *vb)
{
	if (vb2_plane_size(vb, 0) < ISP_STATS_SIZE)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, ISP_STATS_SIZE);

	return 0;
}

static void isp_stats_buf_finish(struct vb2_buffer *vb)
{
	struct isp_node *node = vb2_get_drv_priv(vb->vb2_queue);

	if (vb->state == VB2_BUF_STATE_DONE)
		isp_stats_finish(node->isp, to_stats_buffer(vb));
}

static void isp_stats_buf_queue(struct vb2_buffer *vb)
{
	struct isp_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct vfe170_isp *isp = node->isp;
	unsigned long flags;

	spin_lock_irqsave(&isp->vfe->output_lock, flags);
	list_add_tail(&to_stats_buffer(vb)->queue, &node->pending);
	/* Otherwise the next frame takes it, see vfe170_isp_isr_epoch() */
	if (isp->streaming && !isp_frame_is_over(isp))
		isp_stats_fill(isp);
	spin_unlock_irqrestore(&isp->vfe->output_lock, flags);
}

static bool isp_stats_idle(struct vfe170_isp *isp)
{
	unsigned long flags;
	bool idle;

	spin_lock_irqsave(&isp->vfe->output_lock, flags);
	idle = !isp->active[0];
	spin_unlock_irqrestore(&isp->vfe->output_lock, flags);

	return idle;
}

/* Whether the hardware does not get any more buffers */
static void isp_stats_set_stopping(struct vfe170_isp *isp, bool stopping)
{
	unsigned long flags;

	spin_lock_irqsave(&isp->vfe->output_lock, flags);
	isp->stopping = stopping;
	spin_unlock_irqrestore(&isp->vfe->output_lock, flags);
}

static void isp_stats_flush(struct isp_node *node)
{
	spinlock_t *lock = &node->isp->vfe->output_lock;
	struct isp_stats_buffer *buf, *tmp;
	unsigned long flags;
	LIST_HEAD(pending);

	spin_lock_irqsave(lock, flags);
	list_splice_init(&node->pending, &pending);
	spin_unlock_irqrestore(lock, flags);

	list_for_each_entry_safe(buf, tmp, &pending, queue) {
		list_del(&buf->queue);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
}

static void isp_stats_stop_streaming(struct vb2_queue *q)
{
	struct isp_node *node = vb2_get_drv_priv(q);
	struct vfe170_isp *isp = node->isp;
	bool idle;

	isp_stats_set_stopping(isp, true);
	isp_stats_flush(node);

	/* The image can go on, its next frames fill the buffers in use */
	if (!isp_stats_idle(isp) &&
	    read_poll_timeout(isp_stats_idle, idle, idle, 5000,
			      vfe_drain_timeout(isp_running_line(isp)) * USEC_PER_MSEC,
			      false, isp)) {
		dev_warn(isp->vfe->camss->dev,
			 "VFE%u: statistics did not complete\n", isp->vfe->id);
		vfe_abort(isp->vfe);
	}

	/* The interrupt handler may still have to return the last one */
	synchronize_irq(isp->vfe->irq);

	/* Some may have been taken back in between */
	isp_stats_flush(node);
	isp_stats_set_stopping(isp, false);
}

static const struct vb2_ops isp_stats_queue_ops = {
	.queue_setup = isp_queue_setup,
	.buf_init = isp_stats_buf_init,
	.buf_prepare = isp_stats_buf_prepare,
	.buf_finish = isp_stats_buf_finish,
	.buf_queue = isp_stats_buf_queue,
	.stop_streaming = isp_stats_stop_streaming,
};

static int isp_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "qcom-camss", sizeof(cap->driver));
	strscpy(cap->card, "Qualcomm Camera Subsystem", sizeof(cap->card));

	return 0;
}

static int isp_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct isp_node *node = video_drvdata(file);

	if (f->index || f->type != node->queue.type)
		return -EINVAL;

	f->pixelformat = node->format;

	return 0;
}

static int isp_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct isp_node *node = video_drvdata(file);

	if (f->type != node->queue.type)
		return -EINVAL;

	f->fmt.meta = (struct v4l2_meta_format) {
		.dataformat = node->format,
		.buffersize = node->size,
	};

	return 0;
}

static const struct v4l2_ioctl_ops isp_ioctl_ops = {
	.vidioc_querycap = isp_querycap,
	.vidioc_enum_fmt_meta_out = isp_enum_fmt,
	.vidioc_g_fmt_meta_out = isp_g_fmt,
	.vidioc_s_fmt_meta_out = isp_g_fmt,
	.vidioc_try_fmt_meta_out = isp_g_fmt,
	.vidioc_enum_fmt_meta_cap = isp_enum_fmt,
	.vidioc_g_fmt_meta_cap = isp_g_fmt,
	.vidioc_s_fmt_meta_cap = isp_g_fmt,
	.vidioc_try_fmt_meta_cap = isp_g_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations isp_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = video_ioctl2,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

/* There is only one format */
static int isp_link_validate(struct media_link *link)
{
	return 0;
}

static const struct media_entity_operations isp_media_ops = {
	.link_validate = isp_link_validate,
};

static void isp_node_release(struct video_device *vdev)
{
	struct isp_node *node = video_get_drvdata(vdev);
	struct camss *camss = node->isp->vfe->camss;

	media_entity_cleanup(&vdev->entity);
	mutex_destroy(&node->lock);

	if (atomic_dec_and_test(&camss->ref_count))
		camss_delete(camss);
}

static int isp_node_register(struct vfe170_isp *isp, struct isp_node *node,
			     const char *name, struct v4l2_device *v4l2_dev)
{
	struct camss *camss = isp->vfe->camss;
	struct video_device *vdev = &node->vdev;
	struct vb2_queue *q = &node->queue;
	bool output = node == &isp->params;
	struct media_entity *pix = &isp->line->subdev.entity;
	int ret;

	node->isp = isp;
	mutex_init(&node->lock);
	INIT_LIST_HEAD(&node->pending);

	q->type = output ? V4L2_BUF_TYPE_META_OUTPUT : V4L2_BUF_TYPE_META_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = node;
	q->lock = &node->lock;
	q->dev = camss->dev;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	if (output) {
		q->ops = &isp_params_queue_ops;
		q->mem_ops = &vb2_vmalloc_memops;
		q->buf_struct_size = sizeof(struct isp_params_buffer);
	} else {
		q->ops = &isp_stats_queue_ops;
		q->mem_ops = &vb2_dma_sg_memops;
		q->buf_struct_size = sizeof(struct isp_stats_buffer);
	}
	ret = vb2_queue_init(q);
	if (ret)
		goto error_mutex;

	node->pad.flags = output ? MEDIA_PAD_FL_SOURCE : MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &node->pad);
	if (ret)
		goto error_mutex;

	snprintf(vdev->name, sizeof(vdev->name), "msm_vfe%u_pix_%s",
		 isp->vfe->id, name);
	vdev->entity.ops = &isp_media_ops;
	vdev->fops = &isp_fops;
	vdev->ioctl_ops = &isp_ioctl_ops;
	vdev->release = isp_node_release;
	vdev->v4l2_dev = v4l2_dev;
	vdev->vfl_dir = output ? VFL_DIR_TX : VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_IO_MC |
			    (output ? V4L2_CAP_META_OUTPUT : V4L2_CAP_META_CAPTURE);
	vdev->queue = q;
	vdev->lock = &node->lock;
	video_set_drvdata(vdev, node);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto error_entity;

	atomic_inc(&camss->ref_count);

	if (output)
		ret = media_create_pad_link(&vdev->entity, 0, pix,
					    MSM_VFE_PAD_PARAMS, 0);
	else
		ret = media_create_pad_link(pix, MSM_VFE_PAD_STATS,
					    &vdev->entity, 0, 0);
	if (ret)
		vb2_video_unregister_device(vdev);

	return ret;

error_entity:
	media_entity_cleanup(&vdev->entity);
error_mutex:
	mutex_destroy(&node->lock);

	return ret;
}

/*
 * vfe170_isp_register - Register the nodes for parameters and statistics
 * @vfe: VFE device
 * @v4l2_dev: V4L2 device
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe170_isp_register(struct vfe_device *vfe, struct v4l2_device *v4l2_dev)
{
	struct device *dev = vfe->camss->dev;
	struct vfe170_isp *isp;
	unsigned int i;
	int ret;

	isp = devm_kzalloc(dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;

	for (i = 0; i < ISP_NUM_BLOCKS; i++) {
		isp->block_params[i] = devm_kzalloc(dev, isp_params_info[i].size,
						    GFP_KERNEL);
		if (!isp->block_params[i])
			return -ENOMEM;
	}

	isp->vfe = vfe;
	isp->line = &vfe->line[VFE_LINE_PIX];
	init_completion(&isp->drained);
	mutex_init(&isp->apply_lock);
	kthread_init_work(&isp->params_work, isp_params_work);

	isp->worker = kthread_run_worker(0, "vfe%u-isp", vfe->id);
	if (IS_ERR(isp->worker))
		return dev_err_probe(dev, PTR_ERR(isp->worker),
				     "Failed to start the ISP thread\n");
	sched_set_fifo(isp->worker->task);

	isp->params.format = V4L2_META_FMT_QCOM_VFE170_PARAMS;
	isp->params.size = ISP_PARAMS_SIZE;
	ret = isp_node_register(isp, &isp->params, "params", v4l2_dev);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to register ISP parameters\n");
		goto error_worker;
	}

	isp->stats.format = V4L2_META_FMT_QCOM_VFE170_STATS;
	isp->stats.size = ISP_STATS_SIZE;
	ret = isp_node_register(isp, &isp->stats, "stats", v4l2_dev);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to register ISP statistics\n");
		goto error_params;
	}

	vfe->isp = isp;

	return 0;

error_params:
	vb2_video_unregister_device(&isp->params.vdev);
error_worker:
	kthread_destroy_worker(isp->worker);

	return ret;
}

void vfe170_isp_unregister(struct vfe_device *vfe)
{
	struct vfe170_isp *isp = vfe->isp;

	if (!isp)
		return;

	vb2_video_unregister_device(&isp->params.vdev);
	vb2_video_unregister_device(&isp->stats.vdev);
	kthread_destroy_worker(isp->worker);
}
