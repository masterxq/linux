/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm Titan 170 IPE - packet that describes a frame to the firmware */

#ifndef __QCOM_IPE_PACKET_H__
#define __QCOM_IPE_PACKET_H__

#include "ipe-fw.h"

struct ipe_stripe_work;

#define IPE_NUM_PLANES		2

/* Format of an image, not used if the format is 0 */
struct ipe_image_format {
	/* enum ipe_format, or enum bps_format for the input of the BPS */
	unsigned int format;
	unsigned int width;
	unsigned int height;
	unsigned int stride;
	/* Distance of the chroma plane in lines */
	unsigned int lines;
};

/* Registers and tables of all blocks for one frame */
#define IPE_PACKET_COMMANDS	4096
#define IPE_PACKET_TABLES	8192

/* Program lists of the blocks with a program of their own */
struct ipe_packet_list {
	struct ipe_fw_program_list head;
	struct ipe_fw_program programs[6];
};

struct ipe_packet_lists {
	struct ipe_packet_list pre_ltm;
	struct ipe_packet_list post_ltm;
	struct ipe_packet_list anr[IPE_NUM_STAGES];
	struct ipe_packet_list tf[IPE_NUM_STAGES];
	struct ipe_packet_list warp[2];
};

struct ipe_packet {
	struct ipe_fw_frame frame;
	struct ipe_fw_settings settings;
	struct ipe_packet_lists lists;
	__le32 commands[IPE_PACKET_COMMANDS] __aligned(64);
	__le32 tables[IPE_PACKET_TABLES] __aligned(64);
	struct ipe_fw_stripes stripes __aligned(64);
};

/* Memory of a frame, all addresses belong to the domain of the processor */
struct ipe_packet_memory {
	u32 packet;
	u32 scratch;
	u32 scratch_size;
	u32 programs;
	u32 programs_size;
	u32 images[IPE_NUM_IMAGES];
};

void ipe_packet_image(struct ipe_fw_image *image,
		      const struct ipe_image_format *format);
void ipe_packet_buffer(struct ipe_fw_buffer *buffer,
		       const struct ipe_fw_image *image, u32 addr);
void ipe_packet_config_io(struct ipe_fw_config_io *io,
			  const struct ipe_image_format *images);
size_t ipe_packet_size(const struct ipe_fw_config_io *io);
void ipe_packet_init(struct ipe_packet *p, const struct ipe_fw_config_io *io);
int ipe_packet_finish(struct ipe_packet *p, struct ipe_stripe_work *work,
		      const struct ipe_fw_config_io *io,
		      const struct ipe_packet_memory *mem,
		      unsigned int num_cores, u32 request);

#endif
