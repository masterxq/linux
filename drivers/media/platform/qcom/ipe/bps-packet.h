/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm Titan 170 BPS - packet that describes a frame to the firmware */

#ifndef __QCOM_BPS_PACKET_H__
#define __QCOM_BPS_PACKET_H__

#include "bps-fw.h"
#include "ipe-packet.h"

/* Registers and tables of all blocks for one frame */
#define BPS_PACKET_COMMANDS	512
#define BPS_PACKET_TABLES	2048

/* One program for all registers and one for the tables of each block */
#define BPS_PACKET_PROGRAMS	(1 + BPS_NUM_PROGS)

struct bps_packet {
	struct bps_fw_frame frame;
	struct bps_fw_settings settings;
	struct {
		struct ipe_fw_program_list head;
		struct ipe_fw_program programs[BPS_PACKET_PROGRAMS];
	} list;
	__le32 commands[BPS_PACKET_COMMANDS] __aligned(64);
	__le32 tables[BPS_PACKET_TABLES] __aligned(64);
	struct bps_fw_stripes stripes __aligned(64);
};

/* Memory of a frame, all addresses belong to the domain of the processor */
struct bps_packet_memory {
	u32 packet;
	u32 programs;
	u32 programs_size;
	u32 images[BPS_NUM_IMAGES];
};

void bps_packet_config_io(struct bps_fw_config_io *io,
			  const struct ipe_image_format *images,
			  enum bps_bayer_order order);
size_t bps_packet_size(const struct bps_fw_config_io *io);
void bps_packet_init(struct bps_packet *p);
int bps_packet_finish(struct bps_packet *p, const struct bps_fw_config_io *io,
		      const struct bps_packet_memory *mem, u32 request);

#endif
