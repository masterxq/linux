/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Messages to the audio tasks of the MT6785 HiFi3 firmware
 */
#ifndef _MT6785_DSP_LINK_H_
#define _MT6785_DSP_LINK_H_

#include <linux/completion.h>
#include <linux/remoteproc/mt6785-adsp.h>
#include <linux/spinlock.h>
#include <linux/types.h>

/* tasks of the firmware */
enum mt6785_dsp_scene {
	MT6785_DSP_PLAYBACK = 9,
	MT6785_DSP_CALL_FINAL = 14,
	MT6785_DSP_CONTROLLER = 26,
	MT6785_DSP_DAEMON = 28,
	MT6785_DSP_SCENES = 31,
};

enum mt6785_dsp_msg_id {
	MT6785_DSP_OPEN = 1,
	MT6785_DSP_CLOSE = 2,
	MT6785_DSP_PREPARE = 3,
	MT6785_DSP_HW_PARAMS = 4,
	MT6785_DSP_SHARE_TO_DSP = 5,
	MT6785_DSP_SHARE_TO_HOST = 6,
	MT6785_DSP_CORE_MEMORY = 7,
	MT6785_DSP_HW_FREE = 9,
	MT6785_DSP_START = 15,
	MT6785_DSP_STOP = 16,
	MT6785_DSP_PROCESS_INIT = 21,
	MT6785_DSP_PROCESS_DEINIT = 22,
	MT6785_DSP_TASK_INIT = 25,
	MT6785_DSP_RECORD = 0x100,	/* debug copy of the sound, param1: on or off */
	/* memory interfaces of a task */
	MT6785_DSP_MEMIF_HW_PARAMS = 0x201,
	MT6785_DSP_MEMIF_HW_FREE = 0x202,
	MT6785_DSP_MEMIF_PREPARE = 0x203,
	/* processing library of a task */
	MT6785_DSP_SET_BUFFER = 0x204,
	MT6785_DSP_GET_BUFFER = 0x205,
	/* controller */
	MT6785_DSP_LIBRARY_TABLE = 0xada0,
	MT6785_DSP_DMA_INIT = 0xadd0,
	MT6785_DSP_DMA_UPDATE = 0xadd1,
};

enum mt6785_dsp_ack {
	MT6785_DSP_ACK_NONE = 0,	/* queued, no answer */
	MT6785_DSP_ACK_REQUEST = 1,	/* queued, answered when done */
	MT6785_DSP_ACK_REPLY = 2,
	MT6785_DSP_ACK_DIRECT = 3,	/* handled at once, no answer */
};

/* Header of every message; all fields are little endian like both processors. */
struct mt6785_dsp_msg {
	u16 magic;
	u8 scene;
	u8 layers;
	u8 data_type;
	u8 ack_type;
	u16 id;
	u32 param1;
	u32 param2;
};

/* Description of a ring that a task reads or writes. */
struct mt6785_dsp_pcm {
	u64 base;
	u64 end;
	u64 read;
	u64 write;
	u64 size;
	u64 filled;
	u32 format;		/* SNDRV_PCM_FORMAT_* */
	u32 rate;
	u32 channels;
	u32 direction;
	u32 start_threshold;	/* frames */
	u32 stop_threshold;
	u32 period_size;
	u32 period_count;
	u32 is_memif;
	u32 memif;
	u32 irq;
	u32 in_dram;
	u32 counter;
	u32 ignore_irq;
};

static_assert(sizeof(struct mt6785_dsp_msg) == 16);
static_assert(sizeof(struct mt6785_dsp_pcm) == 104);

struct mt6785_dsp_link;

struct mt6785_dsp_link_ops {
	/* The core died or an answer is missing: the session is lost. Interrupt context. */
	void (*lost)(void *priv);
	/* A message was sent (@received false) or came in. Any context. */
	void (*trace)(void *priv, const struct mt6785_dsp_msg *msg, bool received);
};

struct mt6785_dsp_link {
	struct device *dev;
	struct mt6785_adsp *adsp;
	const struct mt6785_dsp_link_ops *ops;
	void *priv;
	bool client;
	bool requested;

	/* shared memory */
	u8 *mem;
	dma_addr_t addr;
	size_t size;

	/* the core start the tasks were set up for */
	u32 boots;

	spinlock_t lock;		/* fields below, against the interrupt */
	struct completion answered;
	struct mt6785_dsp_msg answer;
	u32 answer_data[4];
	bool waiting;
	bool lost;
	u32 unexpected;
};

int mt6785_dsp_link_init(struct mt6785_dsp_link *link, struct device *dev,
			 const struct mt6785_dsp_link_ops *ops, void *priv);
void mt6785_dsp_link_exit(struct mt6785_dsp_link *link);
int mt6785_dsp_link_start(struct mt6785_dsp_link *link);
void mt6785_dsp_link_stop(struct mt6785_dsp_link *link);
bool mt6785_dsp_link_lost(struct mt6785_dsp_link *link);

int mt6785_dsp_command(struct mt6785_dsp_link *link, u8 scene, u16 id, u8 ack,
		       u32 param1, u32 param2);
int mt6785_dsp_send_pcm(struct mt6785_dsp_link *link, u8 scene, u16 id,
			const struct mt6785_dsp_pcm *pcm);
int mt6785_dsp_send_data(struct mt6785_dsp_link *link, u8 scene, u16 id,
			 const void *data, u32 size);
int mt6785_dsp_query(struct mt6785_dsp_link *link, u8 scene, const void *request,
		     u32 request_size, void *reply, u32 reply_size);

/* Audio rings for the memory interfaces, in the memory shared with the core. */
void *mt6785_dsp_link_ring(struct mt6785_dsp_link *link, unsigned int index, dma_addr_t *addr);

#define MT6785_DSP_RING_BYTES	0x4000
#define MT6785_DSP_RINGS	3

#endif
