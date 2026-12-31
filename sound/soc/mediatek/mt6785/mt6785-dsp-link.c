// SPDX-License-Identifier: GPL-2.0-only
/*
 * Messages to the audio tasks of the MT6785 HiFi3 firmware
 *
 * A message goes through the mailbox of the core. It carries nothing but its
 * header, a short payload, or the position of a larger block in a ring of the
 * shared memory. The core answers a request with the same header after the
 * task handled it. Requests are sent one at a time; a missing answer or a
 * watchdog of the core ends the session: nothing is sent any more until the
 * core was started again from its images, so a late answer cannot be taken
 * for the answer to a new request.
 *
 * The core checks every length and treats a value it does not like as fatal.
 */
#include <linux/build_bug.h>
#include <linux/device.h>
#include <linux/of.h>

#include "mt6785-dsp-link.h"

#define DSP_MSG_MAGIC		0x8888
#define DSP_MSG_HOST_TO_DSP	0x21
#define DSP_MSG_PAYLOAD_MAX	240
#define DSP_ANSWER_TIMEOUT_MS	500

enum {
	DSP_DATA_NONE,
	DSP_DATA_PAYLOAD,
	DSP_DATA_RING,
};

/* Position of a data block in the ring of the task. */
struct dsp_block {
	u32 reserved0[8];
	u32 position;
	u32 size;
	u32 reserved1[4];
};

/* Memory the core may use; it maps only the physical address. */
struct dsp_memory {
	u64 addr;
	u64 host_addr;
	u64 size;
	u64 host_ptr;
};

/* Buffer the core copies an answer to; it returns the length in the message. */
struct dsp_reply {
	u32 capacity;
	u32 size;
	u64 addr;
};

/* Ring of one task and direction. The positions lie in cache lines of their own. */
struct dsp_ring {
	u32 offset;
	u32 size;
	u8 reserved0[120];
	u32 read;
	u8 reserved1[124];
	u32 write;
	u8 reserved2[124];
};

struct dsp_rings {
	u64 addr;
	u64 host_addr;
	u32 size;
	u8 reserved0[108];
	struct {
		struct dsp_ring to_dsp;
		struct dsp_ring to_host;
	} task[MT6785_DSP_SCENES];
	u32 check;		/* offset of this field */
	u32 used;
	u8 reserved1[120];
	u8 data[];
};

static_assert(sizeof(struct dsp_block) == 56);
static_assert(sizeof(struct dsp_memory) == 32);
static_assert(sizeof(struct dsp_reply) == sizeof_field(struct mt6785_dsp_link, answer_data));
static_assert(sizeof(struct dsp_ring) == 384);
static_assert(offsetof(struct dsp_rings, task) == 128);
static_assert(offsetof(struct dsp_rings, check) == 0x5d80);

#define DSP_ALIGN		128
#define DSP_SHARE_BYTES		0x400
#define DSP_CORE_BYTES		0x400
#define DSP_REPLY_BYTES		0x400
#define DSP_SLOTS		2

/* Ring sizes per task */
static const struct {
	u8 scene;
	u32 to_dsp;
	u32 to_host;
} dsp_ring_sizes[] = {
	{ MT6785_DSP_PLAYBACK, 0x8000, 0x10000 },
	{ MT6785_DSP_CALL_FINAL, 0x8000, 0x10000 },
	{ MT6785_DSP_CONTROLLER, 0x20000, 0x1000 },
};

#define DSP_RING_POOL		0x52000

/* Layout of the shared memory */
struct dsp_layout {
	struct {
		u8 to_dsp[DSP_SHARE_BYTES];
		u8 to_host[DSP_SHARE_BYTES];
	} share[DSP_SLOTS];
	u8 core[DSP_CORE_BYTES];
	u8 reply[DSP_REPLY_BYTES];
	u8 reserved[0x800];
	u8 audio[MT6785_DSP_RINGS][MT6785_DSP_RING_BYTES];
	u8 rings[sizeof(struct dsp_rings) + DSP_RING_POOL];
};

static_assert(IS_ALIGNED(offsetof(struct dsp_layout, audio), 0x1000));
static_assert(IS_ALIGNED(offsetof(struct dsp_layout, rings), DSP_ALIGN));

static struct dsp_layout *dsp_layout(struct mt6785_dsp_link *link)
{
	return (struct dsp_layout *)link->mem;
}

static dma_addr_t dsp_addr(struct mt6785_dsp_link *link, const void *ptr)
{
	return link->addr + ((const u8 *)ptr - link->mem);
}

static unsigned int dsp_slot(u8 scene)
{
	return scene == MT6785_DSP_CALL_FINAL;
}

static void dsp_link_set_lost(struct mt6785_dsp_link *link)
{
	bool first;

	scoped_guard(spinlock_irqsave, &link->lock) {
		first = !link->lost;
		link->lost = true;
	}
	complete(&link->answered);
	if (first)
		link->ops->lost(link->priv);
}

static void dsp_link_message(void *priv, const void *buf, size_t len)
{
	struct mt6785_dsp_link *link = priv;
	struct mt6785_dsp_msg msg;

	if (len < sizeof(msg))
		return;
	memcpy(&msg, buf, sizeof(msg));
	if (msg.magic != DSP_MSG_MAGIC)
		return;

	link->ops->trace(link->priv, &msg, true);

	guard(spinlock_irqsave)(&link->lock);
	if (link->waiting && msg.ack_type == MT6785_DSP_ACK_REPLY &&
	    msg.scene == link->answer.scene && msg.id == link->answer.id) {
		link->answer = msg;
		memset(link->answer_data, 0, sizeof(link->answer_data));
		memcpy(link->answer_data, buf + sizeof(msg),
		       min(len - sizeof(msg), sizeof(link->answer_data)));
		link->waiting = false;
		complete(&link->answered);
	} else {
		link->unexpected++;
	}
}

static void dsp_link_crashed(void *priv)
{
	dsp_link_set_lost(priv);
}

static const struct mt6785_adsp_client_ops dsp_link_client_ops = {
	.message = dsp_link_message,
	.crashed = dsp_link_crashed,
};

bool mt6785_dsp_link_lost(struct mt6785_dsp_link *link)
{
	return READ_ONCE(link->lost);
}

/* Returns 0 when the message was handled, for a request the answer came in. */
static int dsp_link_send(struct mt6785_dsp_link *link, struct mt6785_dsp_msg *msg,
			 const void *data, size_t size)
{
	u8 buf[sizeof(*msg) + DSP_MSG_PAYLOAD_MAX];
	bool wait = msg->ack_type == MT6785_DSP_ACK_REQUEST;
	int ret;

	if (size > DSP_MSG_PAYLOAD_MAX)
		return -EINVAL;

	msg->magic = DSP_MSG_MAGIC;
	msg->layers = DSP_MSG_HOST_TO_DSP;
	memcpy(buf, msg, sizeof(*msg));
	if (size)
		memcpy(buf + sizeof(*msg), data, size);

	scoped_guard(spinlock_irqsave, &link->lock) {
		if (link->lost)
			return -EIO;
		if (wait) {
			reinit_completion(&link->answered);
			link->answer = *msg;
			link->waiting = true;
		}
	}

	link->ops->trace(link->priv, msg, false);
	/* The core reads the shared memory after the interrupt of the message. */
	wmb();
	ret = mt6785_adsp_audio_message(link->adsp, buf, sizeof(*msg) + size);
	if (ret) {
		dev_warn_ratelimited(link->dev, "DSP message %u/%#x not sent: %d\n",
				     msg->scene, msg->id, ret);
		dsp_link_set_lost(link);
		return ret;
	}
	if (!wait)
		return 0;

	if (!wait_for_completion_timeout(&link->answered,
					 msecs_to_jiffies(DSP_ANSWER_TIMEOUT_MS))) {
		dev_warn_ratelimited(link->dev, "DSP does not answer message %u/%#x\n",
				     msg->scene, msg->id);
		dsp_link_set_lost(link);
		return -ETIMEDOUT;
	}
	return mt6785_dsp_link_lost(link) ? -EIO : 0;
}

/* A message without data; both parameters are free for the task. */
int mt6785_dsp_command(struct mt6785_dsp_link *link, u8 scene, u16 id, u8 ack,
		       u32 param1, u32 param2)
{
	struct mt6785_dsp_msg msg = {
		.scene = scene,
		.data_type = DSP_DATA_NONE,
		.ack_type = ack,
		.id = id,
		.param1 = param1,
		.param2 = param2,
	};

	return dsp_link_send(link, &msg, NULL, 0);
}

static int dsp_link_payload(struct mt6785_dsp_link *link, u8 scene, u16 id, u8 ack,
			    const void *data, size_t size)
{
	struct mt6785_dsp_msg msg = {
		.scene = scene,
		.data_type = DSP_DATA_PAYLOAD,
		.ack_type = ack,
		.id = id,
		.param1 = size,
	};

	return dsp_link_send(link, &msg, data, size);
}

/* The task reads the description before it answers, so its buffer is free again then. */
int mt6785_dsp_send_pcm(struct mt6785_dsp_link *link, u8 scene, u16 id,
			const struct mt6785_dsp_pcm *pcm)
{
	u8 *share = dsp_layout(link)->share[dsp_slot(scene)].to_dsp;
	u64 addr = dsp_addr(link, share);

	memcpy(share, pcm, sizeof(*pcm));
	return dsp_link_payload(link, scene, id, MT6785_DSP_ACK_REQUEST, &addr, sizeof(addr));
}

/* Send a block through the ring of the task and wait until the task handled it. */
int mt6785_dsp_send_data(struct mt6785_dsp_link *link, u8 scene, u16 id,
			 const void *data, u32 size)
{
	struct dsp_rings *rings = (struct dsp_rings *)dsp_layout(link)->rings;
	struct dsp_ring *ring = &rings->task[scene].to_dsp;
	struct mt6785_dsp_msg msg = {
		.scene = scene,
		.data_type = DSP_DATA_RING,
		.ack_type = MT6785_DSP_ACK_REQUEST,
		.id = id,
		.param1 = size,
	};
	struct dsp_block block = { .size = size };
	u32 used = ALIGN(size, DSP_ALIGN);
	u32 pos = ring->write, first;
	u8 *base = (u8 *)rings + ring->offset;

	/* One request at a time: the ring is empty here. */
	if (!size || used >= ring->size || pos >= ring->size)
		return -EINVAL;

	block.position = pos;
	first = min(size, ring->size - pos);
	memcpy(base + pos, data, first);
	memcpy(base, data + first, size - first);
	pos += used;
	if (pos >= ring->size)
		pos -= ring->size;
	ring->write = pos;

	return dsp_link_send(link, &msg, &block, sizeof(block));
}

/*
 * Ask the processing library of a task. Request and answer are two messages,
 * and the library keeps one question at a time: all callers have to come from
 * the same work queue. -EPROTO: the library did not answer as expected.
 */
int mt6785_dsp_query(struct mt6785_dsp_link *link, u8 scene, const void *request,
		     u32 request_size, void *reply, u32 reply_size)
{
	u8 *buf = dsp_layout(link)->reply;
	struct dsp_reply head = {
		.capacity = reply_size,
		.addr = dsp_addr(link, buf),
	};
	struct dsp_reply answer;
	int ret;

	if (reply_size > DSP_REPLY_BYTES)
		return -EINVAL;

	/* No old answer may pass for a new one. */
	memset(buf, 0xa5, reply_size);
	ret = mt6785_dsp_send_data(link, scene, MT6785_DSP_SET_BUFFER, request, request_size);
	if (!ret)
		ret = dsp_link_payload(link, scene, MT6785_DSP_GET_BUFFER,
				       MT6785_DSP_ACK_REQUEST, &head, sizeof(head));
	if (ret)
		return ret;

	memcpy(&answer, link->answer_data, sizeof(answer));
	if (answer.size != reply_size)
		return -EPROTO;
	/* The answer was written before the interrupt of the message. */
	rmb();
	memcpy(reply, buf, reply_size);
	return 0;
}

static int dsp_link_setup_rings(struct mt6785_dsp_link *link)
{
	struct dsp_rings *rings = (struct dsp_rings *)dsp_layout(link)->rings;
	size_t size = sizeof(dsp_layout(link)->rings);
	u64 area[2] = { dsp_addr(link, rings), size };
	u32 offset = sizeof(*rings);
	unsigned int i;
	int ret;

	memset(rings, 0, size);
	rings->addr = area[0];
	rings->size = size;
	rings->check = offsetof(struct dsp_rings, check);

	for (i = 0; i < ARRAY_SIZE(dsp_ring_sizes); i++) {
		struct dsp_ring *to_dsp = &rings->task[dsp_ring_sizes[i].scene].to_dsp;
		struct dsp_ring *to_host = &rings->task[dsp_ring_sizes[i].scene].to_host;

		to_dsp->offset = offset;
		to_dsp->size = dsp_ring_sizes[i].to_dsp;
		offset += to_dsp->size;
		to_host->offset = offset;
		to_host->size = dsp_ring_sizes[i].to_host;
		offset += to_host->size;
	}
	if (WARN_ON(offset > size))
		return -EINVAL;
	rings->used = offset;

	ret = dsp_link_payload(link, MT6785_DSP_CONTROLLER, MT6785_DSP_DMA_INIT,
			       MT6785_DSP_ACK_DIRECT, area, sizeof(area));
	for (i = 0; !ret && i < ARRAY_SIZE(dsp_ring_sizes); i++)
		ret = mt6785_dsp_command(link, MT6785_DSP_CONTROLLER, MT6785_DSP_DMA_UPDATE,
					 MT6785_DSP_ACK_REQUEST, dsp_ring_sizes[i].scene, 0);
	return ret;
}

static int dsp_link_give_memory(struct mt6785_dsp_link *link, u8 scene, u16 id, u8 *mem,
				size_t size)
{
	struct dsp_memory memory = {
		.addr = dsp_addr(link, mem),
		.size = size,
	};

	return dsp_link_payload(link, scene, id, MT6785_DSP_ACK_NONE, &memory, sizeof(memory));
}

/* A core started from its images knows none of its tasks' memory. */
static int dsp_link_setup(struct mt6785_dsp_link *link)
{
	static const u8 scenes[DSP_SLOTS] = { MT6785_DSP_PLAYBACK, MT6785_DSP_CALL_FINAL };
	struct dsp_layout *layout = dsp_layout(link);
	unsigned int i;
	int ret = 0;

	memset(link->mem, 0, offsetof(struct dsp_layout, rings));
	for (i = 0; !ret && i < ARRAY_SIZE(scenes); i++) {
		ret = mt6785_dsp_command(link, scenes[i], MT6785_DSP_TASK_INIT,
					 MT6785_DSP_ACK_NONE, sizeof(struct dsp_memory), 0);
		if (!ret)
			ret = dsp_link_give_memory(link, scenes[i], MT6785_DSP_SHARE_TO_DSP,
						   layout->share[i].to_dsp, DSP_SHARE_BYTES);
		if (!ret)
			ret = dsp_link_give_memory(link, scenes[i], MT6785_DSP_SHARE_TO_HOST,
						   layout->share[i].to_host, DSP_SHARE_BYTES);
	}
	if (!ret)
		ret = dsp_link_give_memory(link, MT6785_DSP_DAEMON, MT6785_DSP_CORE_MEMORY,
					   layout->core, DSP_CORE_BYTES);
	if (!ret)
		ret = dsp_link_setup_rings(link);
	/*
	 * Each task handles its messages on its own and creates locks on the way,
	 * which the others see before they are usable. Wait until all are done.
	 */
	for (i = 0; !ret && i < ARRAY_SIZE(scenes); i++)
		ret = mt6785_dsp_command(link, scenes[i], MT6785_DSP_RECORD,
					 MT6785_DSP_ACK_REQUEST, 0, 0);
	return ret;
}

void *mt6785_dsp_link_ring(struct mt6785_dsp_link *link, unsigned int index, dma_addr_t *addr)
{
	u8 *ring = dsp_layout(link)->audio[index];

	*addr = dsp_addr(link, ring);
	return ring;
}

static int dsp_link_connect(struct mt6785_dsp_link *link)
{
	struct mt6785_adsp *adsp;
	struct device_node *np;
	int ret;

	np = of_parse_phandle(link->dev->of_node, "mediatek,adsp", 0);
	if (!np)
		return -ENODEV;
	adsp = mt6785_adsp_get(np);
	of_node_put(np);
	if (IS_ERR(adsp))
		return PTR_ERR(adsp);

	link->mem = mt6785_adsp_shared_memory(adsp, &link->addr, &link->size);
	if (!link->mem || link->size < sizeof(struct dsp_layout) ||
	    !IS_ALIGNED(link->addr, 0x1000)) {
		ret = -ENOMEM;
		goto put;
	}

	ret = mt6785_adsp_set_client(adsp, &dsp_link_client_ops, link);
	if (ret)
		goto put;

	link->adsp = adsp;
	link->client = true;
	return 0;

put:
	mt6785_adsp_put(adsp);
	return ret;
}

/* Wake or start the core and make its tasks ready. Must not run with a signal pending. */
int mt6785_dsp_link_start(struct mt6785_dsp_link *link)
{
	u32 boots;
	int ret;

	if (!link->client) {
		ret = dsp_link_connect(link);
		if (ret)
			return ret;
	}

	scoped_guard(spinlock_irqsave, &link->lock) {
		link->lost = false;
		link->waiting = false;
	}
	ret = mt6785_adsp_request(link->adsp, &boots);
	if (ret)
		return ret;

	link->requested = true;
	if (boots == link->boots)
		return 0;

	ret = dsp_link_setup(link);
	if (ret) {
		mt6785_dsp_link_stop(link);
		return ret;
	}
	link->boots = boots;
	return 0;
}

/* Let the core sleep, or stop it when it did not behave. */
void mt6785_dsp_link_stop(struct mt6785_dsp_link *link)
{
	if (!link->requested)
		return;

	link->requested = false;
	mt6785_adsp_release(link->adsp, mt6785_dsp_link_lost(link));
}

int mt6785_dsp_link_init(struct mt6785_dsp_link *link, struct device *dev,
			 const struct mt6785_dsp_link_ops *ops, void *priv)
{
	link->dev = dev;
	link->ops = ops;
	link->priv = priv;
	spin_lock_init(&link->lock);
	init_completion(&link->answered);
	return 0;
}

void mt6785_dsp_link_exit(struct mt6785_dsp_link *link)
{
	mt6785_dsp_link_stop(link);
	if (link->client) {
		mt6785_adsp_set_client(link->adsp, NULL, NULL);
		mt6785_adsp_put(link->adsp);
	}
	link->client = false;
}
