// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 IPE - interface to the firmware of the camera processor
 *
 * The image processing engine has no interface of its own to the application
 * processor. A Cortex-A5 (ICP) with its own firmware owns the registers and
 * interrupts of both cores. The host talks to it through queues in shared
 * memory.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of_reserved_mem.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "ipe-hfi.h"

/* Registers */
#define CSR_NSEC_RESET			0x04
#define CSR_CONTROL			0x08
#define   CSR_CONTROL_WAKE_UP		BIT(4)
#define   CSR_CONTROL_ENABLE		BIT(9)
#define   CSR_CONTROL_WFI_GATING	BIT(12)
#define CSR_INT_ENABLE			0x10
#define CSR_INT_CLEAR			0x18
#define CSR_INT_STATUS			0x1c
#define   CSR_INT_MESSAGE		BIT(0)
#define   CSR_INT_WATCHDOG		BIT(1)
#define CSR_HOST_INT			0x30
#define CSR_FW_VERSION			0x44
#define CSR_INIT_REQUEST		0x48
#define CSR_INIT_RESPONSE		0x4c
#define CSR_SHARED_ADDR			0x50
#define CSR_SHARED_SIZE			0x54
#define CSR_QUEUE_TABLE			0x58
#define CSR_HEAP_ADDR			0x5c
#define CSR_HEAP_SIZE			0x60
#define CSR_FAILURE_ADDR		0x68
#define CSR_TRACE_ADDR			0x6c
#define CSR_TRACE_SIZE			0x70
#define CSR_STATUS			0x200
#define   CSR_STATUS_WFI		BIT(7)

/* Layout of the shared memory */
#define SHARED_TABLE			0x00000
#define SHARED_COMMANDS			0x10000
#define SHARED_COMMANDS_SIZE		0x1000
#define SHARED_MESSAGES			0x20000
#define SHARED_MESSAGES_SIZE		0x1000
#define SHARED_LOG			0x30000
#define SHARED_LOG_SIZE			0x19000
#define SHARED_FAILURE			0x50000
#define SHARED_FAILURE_SIZE		0x1000

#define HEAP_SIZE			0x100000

/*
 * Queues. The table begins with six words, followed by a header for each
 * queue. All fields of a header are 64 bytes apart.
 */
enum {
	QUEUE_COMMANDS,
	QUEUE_MESSAGES,
	QUEUE_LOG,
	NUM_QUEUES
};

#define TABLE_HEADER			24
#define QUEUE_HEADER			956
#define QUEUE_FIELD(q, i) \
	(SHARED_TABLE + TABLE_HEADER + QUEUE_HEADER * (q) + 60 + 64 * (i))

enum {
	FIELD_STATUS,
	FIELD_ADDR,
	FIELD_TYPE,
	FIELD_SIZE,
	FIELD_PACKET_SIZE,
	FIELD_DROPPED,
	FIELD_RX_WATERMARK,
	FIELD_TX_WATERMARK,
	FIELD_RX_REQUEST,
	FIELD_TX_REQUEST,
	FIELD_RX_IRQ,
	FIELD_TX_IRQ,
	FIELD_READ,
	FIELD_WRITE,
	NUM_FIELDS
};

/* Commands and messages: size in bytes, type, arguments */
#define CMD_INIT			0x00010001
#define CMD_POWER_DOWN			0x00010002
#define CMD_SET_PROPERTY		0x00010003
#define CMD_OPEN			0x01010008
#define CMD_DIRECT			0x0101000a
#define CMD_INDIRECT			0x0101000e

#define MSG_INIT_DONE			0x00020001
#define MSG_POWER_DOWN_DONE		0x00020002
#define MSG_EVENT			0x00020008
#define MSG_OPEN_DONE			0x01020008
#define MSG_DIRECT_DONE			0x0102000a
#define MSG_INDIRECT_DONE		0x0102000e

#define PROP_LOG			1
#define   LOG_QUEUE			1
#define   LOG_ERRORS			0x18
#define   LOG_ALL			0x3f
#define PROP_CORE_POWER			5
#define   CORE_POWER_HOST		0
#define   CORE_POWER_FLAGS		0x30000

/* Operations of a stream, those of the IPE follow the ones of the BPS */
enum {
	OP_CONFIG_IO = 1,
	OP_FRAME,
	OP_ABORT,
	OP_CLOSE,
	NUM_OPS = OP_CLOSE
};

#define TIMEOUT_MS			1000

static bool debug_firmware;
module_param(debug_firmware, bool, 0644);
MODULE_PARM_DESC(debug_firmware, "Print the whole log of the firmware");

static u32 operation(enum ipe_hfi_stream stream, u32 op)
{
	return stream == IPE_HFI_BPS ? op : NUM_OPS + op;
}

static __le32 *shared_ptr(struct ipe_hfi *hfi, size_t offset)
{
	return hfi->shared + offset;
}

static u32 shared_read(struct ipe_hfi *hfi, size_t offset)
{
	return le32_to_cpu(READ_ONCE(*shared_ptr(hfi, offset)));
}

static void shared_write(struct ipe_hfi *hfi, size_t offset, u32 value)
{
	WRITE_ONCE(*shared_ptr(hfi, offset), cpu_to_le32(value));
}

/* -----------------------------------------------------------------------------
 * Queues
 */

static const struct {
	size_t offset;
	size_t size;
} queues[NUM_QUEUES] = {
	[QUEUE_COMMANDS] = { SHARED_COMMANDS, SHARED_COMMANDS_SIZE },
	[QUEUE_MESSAGES] = { SHARED_MESSAGES, SHARED_MESSAGES_SIZE },
	[QUEUE_LOG] = { SHARED_LOG, SHARED_LOG_SIZE },
};

static void queues_init(struct ipe_hfi *hfi)
{
	int i;

	memset(hfi->shared, 0, IPE_HFI_PACKETS);

	shared_write(hfi, SHARED_TABLE, U32_MAX);
	shared_write(hfi, SHARED_TABLE + 4,
		     TABLE_HEADER + (NUM_QUEUES + 1) * QUEUE_HEADER);
	shared_write(hfi, SHARED_TABLE + 8, TABLE_HEADER);
	shared_write(hfi, SHARED_TABLE + 12, QUEUE_HEADER);
	shared_write(hfi, SHARED_TABLE + 16, NUM_QUEUES);
	shared_write(hfi, SHARED_TABLE + 20, NUM_QUEUES);

	for (i = 0; i < NUM_QUEUES; i++) {
		shared_write(hfi, QUEUE_FIELD(i, FIELD_STATUS), 1);
		shared_write(hfi, QUEUE_FIELD(i, FIELD_ADDR),
			     hfi->shared_dma + queues[i].offset);
		shared_write(hfi, QUEUE_FIELD(i, FIELD_TYPE), i);
		shared_write(hfi, QUEUE_FIELD(i, FIELD_SIZE),
			     queues[i].size / 4);
		shared_write(hfi, QUEUE_FIELD(i, FIELD_RX_WATERMARK), 1);
		/* No interrupt for each line of the log */
		shared_write(hfi, QUEUE_FIELD(i, FIELD_TX_WATERMARK),
			     i == QUEUE_LOG ? 1024 : 1);
		shared_write(hfi, QUEUE_FIELD(i, FIELD_RX_REQUEST),
			     i != QUEUE_LOG);
	}
}

static int send(struct ipe_hfi *hfi, const u32 *words, unsigned int num)
{
	const unsigned int size = SHARED_COMMANDS_SIZE / 4;
	unsigned int i, rd, wr;

	guard(spinlock_irqsave)(&hfi->cmd_lock);

	rd = shared_read(hfi, QUEUE_FIELD(QUEUE_COMMANDS, FIELD_READ));
	wr = shared_read(hfi, QUEUE_FIELD(QUEUE_COMMANDS, FIELD_WRITE));
	if (rd >= size || wr >= size)
		return -EIO;
	if ((rd + size - wr - 1) % size < num)
		return -EBUSY;

	for (i = 0; i < num; i++) {
		shared_write(hfi, SHARED_COMMANDS + wr * 4, words[i]);
		wr = (wr + 1) % size;
	}
	/* The packet has to be complete before the processor can see it */
	dma_wmb();
	shared_write(hfi, QUEUE_FIELD(QUEUE_COMMANDS, FIELD_WRITE), wr);
	/* writel() orders the index before the doorbell */
	writel(1, hfi->csr + CSR_HOST_INT);
	return 0;
}

/* Take the next packet out of a queue, returns its number of words */
static int receive(struct ipe_hfi *hfi, unsigned int queue, u32 *words,
		   unsigned int max)
{
	const unsigned int size = queues[queue].size / 4;
	unsigned int i, rd, wr, num;

	rd = shared_read(hfi, QUEUE_FIELD(queue, FIELD_READ));
	wr = shared_read(hfi, QUEUE_FIELD(queue, FIELD_WRITE));
	if (rd >= size || wr >= size || rd == wr)
		return 0;
	dma_rmb();

	num = shared_read(hfi, queues[queue].offset + rd * 4) / 4;
	if (num < 2 || num > (wr + size - rd) % size) {
		/* Out of step, drop all */
		dev_err_ratelimited(hfi->dev, "Invalid message of %u words\n",
				    num);
		shared_write(hfi, QUEUE_FIELD(queue, FIELD_READ), wr);
		return 0;
	}
	for (i = 0; i < num; i++) {
		if (i < max)
			words[i] = shared_read(hfi,
					       queues[queue].offset + rd * 4);
		rd = (rd + 1) % size;
	}
	for (; i < max; i++)
		words[i] = 0;
	/* Read all before the processor may use the space again */
	mb();
	shared_write(hfi, QUEUE_FIELD(queue, FIELD_READ), rd);
	return num;
}

static void print_log(struct ipe_hfi *hfi)
{
	union {
		u32 words[128];
		char text[512];
	} buf;

	while (receive(hfi, QUEUE_LOG, buf.words, ARRAY_SIZE(buf.words)) > 0) {
		char *text = &buf.text[24];

		buf.text[sizeof(buf.text) - 1] = 0;
		strim(text);
		hfi->ops->log(hfi->priv, text);
		if (debug_firmware)
			dev_info(hfi->dev, "firmware: %s\n", text);
		else
			dev_err_ratelimited(hfi->dev, "firmware: %s\n", text);
	}
}

static void handle_message(struct ipe_hfi *hfi, const u32 *msg)
{
	switch (msg[1]) {
	case MSG_INDIRECT_DONE:
		if (msg[2] == OP_FRAME || msg[2] == NUM_OPS + OP_FRAME) {
			hfi->ops->frame_done(hfi->priv, msg[5],
					     msg[7] || msg[8] ? -EIO : 0);
			return;
		}
		break;
	case MSG_EVENT:
		dev_err(hfi->dev, "firmware reports event %#x %#x %#x\n",
			msg[2], msg[3], msg[4]);
		hfi->failed = true;
		hfi->ops->crashed(hfi->priv);
		return;
	}

	if (READ_ONCE(hfi->wait_type) == msg[1]) {
		memcpy(hfi->answer, msg, sizeof(hfi->answer));
		WRITE_ONCE(hfi->wait_type, 0);
		complete(&hfi->done);
	}
}

static irqreturn_t hfi_irq(int irq, void *data)
{
	struct ipe_hfi *hfi = data;
	u32 status;

	if (!READ_ONCE(hfi->running))
		return IRQ_NONE;
	status = readl(hfi->csr + CSR_INT_STATUS);
	if (!status)
		return IRQ_NONE;
	writel(status, hfi->csr + CSR_INT_CLEAR);

	if (status & CSR_INT_WATCHDOG)
		dev_err_ratelimited(hfi->dev, "firmware watchdog\n");
	return IRQ_WAKE_THREAD;
}

static irqreturn_t hfi_irq_thread(int irq, void *data)
{
	struct ipe_hfi *hfi = data;
	u32 msg[ARRAY_SIZE(hfi->answer)];

	while (receive(hfi, QUEUE_MESSAGES, msg, ARRAY_SIZE(msg)) > 0)
		handle_message(hfi, msg);
	print_log(hfi);
	return IRQ_HANDLED;
}

/* Send a command and wait for a message of the given type */
static int call(struct ipe_hfi *hfi, const u32 *words, unsigned int num,
		u32 type)
{
	int ret;

	lockdep_assert_held(&hfi->call_lock);

	reinit_completion(&hfi->done);
	WRITE_ONCE(hfi->wait_type, type);
	ret = send(hfi, words, num);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&hfi->done,
					 msecs_to_jiffies(TIMEOUT_MS))) {
		WRITE_ONCE(hfi->wait_type, 0);
		hfi->failed = true;
		dev_err(hfi->dev, "firmware does not answer command %#x\n",
			words[1]);
		return -ETIMEDOUT;
	}
	return 0;
}

/* -----------------------------------------------------------------------------
 * Streams
 */

/* The firmware begins with waiting frames of the real time streams */
int ipe_hfi_open(struct ipe_hfi *hfi, enum ipe_hfi_stream stream, u32 *handle)
{
	const u32 cmd[] = { 28, CMD_OPEN, stream, 0, 0, 0, 0 };
	int ret;

	guard(mutex)(&hfi->call_lock);

	ret = call(hfi, cmd, ARRAY_SIZE(cmd), MSG_OPEN_DONE);
	if (ret)
		return ret;
	if (hfi->answer[2] || !hfi->answer[3]) {
		dev_err(hfi->dev, "firmware refuses a stream: %#x\n",
			hfi->answer[2]);
		return -EIO;
	}
	*handle = hfi->answer[3];
	return 0;
}

void ipe_hfi_close(struct ipe_hfi *hfi, enum ipe_hfi_stream stream, u32 handle)
{
	const u32 cmd[] = { 44, CMD_DIRECT, operation(stream, OP_CLOSE), 0, 0, 0,
			    0, 1, handle, 0, 0 };

	guard(mutex)(&hfi->call_lock);

	call(hfi, cmd, ARRAY_SIZE(cmd), MSG_DIRECT_DONE);
}

int ipe_hfi_config_io(struct ipe_hfi *hfi, enum ipe_hfi_stream stream,
		      u32 handle, u32 io, u32 *scratch_size)
{
	const u32 cmd[] = { 40, CMD_INDIRECT, operation(stream, OP_CONFIG_IO), 0,
			    0, 0, 0, 1, handle, io };
	int ret;

	guard(mutex)(&hfi->call_lock);

	ret = call(hfi, cmd, ARRAY_SIZE(cmd), MSG_INDIRECT_DONE);
	if (ret)
		return ret;
	if (hfi->answer[7] || hfi->answer[8]) {
		dev_err(hfi->dev, "firmware refuses the formats: %#x %#x\n",
			hfi->answer[7], hfi->answer[8]);
		return -EINVAL;
	}
	*scratch_size = hfi->answer[9];
	return 0;
}

/* Queue a frame. frame_done() is called with the same cookie. */
int ipe_hfi_frame(struct ipe_hfi *hfi, enum ipe_hfi_stream stream, u32 handle,
		  u32 frame, u32 cookie)
{
	const u32 cmd[] = { 40, CMD_INDIRECT, operation(stream, OP_FRAME), 0, 0,
			    cookie, 0, 1, handle, frame };

	return send(hfi, cmd, ARRAY_SIZE(cmd));
}

/* -----------------------------------------------------------------------------
 * Firmware
 */

static int load_segments(struct ipe_hfi *hfi, const struct firmware *fw)
{
	const struct elf32_hdr *ehdr = (const void *)fw->data;
	const struct elf32_phdr *phdr;
	size_t end = 0;
	int i;

	if (fw->size < sizeof(*ehdr) ||
	    memcmp(ehdr->e_ident, ELFMAG, SELFMAG) ||
	    ehdr->e_ident[EI_CLASS] != ELFCLASS32 ||
	    ehdr->e_machine != EM_ARM || ehdr->e_entry ||
	    ehdr->e_phentsize != sizeof(*phdr) ||
	    ehdr->e_phoff > fw->size ||
	    ehdr->e_phnum > (fw->size - ehdr->e_phoff) / sizeof(*phdr))
		return -EINVAL;

	phdr = (const void *)(fw->data + ehdr->e_phoff);
	for (i = 0; i < ehdr->e_phnum; i++) {
		if (phdr[i].p_type != PT_LOAD)
			continue;
		if (phdr[i].p_filesz > phdr[i].p_memsz ||
		    phdr[i].p_vaddr > hfi->fw_image_size ||
		    phdr[i].p_memsz > hfi->fw_image_size - phdr[i].p_vaddr ||
		    phdr[i].p_offset > fw->size ||
		    phdr[i].p_filesz > fw->size - phdr[i].p_offset)
			return -EINVAL;
		end = max_t(size_t, end, phdr[i].p_vaddr + phdr[i].p_filesz);
	}
	if (!end)
		return -EINVAL;

	hfi->fw_image = kvzalloc(end, GFP_KERNEL);
	if (!hfi->fw_image)
		return -ENOMEM;
	for (i = 0; i < ehdr->e_phnum; i++)
		if (phdr[i].p_type == PT_LOAD)
			memcpy(hfi->fw_image + phdr[i].p_vaddr,
			       fw->data + phdr[i].p_offset, phdr[i].p_filesz);
	/* From here on the size of the part to copy */
	swap(hfi->fw_image_size, end);
	memset(hfi->fw_mem, 0, end);
	return 0;
}

static const void *find_bytes(const void *data, size_t size, const char *text)
{
	size_t len = strlen(text), i;

	for (i = 0; i + len <= size; i++)
		if (!memcmp(data + i, text, len))
			return data + i;
	return NULL;
}

static int load_firmware(struct ipe_hfi *hfi, const char *name)
{
	const struct firmware *fw;
	int ret;

	ret = firmware_request_nowarn(&fw, name, hfi->dev);
	if (ret)
		return dev_err_probe(hfi->dev, ret == -ENOENT ? -ENODEV : ret,
				     "No firmware %s, image processing is not available\n",
				     name);

	/* The packets match the structures of this version only */
	if (!find_bytes(fw->data, fw->size, IPE_FIRMWARE_VERSION))
		ret = dev_err_probe(hfi->dev, -ENODEV,
				    "%s is not version %s, image processing is not available\n",
				    name, IPE_FIRMWARE_VERSION);
	else
		ret = load_segments(hfi, fw);
	if (ret == -EINVAL)
		dev_err(hfi->dev, "%s is not valid\n", name);
	release_firmware(fw);
	return ret;
}

/*
 * On its start the firmware resets the cores and waits until they are done. It
 * does not answer the first command before that, so that success also means that
 * no core uses the memory any more.
 */
int ipe_hfi_start(struct ipe_hfi *hfi)
{
	/* Errors only, unless the log is wanted */
	const u32 log[] = { 24, CMD_SET_PROPERTY, 1, PROP_LOG,
			    debug_firmware ? LOG_ALL : LOG_ERRORS, LOG_QUEUE };
	const u32 power[] = { 24, CMD_SET_PROPERTY, 1, PROP_CORE_POWER,
			      CORE_POWER_HOST, CORE_POWER_FLAGS };
	const u32 init[] = { 8, CMD_INIT };
	u32 value;
	int ret;

	hfi->failed = false;
	queues_init(hfi);
	memset(hfi->heap, 0, HEAP_SIZE);
	/* The firmware changes its data, each start needs a new copy */
	memcpy(hfi->fw_mem, hfi->fw_image, hfi->fw_image_size);

	writel(0, hfi->csr + CSR_INT_ENABLE);
	writel(CSR_CONTROL_ENABLE, hfi->csr + CSR_CONTROL);
	writel(BIT(4), hfi->csr + CSR_NSEC_RESET);
	writel(CSR_CONTROL_ENABLE | CSR_CONTROL_WAKE_UP |
	       CSR_CONTROL_WFI_GATING, hfi->csr + CSR_CONTROL);

	writel(hfi->shared_dma + SHARED_TABLE, hfi->csr + CSR_QUEUE_TABLE);
	writel(hfi->shared_dma + SHARED_FAILURE, hfi->csr + CSR_FAILURE_ADDR);
	writel(hfi->shared_dma, hfi->csr + CSR_SHARED_ADDR);
	writel(IPE_HFI_SHARED_SIZE, hfi->csr + CSR_SHARED_SIZE);
	writel(hfi->heap_dma, hfi->csr + CSR_HEAP_ADDR);
	writel(HEAP_SIZE, hfi->csr + CSR_HEAP_SIZE);
	writel(0, hfi->csr + CSR_TRACE_ADDR);
	writel(0, hfi->csr + CSR_TRACE_SIZE);
	writel(0, hfi->csr + CSR_INIT_RESPONSE);
	writel(1, hfi->csr + CSR_INIT_REQUEST);

	ret = readl_poll_timeout(hfi->csr + CSR_INIT_RESPONSE, value, value,
				 100, TIMEOUT_MS * 1000);
	if (ret || value != 1) {
		dev_err(hfi->dev, "firmware does not start: %#x, status %#x\n",
			value, readl(hfi->csr + CSR_STATUS));
		ret = ret ?: -EIO;
		goto err_halt;
	}
	dev_dbg(hfi->dev, "firmware interface %#x\n",
		readl(hfi->csr + CSR_FW_VERSION));

	WRITE_ONCE(hfi->running, true);
	writel(CSR_INT_MESSAGE | CSR_INT_WATCHDOG, hfi->csr + CSR_INT_ENABLE);

	scoped_guard(mutex, &hfi->call_lock) {
		ret = call(hfi, init, ARRAY_SIZE(init), MSG_INIT_DONE);
		if (!ret && hfi->answer[2]) {
			dev_err(hfi->dev, "firmware init fails: %#x\n",
				hfi->answer[2]);
			ret = -EIO;
		}
	}
	if (!ret)
		ret = send(hfi, log, ARRAY_SIZE(log));
	if (!ret)
		ret = send(hfi, power, ARRAY_SIZE(power));
	if (!ret)
		return 0;

err_halt:
	ipe_hfi_stop(hfi);
	return ret;
}

/* Sets hfi->failed if the firmware does not come to a rest by itself */
void ipe_hfi_stop(struct ipe_hfi *hfi)
{
	const u32 cmd[] = { 8, CMD_POWER_DOWN };
	char *reason = hfi->shared + SHARED_FAILURE;
	u32 value;

	if (hfi->running && !hfi->failed) {
		scoped_guard(mutex, &hfi->call_lock)
			call(hfi, cmd, ARRAY_SIZE(cmd), MSG_POWER_DOWN_DONE);
		if (readl_poll_timeout(hfi->csr + CSR_STATUS, value,
				       value & CSR_STATUS_WFI, 100, 100000)) {
			dev_warn(hfi->dev, "firmware does not idle: %#x\n",
				 value);
			hfi->failed = true;
		}
	}
	reason[SHARED_FAILURE_SIZE - 1] = 0;
	if (reason[0] >= ' ' && reason[0] <= '~')
		dev_err(hfi->dev, "firmware failure: %s\n", reason);

	writel(0, hfi->csr + CSR_INT_ENABLE);
	WRITE_ONCE(hfi->running, false);
	/*
	 * The registers can't be read any more without the clocks, and the
	 * thread uses the shared memory. It never waits for the caller.
	 */
	synchronize_irq(hfi->irq);
	value = readl(hfi->csr + CSR_CONTROL);
	writel(value & ~(CSR_CONTROL_ENABLE | CSR_CONTROL_WAKE_UP),
	       hfi->csr + CSR_CONTROL);
	writel(readl(hfi->csr + CSR_NSEC_RESET), hfi->csr + CSR_NSEC_RESET);
	writel(0, hfi->csr + CSR_INIT_REQUEST);
}

int ipe_hfi_init(struct ipe_hfi *hfi, struct device *dev, void __iomem *csr,
		 int irq, const char *firmware, const struct ipe_hfi_ops *ops,
		 void *priv)
{
	struct resource res;
	size_t size;
	int ret;

	hfi->dev = dev;
	hfi->csr = csr;
	hfi->irq = irq;
	hfi->ops = ops;
	hfi->priv = priv;
	spin_lock_init(&hfi->cmd_lock);
	mutex_init(&hfi->call_lock);
	init_completion(&hfi->done);

	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (ret)
		return dev_err_probe(dev, ret, "No memory for the firmware\n");
	size = resource_size(&res);
	hfi->fw_phys = res.start;
	hfi->fw_mem = devm_memremap(dev, res.start, size, MEMREMAP_WC);
	if (IS_ERR(hfi->fw_mem))
		return PTR_ERR(hfi->fw_mem);
	hfi->fw_image_size = size;

	ret = load_firmware(hfi, firmware);
	if (ret)
		return ret;

	hfi->shared = dma_alloc_coherent(dev, IPE_HFI_SHARED_SIZE,
					 &hfi->shared_dma, GFP_KERNEL);
	hfi->heap = dma_alloc_coherent(dev, HEAP_SIZE, &hfi->heap_dma,
				       GFP_KERNEL);
	if (!hfi->shared || !hfi->heap) {
		ret = -ENOMEM;
		goto err_free;
	}
	/* The processor maps both in sections of 1 MiB */
	if (!IS_ALIGNED(hfi->shared_dma, SZ_1M) ||
	    !IS_ALIGNED(hfi->heap_dma, SZ_1M)) {
		ret = -EINVAL;
		goto err_free;
	}

	/*
	 * The firmware is linked to address 0. The DMA API never uses this
	 * range. The processor only executes code from privileged mappings.
	 */
	hfi->domain = iommu_get_domain_for_dev(dev);
	if (!hfi->domain) {
		ret = -ENODEV;
		goto err_free;
	}
	ret = iommu_map(hfi->domain, 0, hfi->fw_phys, size,
			IOMMU_READ | IOMMU_WRITE | IOMMU_PRIV, GFP_KERNEL);
	if (ret) {
		hfi->domain = NULL;
		goto err_free;
	}

	ret = devm_request_threaded_irq(dev, irq, hfi_irq, hfi_irq_thread, 0,
					dev_name(dev), hfi);
	if (ret)
		goto err_unmap;
	return 0;

err_unmap:
	iommu_unmap(hfi->domain, 0, size);
	hfi->domain = NULL;
err_free:
	ipe_hfi_cleanup(hfi);
	return ret;
}

void ipe_hfi_cleanup(struct ipe_hfi *hfi)
{
	struct resource res;

	if (hfi->domain &&
	    !of_reserved_mem_region_to_resource(hfi->dev->of_node, 0, &res))
		iommu_unmap(hfi->domain, 0, resource_size(&res));
	if (hfi->heap)
		dma_free_coherent(hfi->dev, HEAP_SIZE, hfi->heap, hfi->heap_dma);
	if (hfi->shared)
		dma_free_coherent(hfi->dev, IPE_HFI_SHARED_SIZE, hfi->shared,
				  hfi->shared_dma);
	kvfree(hfi->fw_image);
}
