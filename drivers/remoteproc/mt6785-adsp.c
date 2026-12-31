// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6785 single-core HiFi3 remote processor */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/mt6785-adsp.h>
#include <linux/soc/mediatek/dvfsrc.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "mt6785-adsp-regs.h"

#define MT6785_ADSP_BOOT_TIMEOUT_MS	1000
#define MT6785_ADSP_SUSPEND_TIMEOUT_MS	2000
#define MT6785_ADSP_IPI_TIMEOUT_US	1000
#define MT6785_ADSP_SPM_TIMEOUT_US	10000
/* The core sleeps this long after its last user is gone. */
#define MT6785_ADSP_IDLE_MS		1000
/* The core holds the register semaphore for a few register accesses. */
#define MT6785_ADSP_SEM_TIMEOUT_US	200
#define MT6785_VOICE_STOP_TIMEOUT_US	50000
#define MT6785_VOIP_FIRMWARE		"mediatek/mt6785-voip.bin"

static bool native_voip;
module_param(native_voip, bool, 0444);
MODULE_PARM_DESC(native_voip, "Use the native voice processing firmware");
static bool voice_low_clock;
module_param(voice_low_clock, bool, 0644);
MODULE_PARM_DESC(voice_low_clock, "Run the native voice firmware from the 26 MHz clock");
MODULE_FIRMWARE(MT6785_VOIP_FIRMWARE);

/* Voice firmware mailbox in the data TCM. */
struct mt6785_voice_mailbox {
	u32 version;		/* firmware: set once it serves the mailbox */
	u32 control;		/* host: stream generation, 0 when stopped */
	u32 status;		/* firmware: generation it runs, 0 when idle */
	u32 input_addr;		/* host: stereo microphone ring */
	u32 output_addr;	/* host: mono result ring */
	u32 frames;		/* host: ring length */
	u32 produced;		/* host: frames written to the input ring */
	u32 consumed;		/* firmware: frames written to the output ring */
	u32 position;		/* firmware: output ring position of consumed */
	u32 overruns;		/* firmware: input blocks skipped */
	u32 cycles;		/* firmware: most core cycles spent on one block */
	u32 tick;		/* host: core cycles per millisecond, 0 to poll without sleeping */
	u32 render_addr;	/* host: mono echo reference ring, 0 for none */
	u32 render_frames;	/* host: echo reference ring length */
	u32 render_produced;	/* host: frames written to the echo reference ring */
	u32 render_consumed;	/* firmware: echo reference frames processed */
};

/*
 * Mailbox status of a core that stopped on an error: the top byte tells the
 * kind, the low bits the code (runtime error of the firmware, or the Xtensa
 * EXCCAUSE of an unhandled exception).
 */
#define MT6785_VOICE_FAULT_KIND		GENMASK(31, 24)
#define MT6785_VOICE_FAULT_RUNTIME	0xfa
#define MT6785_VOICE_FAULT_EXCEPTION	0xfb

struct mt6785_adsp_mpu {
	__le32 text_addr;
	__le32 text_size;
	__le32 data_addr;
	__le32 data_size;
	__le32 shared_addr;
	__le32 shared_size;
};

struct mt6785_adsp_ipi {
	__le32 id;
	__le32 len;
	u8 reserved[8];
	u8 payload[MT6785_ADSP_IPI_BYTES - 16];
};

static_assert(sizeof(struct mt6785_adsp_ipi) == MT6785_ADSP_IPI_BYTES);

/*
 * Head of the firmware log in the shared memory; the ring positions and the
 * text follow at the offsets given here. The firmware checks magic and size.
 */
struct mt6785_adsp_log {
	__le32 magic;
	__le32 size;
	__le32 enable;
	__le32 info_offset;
	__le32 text_offset;
	__le32 text_size;
};

/* Record the firmware leaves in the shared memory before it stops on an error. */
struct mt6785_adsp_crash {
	__le32 reserved0[67];
	__le32 pc;
	__le32 cause;
	__le32 address;
	__le32 reserved1[7];
	char task[16];
	__le32 reserved2[47];
	char text[512];
};

static_assert(sizeof(struct mt6785_adsp_crash) == MT6785_ADSP_CRASH_BYTES);

enum {
	MT6785_ADSP_CLOCK_INFRA,
	MT6785_ADSP_CLOCK_26M,
	MT6785_ADSP_CLOCK_32K,
	MT6785_ADSP_CLOCK_COUNT,
};

struct mt6785_adsp {
	void __iomem *cfg;
	void __iomem *itcm;
	void __iomem *dtcm;
	struct clk_bulk_data infra_clks[MT6785_ADSP_CLOCK_COUNT];
	struct clk *mux_clk;
	struct clk *run_clk;
	struct clk *idle_clk;
	struct mtk_dvfsrc_vcore vcore;
	struct regmap *infra;
	const struct reserved_mem *shared;
	void *itcm_image;
	void *dtcm_image;
	/* Shared memory, write-combined; the native firmware's DRAM. */
	void *dram;
	struct completion boot_done;
	struct completion suspend_done;
	struct rproc *rproc;
	atomic_t voice_open;
	u32 voice_generation;
	/* Stopped by the host, firmware not yet seen idle */
	bool voice_stopping;
	/* Snapshot of the last stopped stream */
	u32 voice_blocks;
	u32 voice_render_blocks;
	u32 voice_render_frames;
	u32 voice_overruns;
	u32 voice_cycles;
	u32 voice_status;
	int ipc_irq;
	int wdt_irq;
	bool wdt_fired;
	bool running;
	bool suspended;
	/* The core does not answer: stop it without its help */
	bool failed;

	/* Users of the bootloader's firmware */
	struct mutex power_lock;	/* users, boot and sleep of the core */
	unsigned int users;
	struct delayed_work idle_work;
	u32 cold_boots;
	struct mutex tx_lock;		/* the one message slot to the core */
	const struct mt6785_adsp_client_ops *client;
	void *client_priv;
	spinlock_t sem_lock;		/* host side of the register semaphore */
	bool sem_held;
	u32 sem_timeouts;
	bool log_enable;
	struct mt6785_adsp_crash crash;
	u32 crashes;
};

static void mt6785_adsp_update(struct mt6785_adsp *dsp, u32 offset, u32 mask, bool set)
{
	u32 val = readl(dsp->cfg + offset);

	writel(set ? val | mask : val & ~mask, dsp->cfg + offset);
}

static irqreturn_t mt6785_adsp_ipc(int irq, void *data)
{
	struct mt6785_adsp *dsp = data;
	struct mt6785_adsp_ipi msg;
	void __iomem *rx = dsp->dtcm + MT6785_ADSP_DTCM_BYTES - MT6785_ADSP_RX_END_OFFSET;
	u32 id, len;

	memcpy_fromio(&msg, rx, sizeof(msg));
	mt6785_adsp_update(dsp, MT6785_ADSP_SPM_WAKE, MT6785_ADSP_SPM_WAKE_EN, false);
	writel(MT6785_ADSP_HOST_IRQ, dsp->cfg + MT6785_ADSP_HOST_IRQ_CLR);

	id = le32_to_cpu(msg.id);
	len = le32_to_cpu(msg.len);
	if (len < sizeof(__le32) || len > sizeof(msg.payload))
		return IRQ_HANDLED;

	if (id == MT6785_ADSP_IPI_AUDIO) {
		if (dsp->client)
			dsp->client->message(dsp->client_priv, msg.payload, len);
		return IRQ_HANDLED;
	}

	if (get_unaligned_le32(msg.payload) != MT6785_ADSP_CORE_ID)
		return IRQ_HANDLED;

	if (id == MT6785_ADSP_IPI_READY)
		complete(&dsp->boot_done);
	else if (id == MT6785_ADSP_IPI_SUSPEND)
		complete(&dsp->suspend_done);

	return IRQ_HANDLED;
}

static irqreturn_t mt6785_adsp_watchdog(int irq, void *data)
{
	struct rproc *rproc = data;
	struct mt6785_adsp *dsp = rproc->priv;

	mt6785_adsp_update(dsp, MT6785_ADSP_WDT, MT6785_ADSP_WDT_EN, false);
	mt6785_adsp_update(dsp, MT6785_ADSP_SPM_WAKE, MT6785_ADSP_SPM_WAKE_EN, false);
	WRITE_ONCE(dsp->wdt_fired, true);
	complete(&dsp->boot_done);
	complete(&dsp->suspend_done);
	dev_err_ratelimited(&rproc->dev, "HiFi3 watchdog fired\n");
	if (dsp->client)
		dsp->client->crashed(dsp->client_priv);

	return IRQ_HANDLED;
}

static int mt6785_adsp_send_buf(struct mt6785_adsp *dsp, u32 id, const void *buf, size_t len)
{
	void __iomem *tx = dsp->dtcm + MT6785_ADSP_DTCM_BYTES -
			   MT6785_ADSP_RX_END_OFFSET + MT6785_ADSP_IPI_BYTES;
	struct mt6785_adsp_ipi msg = {
		.id = cpu_to_le32(id),
		.len = cpu_to_le32(len),
	};
	u32 pending;
	int ret;

	if (len > sizeof(msg.payload))
		return -EINVAL;

	guard(mutex)(&dsp->tx_lock);
	ret = readl_poll_timeout(dsp->cfg + MT6785_ADSP_SW_INT_SET, pending,
				 !(pending & MT6785_ADSP_IPI_IRQ), 10,
				 MT6785_ADSP_IPI_TIMEOUT_US);
	if (ret)
		return ret;

	memcpy(msg.payload, buf, len);
	memcpy_toio(tx, &msg, sizeof(msg));
	writel(MT6785_ADSP_IPI_IRQ, dsp->cfg + MT6785_ADSP_SW_INT_SET);
	return 0;
}

static int mt6785_adsp_send(struct mt6785_adsp *dsp, u32 id, u32 value)
{
	__le32 payload = cpu_to_le32(value);

	return mt6785_adsp_send_buf(dsp, id, &payload, sizeof(payload));
}

/* The end of the shared memory holds the log, the debug area and the crash record. */
static u32 mt6785_adsp_tail(struct mt6785_adsp *dsp)
{
	return dsp->shared->size - MT6785_ADSP_TAIL_BYTES;
}

static void mt6785_adsp_log_init(struct mt6785_adsp *dsp)
{
	u32 tail = mt6785_adsp_tail(dsp);
	struct mt6785_adsp_log *log = dsp->dram + tail;
	__le64 area[] = {
		cpu_to_le64(dsp->shared->base + tail),
		cpu_to_le64(MT6785_ADSP_LOG_BYTES),
		cpu_to_le64(dsp->shared->base + tail + MT6785_ADSP_CRASH_OFFSET),
		cpu_to_le64(MT6785_ADSP_CRASH_BYTES),
		cpu_to_le64(dsp->shared->base + tail + MT6785_ADSP_DEBUG_OFFSET),
		cpu_to_le64(MT6785_ADSP_DEBUG_BYTES),
	};
	int ret;

	memset(dsp->dram + tail, 0, MT6785_ADSP_TAIL_BYTES);
	log->magic = cpu_to_le32(MT6785_ADSP_LOG_MAGIC);
	log->size = cpu_to_le32(sizeof(*log));
	log->info_offset = cpu_to_le32(MT6785_ADSP_LOG_INFO);
	log->text_offset = cpu_to_le32(MT6785_ADSP_LOG_TEXT);
	log->text_size = cpu_to_le32(MT6785_ADSP_LOG_BYTES - MT6785_ADSP_LOG_TEXT);
	/* The core reads the head after the interrupt of the message. */
	wmb();

	ret = mt6785_adsp_send_buf(dsp, MT6785_ADSP_IPI_LOG_INIT, area, sizeof(area));
	if (!ret && dsp->log_enable)
		ret = mt6785_adsp_send(dsp, MT6785_ADSP_IPI_LOG_ENABLE, 1);
	if (ret)
		dev_warn(&dsp->rproc->dev, "HiFi3 log not available: %d\n", ret);
}

/* Keep what the firmware wrote about its error; the next start clears the area. */
static void mt6785_adsp_save_crash(struct mt6785_adsp *dsp)
{
	struct mt6785_adsp_crash *crash = &dsp->crash;

	memcpy(crash, dsp->dram + mt6785_adsp_tail(dsp) + MT6785_ADSP_CRASH_OFFSET,
	       sizeof(*crash));
	dsp->crashes++;
	dev_err_ratelimited(&dsp->rproc->dev,
			    "HiFi3 stopped: pc %#x (last seen %#x) cause %#x address %#x task %*pE: %*pE\n",
			    le32_to_cpu(crash->pc), readl(dsp->cfg + MT6785_ADSP_DEBUG_PC),
			    le32_to_cpu(crash->cause), le32_to_cpu(crash->address),
			    (int)strnlen(crash->task, sizeof(crash->task)), crash->task,
			    (int)strnlen(crash->text, sizeof(crash->text)), crash->text);
}

static int mt6785_adsp_release_awake(struct mt6785_adsp *dsp)
{
	void __iomem *wake = dsp->dtcm + MT6785_ADSP_DTCM_BYTES -
			     MT6785_ADSP_SYS_EVENT_END_OFFSET;
	u32 pending;

	writel(MT6785_ADSP_SYS_RELEASE_AWAKE, wake);
	writel(MT6785_ADSP_SYS_EVENT_IRQ, dsp->cfg + MT6785_ADSP_SW_INT_SET);
	return readl_poll_timeout(dsp->cfg + MT6785_ADSP_SW_INT_SET, pending,
				  !(pending & MT6785_ADSP_SYS_EVENT_IRQ), 10,
				  MT6785_ADSP_IPI_TIMEOUT_US);
}

static void mt6785_adsp_halt(struct mt6785_adsp *dsp)
{
	disable_irq(dsp->ipc_irq);
	disable_irq(dsp->wdt_irq);
	mt6785_adsp_update(dsp, MT6785_ADSP_IO, MT6785_ADSP_RUNSTALL, true);
	mt6785_adsp_update(dsp, MT6785_ADSP_WDT, MT6785_ADSP_WDT_EN, false);
	mt6785_adsp_update(dsp, MT6785_ADSP_SPM_WAKE, MT6785_ADSP_SPM_WAKE_EN, false);
	writel(MT6785_ADSP_HOST_IRQ, dsp->cfg + MT6785_ADSP_HOST_IRQ_CLR);
	mt6785_adsp_update(dsp, MT6785_ADSP_DDR_REQ, MT6785_ADSP_DDR_EN, false);
	mt6785_adsp_update(dsp, MT6785_ADSP_SPM_REQ, MT6785_ADSP_SPM_RESOURCES, false);
}

static void mt6785_adsp_disable_clocks(struct mt6785_adsp *dsp)
{
	clk_set_parent(dsp->mux_clk, dsp->idle_clk);
	mtk_dvfsrc_vcore_vote(dsp->rproc->dev.parent, &dsp->vcore, 0);
	clk_bulk_disable_unprepare(ARRAY_SIZE(dsp->infra_clks), dsp->infra_clks);
	regmap_clear_bits(dsp->infra, MT6785_ADSP_INFRA_WAY, MT6785_ADSP_INFRA_WAY_EN);
}

/* The TCMs take no byte writes: store whole 32-bit words, padding the tail. */
static void mt6785_adsp_tcm_write(void __iomem *dst, const u8 *src, size_t filesz, size_t memsz)
{
	size_t i;

	for (i = 0; i < memsz; i += sizeof(u32)) {
		u32 word = 0;

		if (i < filesz)
			memcpy(&word, src + i, min(filesz - i, sizeof(u32)));
		__raw_writel(word, dst + i);
	}
}

static bool mt6785_adsp_in(u32 da, size_t len, u32 base, size_t size)
{
	return da >= base && len <= size && da - base <= size - len;
}

static void mt6785_adsp_restore(struct mt6785_adsp *dsp)
{
	memcpy_toio(dsp->itcm, dsp->itcm_image, MT6785_ADSP_ITCM_BYTES);
	memcpy_toio(dsp->dtcm, dsp->dtcm_image, MT6785_ADSP_DTCM_BYTES);
}

/*
 * ELF32 Xtensa image: every loadable segment lies completely in the ITCM, the
 * DTCM or the shared memory, addressed in the core's view. The core addresses
 * the shared memory at its physical address. TCM segments start on a word
 * boundary.
 */
static int mt6785_voip_load_elf(struct mt6785_adsp *dsp, const struct firmware *fw)
{
	const struct elf32_hdr *ehdr = (const void *)fw->data;
	const struct elf32_phdr *phdr;
	u32 dram_da = dsp->shared->base;
	size_t dram_size = dsp->shared->size;
	unsigned int i;

	if (fw->size < sizeof(*ehdr) || ehdr->e_ident[EI_CLASS] != ELFCLASS32 ||
	    ehdr->e_ident[EI_DATA] != ELFDATA2LSB || ehdr->e_machine != EM_XTENSA ||
	    ehdr->e_entry != MT6785_ADSP_ITCM_DA || ehdr->e_phentsize != sizeof(*phdr) ||
	    ehdr->e_phoff > fw->size ||
	    (fw->size - ehdr->e_phoff) / sizeof(*phdr) < ehdr->e_phnum)
		return -EINVAL;

	phdr = (const void *)fw->data + ehdr->e_phoff;
	for (i = 0; i < ehdr->e_phnum; i++) {
		u32 da = phdr[i].p_paddr, memsz = phdr[i].p_memsz;

		if (phdr[i].p_type != PT_LOAD || !memsz)
			continue;
		if (phdr[i].p_filesz > memsz || phdr[i].p_offset > fw->size ||
		    phdr[i].p_filesz > fw->size - phdr[i].p_offset)
			return -EINVAL;

		if (mt6785_adsp_in(da, memsz, dram_da, dram_size))
			continue;
		if (!IS_ALIGNED(da, sizeof(u32)) ||
		    (!mt6785_adsp_in(da, ALIGN(memsz, sizeof(u32)), MT6785_ADSP_ITCM_DA,
				     MT6785_ADSP_ITCM_BYTES) &&
		     !mt6785_adsp_in(da, ALIGN(memsz, sizeof(u32)), MT6785_ADSP_DTCM_DA,
				     MT6785_ADSP_DTCM_BYTES)))
			return -EINVAL;
	}

	for (i = 0; i < ehdr->e_phnum; i++) {
		const u8 *src = fw->data + phdr[i].p_offset;
		u32 da = phdr[i].p_paddr, filesz = phdr[i].p_filesz, memsz = phdr[i].p_memsz;

		if (phdr[i].p_type != PT_LOAD || !memsz)
			continue;

		if (mt6785_adsp_in(da, memsz, dram_da, dram_size)) {
			void *dst = dsp->dram + (da - dram_da);

			memcpy(dst, src, filesz);
			memset(dst + filesz, 0, memsz - filesz);
		} else if (da >= MT6785_ADSP_ITCM_DA) {
			mt6785_adsp_tcm_write(dsp->itcm + (da - MT6785_ADSP_ITCM_DA), src, filesz,
					      memsz);
		} else {
			mt6785_adsp_tcm_write(dsp->dtcm + (da - MT6785_ADSP_DTCM_DA), src, filesz,
					      memsz);
		}
	}

	/* The core fetches the shared memory only after the next register write. */
	wmb();
	return 0;
}

static int mt6785_voip_load(struct rproc *rproc)
{
	struct mt6785_adsp *dsp = rproc->priv;
	struct mt6785_voice_mailbox __iomem *mailbox = dsp->dtcm + MT6785_VOICE_MBOX_OFFSET;
	const struct firmware *fw;
	unsigned int i;
	int ret;

	ret = request_firmware_direct(&fw, MT6785_VOIP_FIRMWARE, rproc->dev.parent);
	if (ret)
		return ret;

	if (fw->size >= SELFMAG && !memcmp(fw->data, ELFMAG, SELFMAG)) {
		ret = mt6785_voip_load_elf(dsp, fw);
	} else if (!fw->size || fw->size > MT6785_ADSP_ITCM_BYTES || !IS_ALIGNED(fw->size, 4)) {
		/* A plain image is the ITCM content from its start. */
		ret = -EINVAL;
	} else {
		__iowrite32_copy(dsp->itcm, fw->data, fw->size / sizeof(u32));
	}
	if (ret) {
		dev_err(&rproc->dev, "Invalid voice firmware image\n");
		goto release;
	}

	/* The TCMs take no byte writes: clear whole 32-bit words. */
	for (i = 0; i < sizeof(*mailbox) / sizeof(u32); i++)
		writel(0, (u32 __iomem *)mailbox + i);
	writel(clk_get_rate(dsp->mux_clk) / MSEC_PER_SEC, &mailbox->tick);
release:
	release_firmware(fw);
	return ret;
}

static int mt6785_adsp_attach(struct rproc *rproc)
{
	struct mt6785_adsp *dsp = rproc->priv;
	struct mt6785_adsp_mpu mpu;
	struct mt6785_voice_mailbox __iomem *mailbox = dsp->dtcm + MT6785_VOICE_MBOX_OFFSET;
	void __iomem *info = dsp->dtcm + MT6785_ADSP_DTCM_BYTES - MT6785_ADSP_MPU_END_OFFSET;
	void __iomem *time = dsp->dtcm + MT6785_ADSP_DTCM_BYTES -
			     MT6785_ADSP_TIMESYNC_END_OFFSET;
	u32 ack, mask = MT6785_ADSP_SPM_RESOURCES | MT6785_ADSP_SPM_ACK_DDR;
	int ret;

	ret = regmap_set_bits(dsp->infra, MT6785_ADSP_INFRA_WAY, MT6785_ADSP_INFRA_WAY_EN);
	if (ret)
		return ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(dsp->infra_clks), dsp->infra_clks);
	if (ret)
		goto disable_way;

	mtk_dvfsrc_vcore_vote(rproc->dev.parent, &dsp->vcore,
			      clk_get_rate(native_voip && voice_low_clock ?
					   dsp->idle_clk : dsp->run_clk));
	ret = clk_set_parent(dsp->mux_clk, native_voip && voice_low_clock ?
			     dsp->idle_clk : dsp->run_clk);
	if (ret)
		goto disable_clocks;

	if (!(readl(dsp->cfg + MT6785_ADSP_IO) & MT6785_ADSP_RUNSTALL)) {
		ret = -EBUSY;
		goto disable_clocks;
	}

	mt6785_adsp_update(dsp, MT6785_ADSP_RESET, MT6785_ADSP_RESET_MASK, true);
	udelay(1);
	mt6785_adsp_update(dsp, MT6785_ADSP_RESET, MT6785_ADSP_RESET_MASK, false);

	if (dsp->suspended) {
		u32 version = readl(time + MT6785_ADSP_TIMESYNC_VERSION);

		writel(MT6785_ADSP_RESUME_MARK, dsp->cfg + MT6785_ADSP_BOOT_MARK);
		writel(0, time + MT6785_ADSP_TIMESYNC_FREEZE);
		writel((version + 1) & MT6785_ADSP_TIMESYNC_VERSION_MASK,
		       time + MT6785_ADSP_TIMESYNC_VERSION);
	} else if (dsp->itcm_image) {
		writel(0, dsp->cfg + MT6785_ADSP_BOOT_MARK);
		memcpy_toio(dsp->itcm, dsp->itcm_image, MT6785_ADSP_ITCM_BYTES);
		memcpy_toio(dsp->dtcm, dsp->dtcm_image, MT6785_ADSP_DTCM_BYTES);
	}

	memcpy_fromio(&mpu, info, sizeof(mpu));
	if (!mpu.text_addr || !mpu.text_size) {
		ret = -EINVAL;
		goto disable_clocks;
	}

	/* Save TCM contents before firmware can overwrite its boot data. */
	if (!dsp->itcm_image) {
		void *image;

		image = devm_kmalloc(rproc->dev.parent,
				     MT6785_ADSP_ITCM_BYTES + MT6785_ADSP_DTCM_BYTES,
				     GFP_KERNEL);
		if (!image) {
			ret = -ENOMEM;
			goto disable_clocks;
		}

		dsp->itcm_image = image;
		dsp->dtcm_image = image + MT6785_ADSP_ITCM_BYTES;
		memcpy_fromio(dsp->itcm_image, dsp->itcm, MT6785_ADSP_ITCM_BYTES);
		memcpy_fromio(dsp->dtcm_image, dsp->dtcm, MT6785_ADSP_DTCM_BYTES);
	}

	mpu.shared_addr = cpu_to_le32(dsp->shared->base);
	mpu.shared_size = cpu_to_le32(dsp->shared->size);
	memcpy_toio(info, &mpu, sizeof(mpu));
	if (native_voip) {
		ret = mt6785_voip_load(rproc);
		if (ret)
			goto disable_clocks;
	}

	writel(MT6785_ADSP_HOST_IRQ, dsp->cfg + MT6785_ADSP_HOST_IRQ_CLR);
	reinit_completion(&dsp->boot_done);
	WRITE_ONCE(dsp->wdt_fired, false);
	enable_irq(dsp->wdt_irq);
	enable_irq(dsp->ipc_irq);

	mt6785_adsp_update(dsp, MT6785_ADSP_SPM_REQ, MT6785_ADSP_SPM_RESOURCES, true);
	mt6785_adsp_update(dsp, MT6785_ADSP_DDR_REQ, MT6785_ADSP_DDR_EN, true);
	ret = readl_poll_timeout(dsp->cfg + MT6785_ADSP_SPM_ACK, ack,
				 (ack & mask) == mask, 10, MT6785_ADSP_SPM_TIMEOUT_US);
	if (ret) {
		dev_err(&rproc->dev, "SPM did not acknowledge HiFi3 power request\n");
		goto halt;
	}

	mt6785_adsp_update(dsp, MT6785_ADSP_IO, MT6785_ADSP_RUNSTALL, false);
	if (native_voip) {
		ret = readl_poll_timeout(&mailbox->version, ack, ack == MT6785_VOICE_MBOX_VERSION,
					 25, MT6785_ADSP_SPM_TIMEOUT_US);
		if (ret) {
			dev_err(&rproc->dev, "Voice firmware timeout at PC %#x\n",
				readl(dsp->cfg + MT6785_ADSP_DEBUG_PC));
			goto halt;
		}

		WRITE_ONCE(dsp->voice_stopping, false);
		WRITE_ONCE(dsp->running, true);
		dev_info(&rproc->dev, "HiFi3 voice firmware is ready\n");
		return 0;
	}

	if (!wait_for_completion_timeout(&dsp->boot_done,
					 msecs_to_jiffies(MT6785_ADSP_BOOT_TIMEOUT_MS))) {
		dev_err(&rproc->dev,
			"HiFi3 ready timeout: pc=%#x io=%#x gates=%#x bus=%#x clock=%lu\n",
			readl(dsp->cfg + MT6785_ADSP_DEBUG_PC),
			readl(dsp->cfg + MT6785_ADSP_IO),
			readl(dsp->cfg + MT6785_ADSP_CLOCK_CONTROL),
			readl(dsp->cfg + MT6785_ADSP_BUS_PENDING),
			clk_get_rate(dsp->mux_clk));
		ret = -ETIMEDOUT;
		goto halt;
	}

	if (READ_ONCE(dsp->wdt_fired)) {
		ret = -EIO;
		goto halt;
	}

	ret = mt6785_adsp_release_awake(dsp);
	if (ret)
		dev_warn(&rproc->dev, "HiFi3 did not acknowledge the wake lock release\n");

	/* A resumed core still knows everything it was told before. */
	if (!dsp->suspended) {
		dsp->cold_boots++;
		mt6785_adsp_log_init(dsp);
		dev_info(&rproc->dev, "HiFi3 is ready\n");
	}
	dsp->suspended = false;
	dsp->failed = false;

	WRITE_ONCE(dsp->running, true);
	return 0;

halt:
	mt6785_adsp_halt(dsp);
	if (native_voip)
		mt6785_adsp_restore(dsp);
	/* The next attempt starts from the saved images. */
	dsp->suspended = false;
disable_clocks:
	mt6785_adsp_disable_clocks(dsp);
	return ret;
disable_way:
	regmap_clear_bits(dsp->infra, MT6785_ADSP_INFRA_WAY, MT6785_ADSP_INFRA_WAY_EN);
	return ret;
}

static int mt6785_adsp_stop(struct rproc *rproc)
{
	struct mt6785_adsp *dsp = rproc->priv;

	/* The remoteproc core does not know that the client let it sleep. */
	if (!READ_ONCE(dsp->running))
		return 0;

	/* No semaphore access once the clocks are off. */
	scoped_guard(spinlock_irqsave, &dsp->sem_lock)
		WRITE_ONCE(dsp->running, false);

	if (!native_voip && !dsp->suspended)
		mt6785_adsp_save_crash(dsp);

	mt6785_adsp_halt(dsp);
	if (native_voip)
		mt6785_adsp_restore(dsp);
	mt6785_adsp_disable_clocks(dsp);
	return 0;
}

/* Put the firmware to sleep; it continues from there at the next start. */
static int mt6785_adsp_sleep(struct mt6785_adsp *dsp)
{
	void __iomem *status = dsp->dtcm + MT6785_ADSP_DTCM_BYTES -
			       MT6785_ADSP_STATUS_END_OFFSET;
	u32 state, idle = MT6785_ADSP_SLEEP_WFI | MT6785_ADSP_SLEEP_AXI_IDLE;
	int ret;

	reinit_completion(&dsp->suspend_done);
	ret = mt6785_adsp_send(dsp, MT6785_ADSP_IPI_SUSPEND, MT6785_ADSP_CORE_ID);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&dsp->suspend_done,
					 msecs_to_jiffies(MT6785_ADSP_SUSPEND_TIMEOUT_MS)))
		return -ETIMEDOUT;
	if (READ_ONCE(dsp->wdt_fired))
		return -EIO;

	return readl_poll_timeout(dsp->cfg + MT6785_ADSP_SLEEP_STATUS, state,
				  (state & idle) == idle &&
				  readl(status) == MT6785_ADSP_STATUS_SUSPENDED,
				  100, MT6785_ADSP_SPM_TIMEOUT_US);
}

static int mt6785_adsp_detach(struct rproc *rproc)
{
	struct mt6785_adsp *dsp = rproc->priv;
	int ret;

	if (native_voip)
		return mt6785_adsp_stop(rproc);

	/* Without its cooperation the core is stopped and starts from the saved images. */
	if (!READ_ONCE(dsp->wdt_fired) && !dsp->failed) {
		ret = mt6785_adsp_sleep(dsp);
		if (ret)
			dev_err(&rproc->dev, "HiFi3 does not go to sleep: %d\n", ret);
		else
			dsp->suspended = true;
	}

	return mt6785_adsp_stop(rproc);
}

static const struct rproc_ops mt6785_adsp_ops = {
	.attach = mt6785_adsp_attach,
	.detach = mt6785_adsp_detach,
	.stop = mt6785_adsp_stop,
};

struct mt6785_adsp *mt6785_adsp_get(struct device_node *np)
{
	struct platform_device *pdev;
	struct mt6785_adsp *dsp;

	pdev = of_find_device_by_node(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	dsp = platform_get_drvdata(pdev);
	if (!dsp) {
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	return dsp;
}
EXPORT_SYMBOL_GPL(mt6785_adsp_get);

void mt6785_adsp_put(struct mt6785_adsp *dsp)
{
	put_device(dsp->rproc->dev.parent);
}
EXPORT_SYMBOL_GPL(mt6785_adsp_put);

/*
 * Power of the core for its client. The remoteproc core only sees the first
 * start: it would log each sleep of the firmware between two sounds.
 */
static int mt6785_adsp_power_on(struct mt6785_adsp *dsp)
{
	if (dsp->rproc->state == RPROC_DETACHED)
		return rproc_boot(dsp->rproc);
	return mt6785_adsp_attach(dsp->rproc);
}

static void mt6785_adsp_power_off(struct mt6785_adsp *dsp)
{
	if (READ_ONCE(dsp->running))
		mt6785_adsp_detach(dsp->rproc);
}

/*
 * Messages of the audio tasks go to one client. The callbacks run in interrupt
 * context and stay registered until the client passes NULL.
 */
int mt6785_adsp_set_client(struct mt6785_adsp *dsp, const struct mt6785_adsp_client_ops *ops,
			   void *priv)
{
	if (native_voip)
		return -EOPNOTSUPP;

	guard(mutex)(&dsp->power_lock);
	if (dsp->users || (ops && dsp->client))
		return -EBUSY;

	/* The interrupts are only enabled while the core runs. */
	cancel_delayed_work(&dsp->idle_work);
	mt6785_adsp_power_off(dsp);
	dsp->client_priv = priv;
	dsp->client = ops;
	return 0;
}
EXPORT_SYMBOL_GPL(mt6785_adsp_set_client);

/*
 * Start or wake the core for the audio tasks. @boots changes when the core
 * started from its images and knows nothing about earlier messages. Call from
 * a context without pending signals, such as a workqueue.
 */
int mt6785_adsp_request(struct mt6785_adsp *dsp, u32 *boots)
{
	int ret;

	guard(mutex)(&dsp->power_lock);
	/* A core that died without users is still there until the idle time is over. */
	if (!dsp->users && READ_ONCE(dsp->wdt_fired))
		mt6785_adsp_power_off(dsp);
	if (!READ_ONCE(dsp->running)) {
		ret = mt6785_adsp_power_on(dsp);
		if (ret)
			return ret;
	}
	dsp->users++;
	*boots = dsp->cold_boots;
	return 0;
}
EXPORT_SYMBOL_GPL(mt6785_adsp_request);

/* @failed: the core did not behave, stop it now and start it from its images next time. */
void mt6785_adsp_release(struct mt6785_adsp *dsp, bool failed)
{
	guard(mutex)(&dsp->power_lock);
	if (WARN_ON(!dsp->users))
		return;

	dsp->failed |= failed;
	if (--dsp->users)
		return;

	/* Stop a failed core here: the caller may start it again at once. */
	if (dsp->failed)
		mt6785_adsp_power_off(dsp);
	else
		mod_delayed_work(system_wq, &dsp->idle_work,
				 msecs_to_jiffies(MT6785_ADSP_IDLE_MS));
}
EXPORT_SYMBOL_GPL(mt6785_adsp_release);

static void mt6785_adsp_idle_work(struct work_struct *work)
{
	struct mt6785_adsp *dsp = container_of(work, struct mt6785_adsp, idle_work.work);

	guard(mutex)(&dsp->power_lock);
	if (!dsp->users)
		mt6785_adsp_power_off(dsp);
}

/* Send a message to the audio tasks. May sleep. */
int mt6785_adsp_audio_message(struct mt6785_adsp *dsp, const void *msg, size_t len)
{
	if (!READ_ONCE(dsp->running) || READ_ONCE(dsp->wdt_fired))
		return -EIO;

	return mt6785_adsp_send_buf(dsp, MT6785_ADSP_IPI_AUDIO, msg, len);
}
EXPORT_SYMBOL_GPL(mt6785_adsp_audio_message);

/* Shared memory for messages and audio buffers, write-combined for the host. */
void *mt6785_adsp_shared_memory(struct mt6785_adsp *dsp, dma_addr_t *addr, size_t *size)
{
	*addr = dsp->shared->base;
	*size = mt6785_adsp_tail(dsp);
	return dsp->dram;
}
EXPORT_SYMBOL_GPL(mt6785_adsp_shared_memory);

/*
 * The firmware switches audio memory interfaces and their interrupts itself.
 * It guards its accesses to the enable registers with a hardware semaphore,
 * which the host has to take for a read-modify-write of these registers as
 * long as the core runs. Each side toggles its request bit by writing one and
 * owns the semaphore when the bit reads back as one.
 */
void mt6785_adsp_lock_registers(struct mt6785_adsp *dsp, unsigned long *flags)
	__acquires(&dsp->sem_lock)
{
	void __iomem *sem = dsp->cfg + MT6785_ADSP_SEMAPHORE;
	unsigned int us;

	spin_lock_irqsave(&dsp->sem_lock, *flags);
	dsp->sem_held = false;
	if (!dsp->running || native_voip)
		return;

	for (us = 0; us < MT6785_ADSP_SEM_TIMEOUT_US; us++) {
		writel(MT6785_ADSP_SEM_AFE_HOST, sem);
		if (readl(sem) & MT6785_ADSP_SEM_AFE_HOST) {
			dsp->sem_held = true;
			return;
		}
		udelay(1);
	}
	/* The core died with the semaphore: nobody else writes the registers. */
	dsp->sem_timeouts++;
}
EXPORT_SYMBOL_GPL(mt6785_adsp_lock_registers);

void mt6785_adsp_unlock_registers(struct mt6785_adsp *dsp, unsigned long flags)
	__releases(&dsp->sem_lock)
{
	if (dsp->sem_held)
		writel(MT6785_ADSP_SEM_AFE_HOST, dsp->cfg + MT6785_ADSP_SEMAPHORE);
	spin_unlock_irqrestore(&dsp->sem_lock, flags);
}
EXPORT_SYMBOL_GPL(mt6785_adsp_unlock_registers);

int mt6785_adsp_voice_open(struct mt6785_adsp *dsp)
{
	int ret;

	if (!native_voip)
		return -EOPNOTSUPP;
	if (atomic_cmpxchg(&dsp->voice_open, 0, 1))
		return -EBUSY;

	ret = rproc_boot(dsp->rproc);
	if (ret)
		atomic_set(&dsp->voice_open, 0);

	return ret;
}
EXPORT_SYMBOL_GPL(mt6785_adsp_voice_open);

void mt6785_adsp_voice_close(struct mt6785_adsp *dsp)
{
	rproc_detach(dsp->rproc);
	atomic_set(&dsp->voice_open, 0);
}
EXPORT_SYMBOL_GPL(mt6785_adsp_voice_close);

int mt6785_adsp_voice_start(struct mt6785_adsp *dsp,
			    const struct mt6785_adsp_voice_stream *stream)
{
	struct mt6785_voice_mailbox __iomem *mailbox = dsp->dtcm + MT6785_VOICE_MBOX_OFFSET;

	if (!READ_ONCE(dsp->running))
		return -EIO;
	if (READ_ONCE(dsp->voice_stopping))
		return -EBUSY;
	if (!stream->frames || stream->frames % MT6785_ADSP_VOICE_BLOCK ||
	    stream->input_addr % 4 || stream->output_addr % 4)
		return -EINVAL;
	if (stream->render_addr &&
	    (!stream->render_frames || stream->render_frames % MT6785_ADSP_VOICE_BLOCK ||
	     stream->render_addr % 4))
		return -EINVAL;

	if (!++dsp->voice_generation)
		++dsp->voice_generation;

	writel(stream->input_addr, &mailbox->input_addr);
	writel(stream->output_addr, &mailbox->output_addr);
	writel(stream->frames, &mailbox->frames);
	writel(0, &mailbox->produced);
	writel(0, &mailbox->consumed);
	writel(0, &mailbox->position);
	writel(0, &mailbox->overruns);
	writel(0, &mailbox->cycles);
	writel(stream->render_addr, &mailbox->render_addr);
	writel(stream->render_addr ? stream->render_frames : 0, &mailbox->render_frames);
	writel(0, &mailbox->render_produced);
	writel(0, &mailbox->render_consumed);
	/* The firmware reads the stream description after the generation. */
	writel(dsp->voice_generation, &mailbox->control);
	return 0;
}
EXPORT_SYMBOL_GPL(mt6785_adsp_voice_start);

/*
 * Ask the firmware to stop the stream. It finishes the block in progress
 * first: mt6785_adsp_voice_sync() waits for that before the rings may be
 * reused or freed.
 */
void mt6785_adsp_voice_stop(struct mt6785_adsp *dsp)
{
	struct mt6785_voice_mailbox __iomem *mailbox = dsp->dtcm + MT6785_VOICE_MBOX_OFFSET;

	writel(0, &mailbox->control);
	WRITE_ONCE(dsp->voice_stopping, true);
}
EXPORT_SYMBOL_GPL(mt6785_adsp_voice_stop);

/* Wait until a stopped stream no longer accesses its rings. May sleep. */
int mt6785_adsp_voice_sync(struct mt6785_adsp *dsp)
{
	struct mt6785_voice_mailbox __iomem *mailbox = dsp->dtcm + MT6785_VOICE_MBOX_OFFSET;
	u32 status;
	int ret;

	if (!READ_ONCE(dsp->voice_stopping))
		return 0;

	ret = readl_poll_timeout(&mailbox->status, status, !status, 100,
				 MT6785_VOICE_STOP_TIMEOUT_US);
	if (ret) {
		u32 kind = FIELD_GET(MT6785_VOICE_FAULT_KIND, status);

		if (kind == MT6785_VOICE_FAULT_RUNTIME || kind == MT6785_VOICE_FAULT_EXCEPTION)
			dev_err_ratelimited(&dsp->rproc->dev,
					    "Voice firmware %s %#lx at PC %#x\n",
					    kind == MT6785_VOICE_FAULT_RUNTIME ? "error" : "exception",
					    status & ~MT6785_VOICE_FAULT_KIND,
					    readl(dsp->cfg + MT6785_ADSP_DEBUG_PC));
		else
			dev_warn_ratelimited(&dsp->rproc->dev,
					     "Voice firmware did not stop at PC %#x\n",
					     readl(dsp->cfg + MT6785_ADSP_DEBUG_PC));
	}
	dsp->voice_status = status;

	dsp->voice_blocks = readl(&mailbox->consumed) / MT6785_ADSP_VOICE_BLOCK;
	dsp->voice_render_blocks = readl(&mailbox->render_consumed) / MT6785_ADSP_VOICE_BLOCK;
	dsp->voice_render_frames = readl(&mailbox->render_produced);
	dsp->voice_overruns = readl(&mailbox->overruns);
	dsp->voice_cycles = readl(&mailbox->cycles);

	/* A firmware that does not stop keeps the rings: never start a stream on them again. */
	if (!ret)
		WRITE_ONCE(dsp->voice_stopping, false);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6785_adsp_voice_sync);

void mt6785_adsp_voice_produced(struct mt6785_adsp *dsp, u32 frames, u32 render_frames)
{
	struct mt6785_voice_mailbox __iomem *mailbox = dsp->dtcm + MT6785_VOICE_MBOX_OFFSET;

	/*
	 * The firmware hands all complete echo reference blocks to the echo
	 * canceller before it processes a microphone block: publish the echo
	 * reference first.
	 */
	writel(render_frames, &mailbox->render_produced);
	writel(frames, &mailbox->produced);
}
EXPORT_SYMBOL_GPL(mt6785_adsp_voice_produced);

u32 mt6785_adsp_voice_position(struct mt6785_adsp *dsp)
{
	struct mt6785_voice_mailbox __iomem *mailbox = dsp->dtcm + MT6785_VOICE_MBOX_OFFSET;

	return readl(&mailbox->position);
}
EXPORT_SYMBOL_GPL(mt6785_adsp_voice_position);

static int mt6785_voice_stats_show(struct seq_file *m, void *unused)
{
	struct mt6785_adsp *dsp = m->private;

	seq_printf(m, "clock: %lu\nblocks: %u\nrender frames: %u\nrender blocks: %u\n"
		   "overruns: %u\ncycles per block: %u\nstatus: %#x\n",
		   clk_get_rate(dsp->mux_clk), dsp->voice_blocks, dsp->voice_render_frames,
		   dsp->voice_render_blocks, dsp->voice_overruns, dsp->voice_cycles,
		   dsp->voice_status);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6785_voice_stats);

/* The shared memory as the core left it; the core writes back its cache lines itself. */
static ssize_t mt6785_adsp_memory_read(struct file *file, char __user *buf, size_t count,
				       loff_t *ppos)
{
	struct mt6785_adsp *dsp = file->private_data;

	return simple_read_from_buffer(buf, count, ppos, dsp->dram, dsp->shared->size);
}

static const struct file_operations mt6785_adsp_memory_fops = {
	.open = simple_open,
	.read = mt6785_adsp_memory_read,
	.llseek = default_llseek,
};

static void mt6785_adsp_shutdown(void *data)
{
	struct mt6785_adsp *dsp = data;

	if (!native_voip)
		mt6785_adsp_power_off(dsp);
}

/* The last text the firmware logged, oldest first; needs firmware_log_enable. */
static int mt6785_adsp_log_show(struct seq_file *m, void *unused)
{
	struct mt6785_adsp *dsp = m->private;
	void *log = dsp->dram + mt6785_adsp_tail(dsp);
	__le32 *read_pos = log + MT6785_ADSP_LOG_READ_POS;
	u32 size = MT6785_ADSP_LOG_BYTES - MT6785_ADSP_LOG_TEXT;
	u32 pos = le32_to_cpup(log + MT6785_ADSP_LOG_WRITE_POS);
	const char *text = log + MT6785_ADSP_LOG_TEXT;
	u32 i;

	if (pos >= size)
		return -EIO;
	for (i = 0; i < size; i++) {
		char c = text[(pos + i) % size];

		if (c)
			seq_putc(m, c);
	}
	/* The firmware stops to write when nobody reads. */
	*read_pos = cpu_to_le32(pos);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6785_adsp_log);

static int mt6785_adsp_log_enable_get(void *data, u64 *val)
{
	struct mt6785_adsp *dsp = data;

	*val = dsp->log_enable;
	return 0;
}

static int mt6785_adsp_log_enable_set(void *data, u64 val)
{
	struct mt6785_adsp *dsp = data;

	guard(mutex)(&dsp->power_lock);
	dsp->log_enable = val;
	/* A sleeping core gets the setting with its next cold start. */
	if (!READ_ONCE(dsp->running))
		return 0;
	return mt6785_adsp_send(dsp, MT6785_ADSP_IPI_LOG_ENABLE, dsp->log_enable);
}
DEFINE_DEBUGFS_ATTRIBUTE(mt6785_adsp_log_enable_fops, mt6785_adsp_log_enable_get,
			 mt6785_adsp_log_enable_set, "%llu\n");

static int mt6785_adsp_state_show(struct seq_file *m, void *unused)
{
	struct mt6785_adsp *dsp = m->private;
	struct mt6785_adsp_crash *crash = &dsp->crash;

	seq_printf(m, "running: %d\nusers: %u\nboots: %u\nsemaphore timeouts: %u\ncrashes: %u\n",
		   dsp->running, dsp->users, dsp->cold_boots, dsp->sem_timeouts, dsp->crashes);
	if (dsp->crashes)
		seq_printf(m, "last crash: pc %#x cause %#x address %#x task %*pE: %*pE\n",
			   le32_to_cpu(crash->pc), le32_to_cpu(crash->cause),
			   le32_to_cpu(crash->address),
			   (int)strnlen(crash->task, sizeof(crash->task)), crash->task,
			   (int)strnlen(crash->text, sizeof(crash->text)), crash->text);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6785_adsp_state);

static int mt6785_adsp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct reserved_mem *shared;
	struct device_node *node;
	struct mt6785_adsp *dsp;
	struct rproc *rproc;
	struct resource *res;
	u32 loaded, sysram, size;
	int ret;

	node = of_parse_phandle(dev->of_node, "mediatek,boot-info", 0);
	ret = of_property_read_u32(node, "load", &loaded);
	of_node_put(node);
	if (ret || loaded != 1)
		return dev_err_probe(dev, -ENODEV, "HiFi3 firmware was not loaded\n");

	if (of_property_read_u32(dev->of_node, "sysram", &sysram) ||
	    of_property_read_u32(dev->of_node, "sysram_size", &size) ||
	    !sysram || !size)
		return dev_err_probe(dev, -ENODEV, "Missing HiFi3 firmware memory handoff\n");

	node = of_parse_phandle(dev->of_node, "memory-region", 0);
	shared = of_reserved_mem_lookup(node);
	of_node_put(node);
	if (!shared || !shared->size || shared->size > U32_MAX ||
	    shared->base > U32_MAX - (shared->size - 1))
		return dev_err_probe(dev, -EINVAL, "Invalid HiFi3 shared memory\n");

	rproc = devm_rproc_alloc(dev, "mt6785-adsp", &mt6785_adsp_ops, NULL, sizeof(*dsp));
	if (!rproc)
		return -ENOMEM;

	dsp = rproc->priv;
	dsp->shared = shared;
	dsp->cfg = devm_platform_ioremap_resource_byname(pdev, "cfg");
	if (IS_ERR(dsp->cfg))
		return PTR_ERR(dsp->cfg);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "itcm");
	if (!res || resource_size(res) != MT6785_ADSP_ITCM_BYTES)
		return -EINVAL;
	dsp->itcm = devm_ioremap_resource(dev, res);
	if (IS_ERR(dsp->itcm))
		return PTR_ERR(dsp->itcm);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dtcm");
	if (!res || resource_size(res) != MT6785_ADSP_DTCM_BYTES)
		return -EINVAL;
	dsp->dtcm = devm_ioremap_resource(dev, res);
	if (IS_ERR(dsp->dtcm))
		return PTR_ERR(dsp->dtcm);

	/*
	 * The bootloader's firmware DRAM takes no writes from the host; the
	 * native firmware is loaded into the shared memory instead.
	 */
	if (shared->size <= MT6785_ADSP_TAIL_BYTES)
		return dev_err_probe(dev, -EINVAL, "HiFi3 shared memory too small\n");
	dsp->dram = devm_memremap(dev, shared->base, shared->size, MEMREMAP_WC);
	if (IS_ERR(dsp->dram))
		return PTR_ERR(dsp->dram);

	dsp->infra = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
	if (IS_ERR(dsp->infra))
		return PTR_ERR(dsp->infra);

	dsp->infra_clks[MT6785_ADSP_CLOCK_INFRA].id = "infra";
	dsp->infra_clks[MT6785_ADSP_CLOCK_26M].id = "timer-26m";
	dsp->infra_clks[MT6785_ADSP_CLOCK_32K].id = "timer-32k";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(dsp->infra_clks), dsp->infra_clks);
	if (ret)
		return dev_err_probe(dev, ret, "Missing infrastructure clock\n");

	dsp->mux_clk = devm_clk_get(dev, "mux");
	if (IS_ERR(dsp->mux_clk))
		return dev_err_probe(dev, PTR_ERR(dsp->mux_clk), "Missing clock mux\n");

	dsp->run_clk = devm_clk_get(dev, "run");
	if (IS_ERR(dsp->run_clk))
		return dev_err_probe(dev, PTR_ERR(dsp->run_clk), "Missing run clock\n");

	dsp->idle_clk = devm_clk_get(dev, "idle");
	if (IS_ERR(dsp->idle_clk))
		return dev_err_probe(dev, PTR_ERR(dsp->idle_clk), "Missing idle clock\n");

	ret = devm_mtk_dvfsrc_vcore_init(dev, &dsp->vcore);
	if (ret)
		return ret;

	init_completion(&dsp->boot_done);
	init_completion(&dsp->suspend_done);
	mutex_init(&dsp->power_lock);
	mutex_init(&dsp->tx_lock);
	spin_lock_init(&dsp->sem_lock);
	dsp->ipc_irq = platform_get_irq_byname(pdev, "ipc");
	if (dsp->ipc_irq < 0)
		return dsp->ipc_irq;

	dsp->wdt_irq = platform_get_irq_byname(pdev, "watchdog");
	if (dsp->wdt_irq < 0)
		return dsp->wdt_irq;

	ret = devm_request_irq(dev, dsp->ipc_irq, mt6785_adsp_ipc, IRQF_NO_AUTOEN,
			       "mt6785-adsp-ipc", dsp);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request IPC IRQ\n");

	ret = devm_request_irq(dev, dsp->wdt_irq, mt6785_adsp_watchdog, IRQF_NO_AUTOEN,
			       "mt6785-adsp-watchdog", rproc);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request watchdog IRQ\n");

	rproc->state = RPROC_DETACHED;
	rproc->auto_boot = false;
	rproc->sysfs_read_only = true;
	dsp->rproc = rproc;
	atomic_set(&dsp->voice_open, 0);
	ret = devm_rproc_add(dev, rproc);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, mt6785_adsp_shutdown, dsp);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &dsp->idle_work, mt6785_adsp_idle_work);
	if (ret)
		return ret;

	if (native_voip) {
		debugfs_create_file("voice", 0400, rproc->dbg_dir, dsp, &mt6785_voice_stats_fops);
	} else {
		debugfs_create_file("core", 0400, rproc->dbg_dir, dsp, &mt6785_adsp_state_fops);
		debugfs_create_file("firmware_log", 0400, rproc->dbg_dir, dsp,
				    &mt6785_adsp_log_fops);
		debugfs_create_file_unsafe("firmware_log_enable", 0600, rproc->dbg_dir, dsp,
					   &mt6785_adsp_log_enable_fops);
	}
	debugfs_create_file_size("memory", 0400, rproc->dbg_dir, dsp, &mt6785_adsp_memory_fops,
				 shared->size);

	platform_set_drvdata(pdev, dsp);
	return 0;
}

static int mt6785_adsp_suspend(struct device *dev)
{
	struct mt6785_adsp *dsp = dev_get_drvdata(dev);

	if (native_voip)
		return READ_ONCE(dsp->running) ? -EBUSY : 0;

	guard(mutex)(&dsp->power_lock);
	if (!READ_ONCE(dsp->running))
		return 0;

	/* The audio registers lose their power in system sleep: the tasks must not run. */
	if (dsp->users)
		return -EBUSY;

	cancel_delayed_work(&dsp->idle_work);
	mt6785_adsp_power_off(dsp);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6785_adsp_pm, mt6785_adsp_suspend, NULL);

static const struct of_device_id mt6785_adsp_of_match[] = {
	{ .compatible = "mediatek,mt6785-adsp" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6785_adsp_of_match);

static struct platform_driver mt6785_adsp_driver = {
	.probe = mt6785_adsp_probe,
	.driver = {
		.name = "mt6785-adsp",
		.suppress_bind_attrs = true,
		.of_match_table = mt6785_adsp_of_match,
		.pm = pm_sleep_ptr(&mt6785_adsp_pm),
	},
};
module_platform_driver(mt6785_adsp_driver);

MODULE_DESCRIPTION("MediaTek MT6785 HiFi3 remote processor driver");
MODULE_LICENSE("GPL");
