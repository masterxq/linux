// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6785 single-core HiFi3 remote processor */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/mt6785-adsp.h>
#include <linux/soc/mediatek/dvfsrc.h>
#include <linux/unaligned.h>

#include "mt6785-adsp-regs.h"

#define MT6785_ADSP_BOOT_TIMEOUT_MS	1000
#define MT6785_ADSP_SUSPEND_TIMEOUT_MS	2000
#define MT6785_ADSP_IPI_TIMEOUT_US	1000
#define MT6785_ADSP_SPM_TIMEOUT_US	10000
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
	/* Shared memory as the native firmware's DRAM, write-combined. */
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
	if (len < sizeof(__le32) || len > sizeof(msg.payload) ||
	    get_unaligned_le32(msg.payload) != MT6785_ADSP_CORE_ID)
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

	return IRQ_HANDLED;
}

static int mt6785_adsp_send(struct mt6785_adsp *dsp, u32 id, u32 value)
{
	void __iomem *tx = dsp->dtcm + MT6785_ADSP_DTCM_BYTES -
			   MT6785_ADSP_RX_END_OFFSET + MT6785_ADSP_IPI_BYTES;
	struct mt6785_adsp_ipi msg = {
		.id = cpu_to_le32(id),
		.len = cpu_to_le32(sizeof(value)),
	};
	u32 pending;
	int ret;

	ret = readl_poll_timeout(dsp->cfg + MT6785_ADSP_SW_INT_SET, pending,
				 !(pending & MT6785_ADSP_IPI_IRQ), 10,
				 MT6785_ADSP_IPI_TIMEOUT_US);
	if (ret)
		return ret;

	put_unaligned_le32(value, msg.payload);
	memcpy_toio(tx, &msg, sizeof(msg));
	writel(MT6785_ADSP_IPI_IRQ, dsp->cfg + MT6785_ADSP_SW_INT_SET);
	return 0;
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

	dsp->suspended = false;
	ret = mt6785_adsp_release_awake(dsp);
	if (ret)
		dev_warn(&rproc->dev, "HiFi3 did not acknowledge the wake lock release\n");

	WRITE_ONCE(dsp->running, true);
	dev_info(&rproc->dev, "HiFi3 is ready\n");
	return 0;

halt:
	mt6785_adsp_halt(dsp);
	if (native_voip)
		mt6785_adsp_restore(dsp);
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

	mt6785_adsp_halt(dsp);
	if (native_voip)
		mt6785_adsp_restore(dsp);
	mt6785_adsp_disable_clocks(dsp);
	WRITE_ONCE(dsp->running, false);
	return 0;
}

static int mt6785_adsp_detach(struct rproc *rproc)
{
	struct mt6785_adsp *dsp = rproc->priv;
	void __iomem *status = dsp->dtcm + MT6785_ADSP_DTCM_BYTES -
			       MT6785_ADSP_STATUS_END_OFFSET;
	u32 state, idle = MT6785_ADSP_SLEEP_WFI | MT6785_ADSP_SLEEP_AXI_IDLE;
	int ret;

	if (native_voip)
		return mt6785_adsp_stop(rproc);

	if (!READ_ONCE(dsp->wdt_fired)) {
		reinit_completion(&dsp->suspend_done);
		ret = mt6785_adsp_send(dsp, MT6785_ADSP_IPI_SUSPEND, MT6785_ADSP_CORE_ID);
		if (ret)
			return ret;

		if (!wait_for_completion_timeout(&dsp->suspend_done,
						msecs_to_jiffies(MT6785_ADSP_SUSPEND_TIMEOUT_MS)))
			return -ETIMEDOUT;
	}

	if (!READ_ONCE(dsp->wdt_fired)) {
		ret = readl_poll_timeout(dsp->cfg + MT6785_ADSP_SLEEP_STATUS, state,
					 (state & idle) == idle &&
					 readl(status) == MT6785_ADSP_STATUS_SUSPENDED,
					 100, MT6785_ADSP_SPM_TIMEOUT_US);
		if (ret)
			return ret;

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
	if (!dsp || !native_voip) {
		put_device(&pdev->dev);
		return ERR_PTR(dsp ? -EOPNOTSUPP : -EPROBE_DEFER);
	}

	return dsp;
}
EXPORT_SYMBOL_GPL(mt6785_adsp_get);

void mt6785_adsp_put(struct mt6785_adsp *dsp)
{
	put_device(dsp->rproc->dev.parent);
}
EXPORT_SYMBOL_GPL(mt6785_adsp_put);

int mt6785_adsp_voice_open(struct mt6785_adsp *dsp)
{
	int ret;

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
	if (native_voip) {
		dsp->dram = devm_memremap(dev, shared->base, shared->size, MEMREMAP_WC);
		if (IS_ERR(dsp->dram))
			return PTR_ERR(dsp->dram);
	}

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
	rproc->sysfs_read_only = native_voip;
	dsp->rproc = rproc;
	atomic_set(&dsp->voice_open, 0);
	ret = devm_rproc_add(dev, rproc);
	if (ret)
		return ret;

	if (native_voip) {
		debugfs_create_file("voice", 0400, rproc->dbg_dir, dsp, &mt6785_voice_stats_fops);
		debugfs_create_file_size("memory", 0400, rproc->dbg_dir, dsp,
					 &mt6785_adsp_memory_fops, shared->size);
	}

	platform_set_drvdata(pdev, dsp);
	return 0;
}

static int mt6785_adsp_suspend(struct device *dev)
{
	struct mt6785_adsp *dsp = dev_get_drvdata(dev);

	return READ_ONCE(dsp->running) ? -EBUSY : 0;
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
