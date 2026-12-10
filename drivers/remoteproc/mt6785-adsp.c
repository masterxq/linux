// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6785 single-core HiFi3 remote processor */
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>
#include <linux/unaligned.h>

#include "mt6785-adsp-regs.h"

#define MT6785_ADSP_BOOT_TIMEOUT_MS	1000
#define MT6785_ADSP_SUSPEND_TIMEOUT_MS	2000
#define MT6785_ADSP_IPI_TIMEOUT_US	1000
#define MT6785_ADSP_SPM_TIMEOUT_US	10000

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
	struct regmap *infra;
	const struct reserved_mem *shared;
	void *itcm_image;
	void *dtcm_image;
	struct completion boot_done;
	struct completion suspend_done;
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
	clk_bulk_disable_unprepare(ARRAY_SIZE(dsp->infra_clks), dsp->infra_clks);
	regmap_clear_bits(dsp->infra, MT6785_ADSP_INFRA_WAY, MT6785_ADSP_INFRA_WAY_EN);
}

static int mt6785_adsp_attach(struct rproc *rproc)
{
	struct mt6785_adsp *dsp = rproc->priv;
	struct mt6785_adsp_mpu mpu;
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

	ret = clk_set_parent(dsp->mux_clk, dsp->run_clk);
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

	platform_set_drvdata(pdev, dsp);
	rproc->state = RPROC_DETACHED;
	rproc->auto_boot = false;
	return devm_rproc_add(dev, rproc);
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
		.of_match_table = mt6785_adsp_of_match,
		.pm = pm_sleep_ptr(&mt6785_adsp_pm),
	},
};
module_platform_driver(mt6785_adsp_driver);

MODULE_DESCRIPTION("MediaTek MT6785 HiFi3 remote processor driver");
MODULE_LICENSE("GPL");
