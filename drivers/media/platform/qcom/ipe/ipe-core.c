// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 IPE - image processing engine
 *
 * The IPE works from memory to memory. It takes the images of the VFE and
 * smaller copies of them, reduces the noise, maps the tones, sharpens and
 * scales. Two cores share the work on each frame. They are controlled by a
 * processor with its own firmware, see ipe-hfi.c. The same processor controls the
 * BPS, which turns the raw images of the sensor into images for the IPE.
 */

#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <media/videobuf2-dma-contig.h>

#include "ipe.h"
#include "ipe-stripe.h"

/* Power control and version of the camera subsystem */
#define CPAS_VERSION			0x00
#define CPAS_CORE_VERSION		0x04
#define CPAS_IPE0_POWER_STATUS		0x48
#define CPAS_IPE0_POWER_CONTROL		0x4c
#define CPAS_IPE1_POWER_STATUS		0x50
#define CPAS_IPE1_POWER_CONTROL		0x54
#define CPAS_BPS_POWER_STATUS		0x58
#define CPAS_BPS_POWER_CONTROL		0x5c
#define   CPAS_POWER_COLLAPSE		BIT(0)

#define VERSION_TITAN_170		0x00010700
#define VERSION_CPAS_1_1_0		0x10010000

/* Ports of the IPE and BPS in the camera NoC */
#define CAMNOC_READ			0x0c00
#define CAMNOC_WRITE			0x1000
#define   CAMNOC_PRIORITY_LOW		0x30
#define   CAMNOC_PRIORITY_HIGH		0x34
#define     CAMNOC_PRIORITY(n)		((n) * 0x11111111)
#define   CAMNOC_URGENCY		0x38
#define     CAMNOC_URGENCY_READ		GENMASK(2, 0)
#define     CAMNOC_URGENCY_WRITE	GENMASK(6, 4)

/* So many frames in time until the clock goes down a step again */
#define FRAMES_BEFORE_SLOWER		15

#define BPS_CLOCK_RATE			404000000

static const char * const gdsc_names[] = { "top", "ipe0", "ipe1", "bps" };
static const char * const opp_domain_names[] = { "cx" };
static const char * const opp_clks[] = { "ipe0", "ipe1", NULL };

/* Clocks with a fixed rate */
static const struct {
	const char *name;
	unsigned long rate;
} clk_rates[] = {
	{ "fast_ahb", 200000000 },
	{ "slow_ahb", 80000000 },
	{ "icp", 400000000 },
	{ "bps", BPS_CLOCK_RATE },
};

static void keep_core_on(struct ipe *ipe, u32 status, u32 control)
{
	u32 value;

	/* The hardware switches the domain off when this bit is set */
	value = readl(ipe->cpas + control);
	writel(value & ~CPAS_POWER_COLLAPSE, ipe->cpas + control);
	dev_dbg(ipe->dev, "power control %#x status %#x\n", value,
		readl(ipe->cpas + status));
}

static void setup_port(struct ipe *ipe, u32 port, u32 mask)
{
	u32 value;

	writel(CAMNOC_PRIORITY(3), ipe->camnoc + port + CAMNOC_PRIORITY_LOW);
	writel(CAMNOC_PRIORITY(3), ipe->camnoc + port + CAMNOC_PRIORITY_HIGH);
	value = readl(ipe->camnoc + port + CAMNOC_URGENCY);
	value &= ~mask;
	value |= (3 << __ffs(mask)) & mask;
	writel(value, ipe->camnoc + port + CAMNOC_URGENCY);
}

int ipe_power_on(struct ipe *ipe)
{
	u32 version, core;
	int i, ret;

	if (ipe->broken)
		return -EIO;

	ret = icc_set_bw(ipe->icc_cfg, 0, MBps_to_icc(300));
	if (ret)
		return ret;
	ret = icc_set_bw(ipe->icc_mem, MBps_to_icc(100), MBps_to_icc(1000));
	if (ret)
		goto err_icc_cfg;

	for (i = 0; i < ipe->gdscs->num_pds; i++) {
		ret = pm_runtime_resume_and_get(ipe->gdscs->pd_devs[i]);
		if (ret)
			goto err_domains;
	}
	/* The slowest rate of the cores until there is a frame */
	ipe->rate = 0;
	ret = ipe_set_rate(ipe, 0, false);
	if (ret)
		goto err_domains;
	ret = clk_bulk_prepare_enable(ipe->num_clks, ipe->clks);
	if (ret)
		goto err_domains;

	version = readl(ipe->cpas + CPAS_VERSION);
	core = readl(ipe->cpas + CPAS_CORE_VERSION);
	if (version != VERSION_TITAN_170 && core != VERSION_TITAN_170) {
		dev_err(ipe->dev, "unknown version %#x %#x\n", version, core);
		ret = -ENODEV;
		goto err_clocks;
	}

	keep_core_on(ipe, CPAS_IPE0_POWER_STATUS, CPAS_IPE0_POWER_CONTROL);
	keep_core_on(ipe, CPAS_IPE1_POWER_STATUS, CPAS_IPE1_POWER_CONTROL);
	keep_core_on(ipe, CPAS_BPS_POWER_STATUS, CPAS_BPS_POWER_CONTROL);

	/* The other ports belong to the camera interface and the firmware */
	setup_port(ipe, CAMNOC_READ, CAMNOC_URGENCY_READ);
	setup_port(ipe, CAMNOC_WRITE, CAMNOC_URGENCY_WRITE);

	ret = ipe_hfi_start(&ipe->hfi);
	if (ret)
		goto err_clocks;
	ipe->powered = true;
	return 0;

err_clocks:
	clk_bulk_disable_unprepare(ipe->num_clks, ipe->clks);
err_domains:
	while (--i >= 0)
		pm_runtime_put_sync(ipe->gdscs->pd_devs[i]);
	dev_pm_opp_set_opp(ipe->dev, NULL);
	icc_set_bw(ipe->icc_mem, 0, 0);
err_icc_cfg:
	icc_set_bw(ipe->icc_cfg, 0, 0);
	return ret;
}

/*
 * Start the firmware again after a failure. The cores can still be at work on a
 * frame. Without their clocks they stall the bus, which resets the system. So
 * keep all on and let the firmware reset the cores.
 */
int ipe_restart(struct ipe *ipe)
{
	int ret;

	ipe_hfi_stop(&ipe->hfi);
	ret = ipe_hfi_start(&ipe->hfi);
	if (ret && !ipe->stuck) {
		dev_err(ipe->dev, "no reset of the cores, leave them on\n");
		ipe->stuck = true;
		ipe->broken = true;
		/* Without the driver the power would go off */
		__module_get(THIS_MODULE);
	}
	return ret;
}

static int stop_firmware(struct ipe *ipe)
{
	int i, ret;

	for (i = 0; i < 2; i++) {
		if (ipe->hfi.failed) {
			ret = ipe_restart(ipe);
			if (ret)
				return ret;
		}
		ipe_hfi_stop(&ipe->hfi);
		if (!ipe->hfi.failed)
			return 0;
	}
	/* The cores have been reset, only the processor does not idle */
	return 0;
}

/* Fails if the power has to stay on */
int ipe_power_off(struct ipe *ipe)
{
	int i;

	if (ipe->stuck)
		return -EBUSY;
	/* Off already if a restart has failed */
	if (!ipe->powered)
		return 0;
	if (stop_firmware(ipe))
		return -EBUSY;
	ipe->powered = false;

	clk_bulk_disable_unprepare(ipe->num_clks, ipe->clks);
	for (i = ipe->gdscs->num_pds - 1; i >= 0; i--)
		pm_runtime_put_sync(ipe->gdscs->pd_devs[i]);
	dev_pm_opp_set_opp(ipe->dev, NULL);
	icc_set_bw(ipe->icc_mem, 0, 0);
	icc_set_bw(ipe->icc_cfg, 0, 0);
	return 0;
}

/* The next rate that the cores have got from @rate on, or the highest one */
static unsigned long find_rate(struct ipe *ipe, unsigned long rate)
{
	struct dev_pm_opp *opp;

	opp = dev_pm_opp_find_freq_ceil_indexed(ipe->dev, &rate, 0);
	if (IS_ERR(opp)) {
		rate = ULONG_MAX;
		opp = dev_pm_opp_find_freq_floor_indexed(ipe->dev, &rate, 0);
	}
	if (IS_ERR(opp))
		return 0;
	dev_pm_opp_put(opp);
	return rate;
}

static unsigned long find_slower_rate(struct ipe *ipe, unsigned long rate)
{
	struct dev_pm_opp *opp;

	rate--;
	opp = dev_pm_opp_find_freq_floor_indexed(ipe->dev, &rate, 0);
	if (IS_ERR(opp))
		return ipe->rate;
	dev_pm_opp_put(opp);
	return rate;
}

/*
 * Select the clock rate for the next frame in the IPE. All frames together need
 * @needed by the pixels that the filters process. That leaves out the start of a
 * frame and waiting for the memory. So go up a step with each frame that is @late,
 * and down again after a number of frames in time.
 */
int ipe_set_rate(struct ipe *ipe, unsigned long needed, bool late)
{
	unsigned long rate = find_rate(ipe, needed);
	struct dev_pm_opp *opp;
	int ret;

	if (late) {
		rate = max(rate, find_rate(ipe, ipe->rate + 1));
		ipe->frames_in_time = 0;
	} else if (rate >= ipe->rate) {
		ipe->frames_in_time = 0;
	} else if (ipe->frames_in_time++ < FRAMES_BEFORE_SLOWER) {
		rate = ipe->rate;
	} else {
		rate = find_slower_rate(ipe, ipe->rate);
		ipe->frames_in_time = 0;
	}
	if (rate && rate == ipe->rate)
		return 0;

	opp = dev_pm_opp_find_freq_exact_indexed(ipe->dev, rate, 0, true);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	ret = dev_pm_opp_set_opp(ipe->dev, opp);
	dev_pm_opp_put(opp);
	if (ret)
		return ret;
	dev_dbg(ipe->dev, "%lu Hz, %lu needed%s\n", rate, needed,
		late ? ", late" : "");
	ipe->rate = rate;
	return 0;
}

/* What an engine moves while it works on a frame, in kB/s */
static u32 bandwidth(const struct ipe_load *load, unsigned long rate)
{
	return load->cycles ? div64_u64(load->bytes * (rate / 1000), load->cycles) : 0;
}

/* Select the bandwidth for the frames in both engines */
int ipe_set_bandwidth(struct ipe *ipe, const struct ipe_load *ipe_load,
		      const struct ipe_load *bps_load)
{
	u32 bw = bandwidth(ipe_load, ipe->rate) +
		 bandwidth(bps_load, BPS_CLOCK_RATE);

	return !bw ? 0 : icc_set_bw(ipe->icc_mem, bw, bw);
}

static void hfi_frame_done(void *priv, u32 cookie, int error)
{
	ipe_video_frame_done(priv, cookie, error);
}

static void hfi_crashed(void *priv)
{
	ipe_video_failed(priv);
}

static void hfi_log(void *priv, const char *text)
{
	ipe_record_log(priv, text);
}

static const struct ipe_hfi_ops hfi_ops = {
	.frame_done = hfi_frame_done,
	.crashed = hfi_crashed,
	.log = hfi_log,
};

static int ipe_runtime_resume(struct device *dev)
{
	return ipe_power_on(dev_get_drvdata(dev));
}

static int ipe_runtime_suspend(struct device *dev)
{
	struct ipe *ipe = dev_get_drvdata(dev);
	int ret;

	ret = ipe_power_off(ipe);
	if (ret)
		return ret;
	ipe_video_powered_off(ipe);
	return 0;
}

static int ipe_suspend(struct device *dev)
{
	struct ipe *ipe = dev_get_drvdata(dev);
	int ret;

	ipe_video_suspend(ipe);
	/* The system can sleep nevertheless */
	if (ipe->stuck)
		return 0;
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		ipe_video_resume(ipe, false);
	return ret;
}

static int ipe_resume(struct device *dev)
{
	struct ipe *ipe = dev_get_drvdata(dev);
	int ret = 0;

	if (!ipe->stuck)
		ret = pm_runtime_force_resume(dev);
	ipe_video_resume(ipe, ret);
	return ret;
}

static const struct dev_pm_ops ipe_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(ipe_suspend, ipe_resume)
	RUNTIME_PM_OPS(ipe_runtime_suspend, ipe_runtime_resume, NULL)
};

static int init_power(struct ipe *ipe)
{
	const struct dev_pm_domain_attach_data gdscs = {
		.pd_names = gdsc_names,
		.num_pd_names = ARRAY_SIZE(gdsc_names),
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	const struct dev_pm_domain_attach_data opp_domains = {
		.pd_names = opp_domain_names,
		.num_pd_names = ARRAY_SIZE(opp_domain_names),
		.pd_flags = PD_FLAG_DEV_LINK_ON | PD_FLAG_REQUIRED_OPP,
	};
	struct dev_pm_opp_config config = {
		.clk_names = opp_clks,
		.config_clks = dev_pm_opp_config_clks_simple,
	};
	struct device *dev = ipe->dev;
	int i, j, ret;

	ret = devm_pm_domain_attach_list(dev, &gdscs, &ipe->gdscs);
	if (ret < 0)
		return dev_err_probe(dev, ret, "No power domains\n");
	ret = devm_pm_domain_attach_list(dev, &opp_domains, &ipe->opp_domains);
	if (ret < 0)
		return dev_err_probe(dev, ret, "No performance domain\n");
	ret = devm_pm_opp_set_config(dev, &config);
	if (ret)
		return dev_err_probe(dev, ret, "No clocks of the cores\n");
	ret = devm_pm_opp_of_add_table(dev);
	if (ret)
		return dev_err_probe(dev, ret, "No operating points\n");

	ipe->num_clks = devm_clk_bulk_get_all(dev, &ipe->clks);
	if (ipe->num_clks < 0)
		return dev_err_probe(dev, ipe->num_clks, "No clocks\n");
	for (i = 0; i < ARRAY_SIZE(clk_rates); i++) {
		for (j = 0; j < ipe->num_clks; j++) {
			if (strcmp(ipe->clks[j].id, clk_rates[i].name))
				continue;
			ret = clk_set_rate(ipe->clks[j].clk, clk_rates[i].rate);
			if (ret)
				return dev_err_probe(dev, ret,
						     "No rate for clock %s\n",
						     clk_rates[i].name);
		}
	}

	ipe->icc_mem = devm_of_icc_get(dev, "memory");
	if (IS_ERR(ipe->icc_mem))
		return dev_err_probe(dev, PTR_ERR(ipe->icc_mem),
				     "No path to the memory\n");
	ipe->icc_cfg = devm_of_icc_get(dev, "config");
	if (IS_ERR(ipe->icc_cfg))
		return dev_err_probe(dev, PTR_ERR(ipe->icc_cfg),
				     "No path to the registers\n");

	return 0;
}

static int ipe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const char *firmware;
	void __iomem *csr;
	struct ipe *ipe;
	int irq, ret;

	ipe = devm_kzalloc(dev, sizeof(*ipe), GFP_KERNEL);
	if (!ipe)
		return -ENOMEM;
	ipe->dev = dev;
	platform_set_drvdata(pdev, ipe);

	csr = devm_platform_ioremap_resource_byname(pdev, "icp");
	if (IS_ERR(csr))
		return PTR_ERR(csr);
	ipe->cpas = devm_platform_ioremap_resource_byname(pdev, "cpas");
	if (IS_ERR(ipe->cpas))
		return PTR_ERR(ipe->cpas);
	ipe->camnoc = devm_platform_ioremap_resource_byname(pdev, "camnoc");
	if (IS_ERR(ipe->camnoc))
		return PTR_ERR(ipe->camnoc);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = of_property_read_string(dev->of_node, "firmware-name", &firmware);
	if (ret)
		return dev_err_probe(dev, ret, "No name of the firmware\n");

	/*
	 * The processor sees its own registers at 0xe0000000. Keep all memory
	 * well below.
	 */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(31));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(31));

	ret = init_power(ipe);
	if (ret)
		return ret;
	ret = ipe_hfi_init(&ipe->hfi, dev, csr, irq, firmware, &hfi_ops, ipe);
	if (ret)
		return ret;
	ipe_record_init(ipe);

	pm_runtime_set_autosuspend_delay(dev, 500);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	ret = ipe_video_init(ipe);
	if (ret)
		goto err_pm;
	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	ipe_record_cleanup(ipe);
	ipe_hfi_cleanup(&ipe->hfi);
	return ret;
}

static void ipe_remove(struct platform_device *pdev)
{
	struct ipe *ipe = platform_get_drvdata(pdev);

	ipe_video_unregister(ipe);
	pm_runtime_dont_use_autosuspend(ipe->dev);
	pm_runtime_disable(ipe->dev);
	if (!pm_runtime_status_suspended(ipe->dev))
		ipe_power_off(ipe);
	ipe_video_cleanup(ipe);
	ipe_record_cleanup(ipe);
	ipe_hfi_cleanup(&ipe->hfi);
}

/*
 * The IOMMU stops to translate when the system goes down. The firmware must
 * not run any more by then, its accesses would go to physical addresses.
 */
static void ipe_shutdown(struct platform_device *pdev)
{
	struct ipe *ipe = platform_get_drvdata(pdev);

	ipe_video_suspend(ipe);
	pm_runtime_disable(ipe->dev);
	if (!pm_runtime_status_suspended(ipe->dev))
		ipe_power_off(ipe);
}

static const struct of_device_id ipe_of_match[] = {
	{ .compatible = "qcom,sdm845-ipe" },
	{ }
};
MODULE_DEVICE_TABLE(of, ipe_of_match);

static struct platform_driver ipe_driver = {
	.probe = ipe_probe,
	.remove = ipe_remove,
	.shutdown = ipe_shutdown,
	.driver = {
		.name = "qcom-ipe",
		.of_match_table = ipe_of_match,
		.pm = pm_ptr(&ipe_pm_ops),
	},
};
module_platform_driver(ipe_driver);

MODULE_DESCRIPTION("Qualcomm Titan 170 image processing engine");
MODULE_LICENSE("GPL");
