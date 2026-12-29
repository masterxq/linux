// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lines of the fingerprint sensor of the OnePlus 6.
 *
 * The sensor, a Goodix GF5288, hangs on an SPI controller that only the secure world may use: a
 * trusted application talks to the chip. Its client in user space needs the lines that are left to
 * the normal world. This driver switches the sensor on and offers these files of the platform
 * device:
 *
 *  reset		write anything: reset the sensor
 *  interrupts		read: number of interrupts so far; poll() returns when there is a new one
 *  wakeup_enable	read/write a boolean: the client waits for a finger; while set, an
 *			interrupt is a wakeup event and, if the device may wake the system
 *			(power/wakeup), wakes it from system sleep
 */
#include <linux/atomic.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kstrtox.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/sysfs.h>

/* time for the client to ask the trusted application about a touch that woke the system */
#define ONEPLUS_FP_WAKEUP_HOLD_MS	1000

#define ONEPLUS_FP_RESET_US		3000
#define ONEPLUS_FP_START_US		20000

struct oneplus_fp {
	struct gpio_desc *reset;
	struct mutex lock;	/* serializes resets */
	atomic_t interrupts;
	int irq;
	bool wakeup_enabled;	/* set by the client while it waits for a finger */
	bool irq_wake;		/* irq armed for system wakeup during suspend */
};

static void oneplus_fp_reset(struct oneplus_fp *fp)
{
	guard(mutex)(&fp->lock);

	gpiod_set_value_cansleep(fp->reset, 1);
	fsleep(ONEPLUS_FP_RESET_US);
	gpiod_set_value_cansleep(fp->reset, 0);
	fsleep(ONEPLUS_FP_START_US);
}

static ssize_t reset_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	oneplus_fp_reset(dev_get_drvdata(dev));
	return count;
}
static DEVICE_ATTR_WO(reset);

static ssize_t interrupts_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct oneplus_fp *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", (unsigned int)atomic_read(&fp->interrupts));
}
static DEVICE_ATTR_RO(interrupts);

static ssize_t wakeup_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct oneplus_fp *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(fp->wakeup_enabled));
}

static ssize_t wakeup_enable_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct oneplus_fp *fp = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	WRITE_ONCE(fp->wakeup_enabled, enable);
	return count;
}
static DEVICE_ATTR_RW(wakeup_enable);

static struct attribute *oneplus_fp_attrs[] = {
	&dev_attr_reset.attr,
	&dev_attr_interrupts.attr,
	&dev_attr_wakeup_enable.attr,
	NULL
};
ATTRIBUTE_GROUPS(oneplus_fp);

static irqreturn_t oneplus_fp_irq(int irq, void *data)
{
	struct device *dev = data;
	struct oneplus_fp *fp = dev_get_drvdata(dev);

	/* also aborts a system suspend that is in progress */
	if (READ_ONCE(fp->wakeup_enabled) && device_may_wakeup(dev))
		pm_wakeup_dev_event(dev, ONEPLUS_FP_WAKEUP_HOLD_MS, true);

	atomic_inc(&fp->interrupts);
	sysfs_notify(&dev->kobj, NULL, "interrupts");
	return IRQ_HANDLED;
}

static int oneplus_fp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_desc *enable;
	struct oneplus_fp *fp;
	int ret;

	fp = devm_kzalloc(dev, sizeof(*fp), GFP_KERNEL);
	if (!fp)
		return -ENOMEM;

	platform_set_drvdata(pdev, fp);
	ret = devm_mutex_init(dev, &fp->lock);
	if (ret)
		return ret;

	fp->irq = platform_get_irq(pdev, 0);
	if (fp->irq < 0)
		return fp->irq;

	fp->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fp->reset))
		return dev_err_probe(dev, PTR_ERR(fp->reset), "failed to get reset GPIO\n");

	enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(enable))
		return dev_err_probe(dev, PTR_ERR(enable), "failed to get enable GPIO\n");

	fsleep(ONEPLUS_FP_START_US);
	oneplus_fp_reset(fp);

	ret = devm_request_threaded_irq(dev, fp->irq, NULL, oneplus_fp_irq, IRQF_ONESHOT,
					dev_name(dev), dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request interrupt\n");

	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			return dev_err_probe(dev, ret, "failed to set up wakeup\n");
	}

	return 0;
}

static int oneplus_fp_suspend(struct device *dev)
{
	struct oneplus_fp *fp = dev_get_drvdata(dev);

	fp->irq_wake = READ_ONCE(fp->wakeup_enabled) && device_may_wakeup(dev) &&
		       !enable_irq_wake(fp->irq);
	return 0;
}

static int oneplus_fp_resume(struct device *dev)
{
	struct oneplus_fp *fp = dev_get_drvdata(dev);

	if (fp->irq_wake)
		disable_irq_wake(fp->irq);
	fp->irq_wake = false;
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(oneplus_fp_pm_ops, oneplus_fp_suspend, oneplus_fp_resume);

static const struct of_device_id oneplus_fp_of_match[] = {
	{ .compatible = "oneplus,enchilada-fingerprint" },
	{ }
};
MODULE_DEVICE_TABLE(of, oneplus_fp_of_match);

static struct platform_driver oneplus_fp_driver = {
	.probe = oneplus_fp_probe,
	.driver = {
		.name = "oneplus-fingerprint",
		.of_match_table = oneplus_fp_of_match,
		.dev_groups = oneplus_fp_groups,
		.pm = pm_sleep_ptr(&oneplus_fp_pm_ops),
	},
};
module_platform_driver(oneplus_fp_driver);

MODULE_DESCRIPTION("Lines of the fingerprint sensor of the OnePlus 6");
MODULE_LICENSE("GPL");
