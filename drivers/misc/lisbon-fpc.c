// SPDX-License-Identifier: GPL-2.0-only
/*
 * Normal world controls of the fingerprint sensor of the Motorola Moto G60s (lisbon, MT6785).
 *
 * The phone carries either an FPC or a Chipone sensor on the same lines. The sensor hangs on
 * SPI0, which only the secure world drives: a trusted application of the vendor TEE talks to the
 * chip. The user space client of that application needs the normal world for the rest. The
 * driver offers the interfaces of both clients; which sensor is fitted is found out in the
 * secure world.
 *
 * The FPC client expects these files below /sys/class/fingerprint/fpc_spi:
 *
 *  hw_reset    write "reset": pulse the reset line
 *  clk_enable  write a boolean: switch the SPI0 clock gate
 *  irq         read: level of the interrupt line; poll() returns on a rising edge;
 *              writes are accepted and ignored (the client acknowledges that way)
 *  modalias    read: "fpc_spi" without a newline
 *  wakeup_enable
 *              read/write a boolean: the client waits for a finger; while set, a rising edge on
 *              the interrupt line is a wakeup event and, if the device may wake the system
 *              (power/wakeup), wakes it from system sleep
 *
 * The Chipone client opens the character device /dev/fpsensor. It waits for the interrupt with
 * poll(): EPOLLIN once a rising edge came while reporting was enabled, EPOLLERR once after a
 * cancel request. Its ioctls (_IOWR, type 0xf0, argument a u32):
 *
 *   0  start reporting
 *   1  stop reporting
 *   2  pulse the reset line
 *   3  clear the event, start reporting
 *   4  stop reporting
 *   5  read the level of the interrupt line
 *   6  switch the SPI0 clock gate off
 *   7  switch the SPI0 clock gate on
 *   8  no effect, the supply stays on
 *   9  no effect
 *  12  stop reporting
 *  13  end a waiting poll() with EPOLLERR; any other command drops a pending request
 *  19  read the display state: always 1 (on)
 *  21  no effect (display state events)
 *  22  no effect (sequence number of the client)
 *
 * Other commands of type 0xf0, also with larger arguments, are accepted without effect.
 *
 * wakeup_enable of the FPC interface also governs system wakeup for the Chipone client.
 *
 * The driver switches the sensor supply on at probe time, selects the parent of the SPI clock
 * mux and resets the chip once. It does not touch SPI0 itself.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define LISBON_FPS_IOC_TYPE		0xf0
#define LISBON_FPS_START		_IOWR(LISBON_FPS_IOC_TYPE, 0, u32)
#define LISBON_FPS_STOP			_IOWR(LISBON_FPS_IOC_TYPE, 1, u32)
#define LISBON_FPS_RESET		_IOWR(LISBON_FPS_IOC_TYPE, 2, u32)
#define LISBON_FPS_REARM		_IOWR(LISBON_FPS_IOC_TYPE, 3, u32)
#define LISBON_FPS_MASK			_IOWR(LISBON_FPS_IOC_TYPE, 4, u32)
#define LISBON_FPS_IRQ_LEVEL		_IOWR(LISBON_FPS_IOC_TYPE, 5, u32)
#define LISBON_FPS_CLOCK_OFF		_IOWR(LISBON_FPS_IOC_TYPE, 6, u32)
#define LISBON_FPS_CLOCK_ON		_IOWR(LISBON_FPS_IOC_TYPE, 7, u32)
#define LISBON_FPS_POWER_ON		_IOWR(LISBON_FPS_IOC_TYPE, 8, u32)
#define LISBON_FPS_POWER_OFF		_IOWR(LISBON_FPS_IOC_TYPE, 9, u32)
#define LISBON_FPS_DETACH		_IOWR(LISBON_FPS_IOC_TYPE, 12, u32)
#define LISBON_FPS_CANCEL		_IOWR(LISBON_FPS_IOC_TYPE, 13, u32)
#define LISBON_FPS_DISPLAY_STATE	_IOWR(LISBON_FPS_IOC_TYPE, 19, u32)
#define LISBON_FPS_DISPLAY_EVENTS	_IOWR(LISBON_FPS_IOC_TYPE, 21, u32)
#define LISBON_FPS_SEQUENCE		_IOWR(LISBON_FPS_IOC_TYPE, 22, u32)

struct lisbon_fpc {
	struct gpio_desc *reset;
	struct gpio_desc *enable;
	struct gpio_desc *irq_gpio;
	struct clk *spi_clk;
	struct device *class_dev;
	struct mutex lock;	/* serializes reset pulses and clock switching */
	bool clock_on;
	int irq;
	bool wakeup_enabled;	/* set by the client while it waits for a finger */
	bool irq_wake;		/* irq armed for system wakeup during suspend */

	/* Chipone client (/dev/fpsensor) */
	struct miscdevice misc;
	wait_queue_head_t wait;
	spinlock_t event_lock;	/* users, reporting, event and cancel */
	unsigned int users;	/* open files, under lock */
	bool reporting;		/* a rising edge becomes an event */
	bool event;		/* rising edge seen, cleared by ENABLE_IRQ */
	bool cancel;		/* CANCEL_WAIT pending */
};

/* time for the client to read the sensor after a touch woke the system */
#define LISBON_FPC_WAKEUP_HOLD_MS	1000

static void lisbon_fpc_reset(struct lisbon_fpc *fpc)
{
	gpiod_set_value_cansleep(fpc->reset, 0);
	usleep_range(100, 200);
	gpiod_set_value_cansleep(fpc->reset, 1);
	fsleep(5000);
	gpiod_set_value_cansleep(fpc->reset, 0);
	fsleep(5000);
}

static ssize_t hw_reset_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct lisbon_fpc *fpc = dev_get_drvdata(dev);

	if (!sysfs_streq(buf, "reset"))
		return -EINVAL;

	mutex_lock(&fpc->lock);
	lisbon_fpc_reset(fpc);
	mutex_unlock(&fpc->lock);
	return count;
}
static DEVICE_ATTR_WO(hw_reset);

static int lisbon_fpc_set_clock(struct lisbon_fpc *fpc, bool enable)
{
	int ret = 0;

	mutex_lock(&fpc->lock);
	if (enable != fpc->clock_on) {
		if (enable)
			ret = clk_prepare_enable(fpc->spi_clk);
		else
			clk_disable_unprepare(fpc->spi_clk);
		if (!ret)
			fpc->clock_on = enable;
	}
	mutex_unlock(&fpc->lock);
	return ret;
}

static ssize_t clk_enable_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct lisbon_fpc *fpc = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	ret = lisbon_fpc_set_clock(fpc, enable);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(clk_enable);

static ssize_t irq_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct lisbon_fpc *fpc = dev_get_drvdata(dev);
	int value;

	value = gpiod_get_value_cansleep(fpc->irq_gpio);
	if (value < 0)
		return value;

	return sysfs_emit(buf, "%d\n", value);
}

static ssize_t irq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	/* Motorola's client acknowledges poll events by writing to this file. */
	return count;
}
static DEVICE_ATTR(irq, 0600, irq_show, irq_store);

static ssize_t wakeup_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct lisbon_fpc *fpc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(fpc->wakeup_enabled));
}

static ssize_t wakeup_enable_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct lisbon_fpc *fpc = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	WRITE_ONCE(fpc->wakeup_enabled, enable);
	return count;
}
static DEVICE_ATTR_RW(wakeup_enable);

static ssize_t modalias_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	/* The vendor client expects the value without a trailing newline. */
	return sysfs_emit(buf, "fpc_spi");
}
static DEVICE_ATTR_RO(modalias);

static struct attribute *lisbon_fpc_attrs[] = {
	&dev_attr_hw_reset.attr,
	&dev_attr_clk_enable.attr,
	&dev_attr_irq.attr,
	&dev_attr_modalias.attr,
	&dev_attr_wakeup_enable.attr,
	NULL,
};
ATTRIBUTE_GROUPS(lisbon_fpc);

static struct lisbon_fpc *file_to_fpc(struct file *file)
{
	return container_of(file->private_data, struct lisbon_fpc, misc);
}

static void lisbon_fpc_set_reporting(struct lisbon_fpc *fpc, bool enable, bool clear_event)
{
	spin_lock(&fpc->event_lock);
	fpc->reporting = enable;
	if (clear_event)
		fpc->event = false;
	spin_unlock(&fpc->event_lock);
}

static int lisbon_fps_open(struct inode *inode, struct file *file)
{
	struct lisbon_fpc *fpc = file_to_fpc(file);

	spin_lock(&fpc->event_lock);
	fpc->users++;
	spin_unlock(&fpc->event_lock);
	return 0;
}

static int lisbon_fps_release(struct inode *inode, struct file *file)
{
	struct lisbon_fpc *fpc = file_to_fpc(file);

	spin_lock(&fpc->event_lock);
	if (!--fpc->users) {
		fpc->reporting = false;
		fpc->event = false;
		fpc->cancel = false;
	}
	spin_unlock(&fpc->event_lock);
	return 0;
}

static __poll_t lisbon_fps_poll(struct file *file, poll_table *wait)
{
	struct lisbon_fpc *fpc = file_to_fpc(file);
	__poll_t mask = 0;

	poll_wait(file, &fpc->wait, wait);

	spin_lock(&fpc->event_lock);
	if (fpc->cancel) {
		fpc->cancel = false;
		mask = EPOLLERR;
	} else if (fpc->event) {
		mask = EPOLLIN | EPOLLRDNORM;
	}
	spin_unlock(&fpc->event_lock);
	return mask;
}

static int lisbon_fps_put_u32(unsigned long arg, u32 value)
{
	return put_user(value, (u32 __user *)arg) ? -EFAULT : 0;
}

static long lisbon_fps_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct lisbon_fpc *fpc = file_to_fpc(file);
	int value;

	/*
	 * A cancel request ends one wait only: any later command drops a request that no poll()
	 * consumed, such as one for a wait the client left otherwise.
	 */
	spin_lock(&fpc->event_lock);
	fpc->cancel = cmd == LISBON_FPS_CANCEL;
	spin_unlock(&fpc->event_lock);

	switch (cmd) {
	case LISBON_FPS_START:
		lisbon_fpc_set_reporting(fpc, true, true);
		return 0;
	case LISBON_FPS_STOP:
	case LISBON_FPS_MASK:
	case LISBON_FPS_DETACH:
		lisbon_fpc_set_reporting(fpc, false, false);
		return 0;
	case LISBON_FPS_REARM:
		lisbon_fpc_set_reporting(fpc, true, true);
		return 0;
	case LISBON_FPS_RESET:
		mutex_lock(&fpc->lock);
		lisbon_fpc_reset(fpc);
		mutex_unlock(&fpc->lock);
		return 0;
	case LISBON_FPS_IRQ_LEVEL:
		value = gpiod_get_value_cansleep(fpc->irq_gpio);
		if (value < 0)
			return value;
		return lisbon_fps_put_u32(arg, value);
	case LISBON_FPS_CLOCK_OFF:
		return lisbon_fpc_set_clock(fpc, false);
	case LISBON_FPS_CLOCK_ON:
		return lisbon_fpc_set_clock(fpc, true);
	case LISBON_FPS_CANCEL:
		wake_up_interruptible(&fpc->wait);
		return 0;
	case LISBON_FPS_DISPLAY_STATE:
		return lisbon_fps_put_u32(arg, 1);
	case LISBON_FPS_POWER_ON:
	case LISBON_FPS_POWER_OFF:
	case LISBON_FPS_DISPLAY_EVENTS:
	case LISBON_FPS_SEQUENCE:
		return 0;
	default:
		/* the client also sends identification data and key events */
		return _IOC_TYPE(cmd) == LISBON_FPS_IOC_TYPE ? 0 : -ENOTTY;
	}
}

static const struct file_operations lisbon_fps_fops = {
	.owner = THIS_MODULE,
	.open = lisbon_fps_open,
	.release = lisbon_fps_release,
	.poll = lisbon_fps_poll,
	.unlocked_ioctl = lisbon_fps_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static const struct class lisbon_fpc_class = {
	.name = "fingerprint",
};

static irqreturn_t lisbon_fpc_irq(int irq, void *data)
{
	struct lisbon_fpc *fpc = data;
	struct device *dev = fpc->class_dev->parent;
	bool event;

	/*
	 * A touch while the client waits for a finger: keep the system awake long enough for the
	 * client to read the sensor, and abort a system suspend that is in progress.
	 */
	if (READ_ONCE(fpc->wakeup_enabled) && device_may_wakeup(dev))
		pm_wakeup_dev_event(dev, LISBON_FPC_WAKEUP_HOLD_MS, true);

	sysfs_notify(&fpc->class_dev->kobj, NULL, "irq");

	spin_lock(&fpc->event_lock);
	event = fpc->reporting;
	if (event)
		fpc->event = true;
	spin_unlock(&fpc->event_lock);
	if (event)
		wake_up_interruptible(&fpc->wait);

	return IRQ_HANDLED;
}

static void lisbon_fpc_power_off(void *data)
{
	struct lisbon_fpc *fpc = data;

	gpiod_set_value_cansleep(fpc->reset, 1);
	gpiod_set_value_cansleep(fpc->enable, 0);
}

static void lisbon_fpc_release(void *data)
{
	struct lisbon_fpc *fpc = data;

	device_unregister(fpc->class_dev);
	if (fpc->clock_on)
		clk_disable_unprepare(fpc->spi_clk);
}

static void lisbon_fpc_misc_deregister(void *data)
{
	misc_deregister(data);
}

static int lisbon_fpc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct lisbon_fpc *fpc;
	struct clk *parent, *selector;
	int ret, irq;

	fpc = devm_kzalloc(dev, sizeof(*fpc), GFP_KERNEL);
	if (!fpc)
		return -ENOMEM;

	mutex_init(&fpc->lock);
	spin_lock_init(&fpc->event_lock);
	init_waitqueue_head(&fpc->wait);
	fpc->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fpc->reset))
		return dev_err_probe(dev, PTR_ERR(fpc->reset), "failed to get reset GPIO\n");

	fpc->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(fpc->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->irq_gpio), "failed to get IRQ GPIO\n");

	irq = gpiod_to_irq(fpc->irq_gpio);
	if (irq < 0)
		return dev_err_probe(dev, irq, "failed to map IRQ GPIO\n");
	fpc->irq = irq;

	parent = devm_clk_get(dev, "parent");
	if (IS_ERR(parent))
		return dev_err_probe(dev, PTR_ERR(parent), "failed to get SPI parent clock\n");
	selector = devm_clk_get(dev, "selector");
	if (IS_ERR(selector))
		return dev_err_probe(dev, PTR_ERR(selector), "failed to get SPI clock mux\n");
	fpc->spi_clk = devm_clk_get(dev, "spi");
	if (IS_ERR(fpc->spi_clk))
		return dev_err_probe(dev, PTR_ERR(fpc->spi_clk), "failed to get SPI clock gate\n");

	ret = clk_set_parent(selector, parent);
	if (ret)
		return dev_err_probe(dev, ret, "failed to select SPI parent clock\n");

	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable sensor supply\n");

	fpc->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(fpc->enable))
		return dev_err_probe(dev, PTR_ERR(fpc->enable), "failed to get supply GPIO\n");

	ret = devm_add_action_or_reset(dev, lisbon_fpc_power_off, fpc);
	if (ret)
		return ret;

	lisbon_fpc_reset(fpc);
	fpc->class_dev = device_create_with_groups(&lisbon_fpc_class, dev, 0, fpc,
						   lisbon_fpc_groups, "fpc_spi");
	if (IS_ERR(fpc->class_dev))
		return PTR_ERR(fpc->class_dev);

	ret = devm_add_action_or_reset(dev, lisbon_fpc_release, fpc);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, lisbon_fpc_irq,
					IRQF_ONESHOT | IRQF_TRIGGER_RISING, dev_name(dev), fpc);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, fpc);
	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			return dev_err_probe(dev, ret, "failed to set up wakeup\n");
	}

	fpc->misc.minor = MISC_DYNAMIC_MINOR;
	fpc->misc.name = "fpsensor";
	fpc->misc.fops = &lisbon_fps_fops;
	fpc->misc.parent = dev;
	ret = misc_register(&fpc->misc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register fpsensor device\n");

	ret = devm_add_action_or_reset(dev, lisbon_fpc_misc_deregister, &fpc->misc);
	if (ret)
		return ret;

	return 0;
}

static int lisbon_fpc_suspend(struct device *dev)
{
	struct lisbon_fpc *fpc = dev_get_drvdata(dev);

	fpc->irq_wake = false;
	if (READ_ONCE(fpc->wakeup_enabled) && device_may_wakeup(dev))
		fpc->irq_wake = !enable_irq_wake(fpc->irq);

	return 0;
}

static int lisbon_fpc_resume(struct device *dev)
{
	struct lisbon_fpc *fpc = dev_get_drvdata(dev);

	if (fpc->irq_wake) {
		disable_irq_wake(fpc->irq);
		fpc->irq_wake = false;
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(lisbon_fpc_pm_ops, lisbon_fpc_suspend, lisbon_fpc_resume);

static const struct of_device_id lisbon_fpc_of_match[] = {
	{ .compatible = "motorola,lisbon-fpc-tee" },
	{ }
};
MODULE_DEVICE_TABLE(of, lisbon_fpc_of_match);

static struct platform_driver lisbon_fpc_driver = {
	.probe = lisbon_fpc_probe,
	.driver = {
		.name = "lisbon-fpc",
		.of_match_table = lisbon_fpc_of_match,
		.pm = pm_sleep_ptr(&lisbon_fpc_pm_ops),
		/* open files of /dev/fpsensor refer to the device data */
		.suppress_bind_attrs = true,
	},
};

static int __init lisbon_fpc_init(void)
{
	int ret;

	ret = class_register(&lisbon_fpc_class);
	if (ret)
		return ret;

	ret = platform_driver_register(&lisbon_fpc_driver);
	if (ret)
		class_unregister(&lisbon_fpc_class);
	return ret;
}
module_init(lisbon_fpc_init);

static void __exit lisbon_fpc_exit(void)
{
	platform_driver_unregister(&lisbon_fpc_driver);
	class_unregister(&lisbon_fpc_class);
}
module_exit(lisbon_fpc_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Moto G60s fingerprint sensor controls for the Trustonic clients");
