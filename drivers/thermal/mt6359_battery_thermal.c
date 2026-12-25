// SPDX-License-Identifier: GPL-2.0-only
/*
 * Battery thermistor of the MediaTek MT6359 PMIC
 *
 * The PMIC measures the thermistor on its own, also while the system sleeps,
 * and raises an interrupt once the voltage has left a window. The window
 * follows the trip points of the thermal zone. While a charger is connected
 * the interrupt wakes the system, so that the charging limits are adapted
 * without waking up periodically.
 */

#include <linux/cleanup.h>
#include <linux/bitfield.h>
#include <linux/iio/consumer.h>
#include <linux/iio/iio.h>
#include <linux/interrupt.h>
#include <linux/math.h>
#include <linux/mfd/mt6359/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#include "thermal_hwmon.h"

/* MT6359_AUXADC_BAT_TEMP_0 */
#define BAT_TEMP_EN			BIT(0)
/* MT6359_AUXADC_BAT_TEMP_2 */
#define BAT_TEMP_DET_PRD		GENMASK(1, 0)
#define BAT_TEMP_DET_PRD_5S		2
#define BAT_TEMP_DEBT_MAX		GENMASK(3, 2)
#define BAT_TEMP_DEBT_MIN		GENMASK(5, 4)
#define BAT_TEMP_DEBT_4_TIMES		2
/* MT6359_AUXADC_BAT_TEMP_3 (MAX, cold) and _4 (MIN, hot) */
#define BAT_TEMP_VOLT			GENMASK(11, 0)
#define BAT_TEMP_IRQ_EN			BIT(12)
#define BAT_TEMP_DET_EN			BIT(13)
#define BAT_TEMP_IRQ_B			BIT(15)	/* active low */

/* beyond the trip, so that a measurement after the interrupt confirms it */
#define BAT_TEMP_MARGIN_MC		500
/* time to adapt the charging limits before the system may sleep again */
#define BAT_TEMP_WAKE_MS		2000

struct mt6359_bat_point {
	s32 temp;	/* mC, ascending */
	s32 mv;		/* descending */
};

struct mt6359_bat_thermal {
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *channel;
	struct thermal_zone_device *tz;
	struct mt6359_bat_point *table;
	int npoints;
	struct mutex lock;	/* registers of the detection and the fields below */
	bool suspended;		/* asleep without a charger, detection off */
	unsigned int max;	/* BAT_TEMP_3 */
	unsigned int min;	/* BAT_TEMP_4 */
};

static int mt6359_bat_mv_to_temp(struct mt6359_bat_thermal *bt, int mv)
{
	const struct mt6359_bat_point *p = bt->table;
	int i;

	if (mv >= p[0].mv)
		return p[0].temp;
	for (i = 1; i < bt->npoints; i++)
		if (mv >= p[i].mv)
			return p[i].temp - mult_frac(p[i].temp - p[i - 1].temp, mv - p[i].mv,
						     p[i - 1].mv - p[i].mv);
	return p[bt->npoints - 1].temp;
}

static int mt6359_bat_temp_to_mv(struct mt6359_bat_thermal *bt, int temp)
{
	const struct mt6359_bat_point *p = bt->table;
	int i;

	if (temp <= p[0].temp)
		return p[0].mv;
	for (i = 1; i < bt->npoints; i++)
		if (temp <= p[i].temp)
			return p[i].mv + mult_frac(p[i - 1].mv - p[i].mv, p[i].temp - temp,
						   p[i].temp - p[i - 1].temp);
	return p[bt->npoints - 1].mv;
}

static int mt6359_bat_read_temp(struct mt6359_bat_thermal *bt, int *temp)
{
	int mv, ret;

	ret = iio_read_channel_processed(bt->channel, &mv);
	if (ret < 0)
		return ret;
	*temp = mt6359_bat_mv_to_temp(bt, mv);
	return 0;
}

static int mt6359_bat_get_temp(struct thermal_zone_device *tz, int *temp)
{
	return mt6359_bat_read_temp(thermal_zone_device_priv(tz), temp);
}

/* An event is withdrawn with some delay and would set the interrupt status again */
static void mt6359_bat_wait_idle(struct mt6359_bat_thermal *bt, unsigned int reg)
{
	unsigned int val;

	regmap_read_poll_timeout(bt->regmap, reg, val, val & BAT_TEMP_IRQ_B, 50, 2000);
}

static int mt6359_bat_stop(struct mt6359_bat_thermal *bt)
{
	int ret, err;

	lockdep_assert_held(&bt->lock);

	ret = regmap_write(bt->regmap, MT6359_AUXADC_BAT_TEMP_0, 0);
	err = regmap_clear_bits(bt->regmap, MT6359_AUXADC_BAT_TEMP_3,
				BAT_TEMP_IRQ_EN | BAT_TEMP_DET_EN);
	ret = ret ?: err;
	err = regmap_clear_bits(bt->regmap, MT6359_AUXADC_BAT_TEMP_4,
				BAT_TEMP_IRQ_EN | BAT_TEMP_DET_EN);
	mt6359_bat_wait_idle(bt, MT6359_AUXADC_BAT_TEMP_3);
	mt6359_bat_wait_idle(bt, MT6359_AUXADC_BAT_TEMP_4);
	return ret ?: err;
}

/* Starts over: the detection needs its full debounce time to report again */
static int mt6359_bat_start(struct mt6359_bat_thermal *bt)
{
	int ret;

	ret = mt6359_bat_stop(bt);
	if (ret || bt->suspended || (!bt->max && !bt->min))
		return ret;
	ret = regmap_write(bt->regmap, MT6359_AUXADC_BAT_TEMP_2,
			   FIELD_PREP(BAT_TEMP_DET_PRD, BAT_TEMP_DET_PRD_5S) |
			   FIELD_PREP(BAT_TEMP_DEBT_MAX, BAT_TEMP_DEBT_4_TIMES) |
			   FIELD_PREP(BAT_TEMP_DEBT_MIN, BAT_TEMP_DEBT_4_TIMES));
	if (!ret)
		ret = regmap_write(bt->regmap, MT6359_AUXADC_BAT_TEMP_3, bt->max);
	if (!ret)
		ret = regmap_write(bt->regmap, MT6359_AUXADC_BAT_TEMP_4, bt->min);
	if (!ret)
		ret = regmap_write(bt->regmap, MT6359_AUXADC_BAT_TEMP_0, BAT_TEMP_EN);
	return ret;
}

/* Register value of a window edge; 0 (no detection) for a trip outside the table */
static int mt6359_bat_threshold(struct mt6359_bat_thermal *bt, int temp, unsigned int *reg)
{
	int num, den, ret;

	*reg = 0;
	if (temp <= bt->table[0].temp || temp >= bt->table[bt->npoints - 1].temp)
		return 0;
	ret = iio_read_channel_scale(bt->channel, &num, &den);
	if (ret < 0)
		return ret;
	if (ret != IIO_VAL_FRACTIONAL || num <= 0)
		return -EINVAL;
	*reg = FIELD_PREP(BAT_TEMP_VOLT,
			  min_t(u32, FIELD_MAX(BAT_TEMP_VOLT),
				DIV_ROUND_CLOSEST_ULL((u64)mt6359_bat_temp_to_mv(bt, temp) * den,
						      num))) |
	       BAT_TEMP_IRQ_EN | BAT_TEMP_DET_EN;
	return 0;
}

static int mt6359_bat_set_trips(struct thermal_zone_device *tz, int low, int high)
{
	struct mt6359_bat_thermal *bt = thermal_zone_device_priv(tz);
	unsigned int max = 0, min = 0;
	int ret = 0;

	/* the core passes -INT_MAX and INT_MAX when there is no trip */
	if (low > -INT_MAX)
		ret = mt6359_bat_threshold(bt, low - BAT_TEMP_MARGIN_MC, &max);
	if (!ret && high < INT_MAX)
		ret = mt6359_bat_threshold(bt, high + BAT_TEMP_MARGIN_MC, &min);
	if (ret)
		return ret;

	guard(mutex)(&bt->lock);
	bt->max = max;
	bt->min = min;
	return mt6359_bat_start(bt);
}

static const struct thermal_zone_device_ops mt6359_bat_thermal_ops = {
	.get_temp = mt6359_bat_get_temp,
	.set_trips = mt6359_bat_set_trips,
};

static irqreturn_t mt6359_bat_irq(int irq, void *data)
{
	struct mt6359_bat_thermal *bt = data;

	pm_wakeup_event(bt->dev, BAT_TEMP_WAKE_MS);

	scoped_guard(mutex, &bt->lock)
		mt6359_bat_stop(bt);
	/* sets a new window, unless the zone still measures the old range or is suspended */
	thermal_zone_device_update(bt->tz, THERMAL_EVENT_UNSPECIFIED);
	scoped_guard(mutex, &bt->lock)
		if (mt6359_bat_start(bt))
			dev_err(bt->dev, "cannot restart the temperature detection\n");

	return IRQ_HANDLED;
}

static const struct iio_chan_spec mt6359_bat_iio_channel = {
	.type = IIO_TEMP,
	.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
};

static int mt6359_bat_read_raw(struct iio_dev *indio_dev, struct iio_chan_spec const *chan,
			       int *val, int *val2, long mask)
{
	struct mt6359_bat_thermal **bt = iio_priv(indio_dev);

	if (mask != IIO_CHAN_INFO_PROCESSED)
		return -EINVAL;
	return mt6359_bat_read_temp(*bt, val) ?: IIO_VAL_INT;
}

static const struct iio_info mt6359_bat_iio_info = {
	.read_raw = mt6359_bat_read_raw,
};

static int mt6359_bat_register_iio(struct mt6359_bat_thermal *bt)
{
	struct mt6359_bat_thermal **priv;
	struct iio_dev *indio_dev;

	indio_dev = devm_iio_device_alloc(bt->dev, sizeof(*priv));
	if (!indio_dev)
		return -ENOMEM;
	priv = iio_priv(indio_dev);
	*priv = bt;
	indio_dev->name = "mt6359-battery-thermal";
	indio_dev->info = &mt6359_bat_iio_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = &mt6359_bat_iio_channel;
	indio_dev->num_channels = 1;
	return devm_iio_device_register(bt->dev, indio_dev);
}

static int mt6359_bat_read_table(struct mt6359_bat_thermal *bt)
{
	static const char prop[] = "temperature-lookup-table";
	int i, ret, n = device_property_count_u32(bt->dev, prop);

	if (n < 4 || n % 2)
		return dev_err_probe(bt->dev, n < 0 ? n : -EINVAL, "%s: invalid length\n", prop);
	bt->npoints = n / 2;
	bt->table = devm_kcalloc(bt->dev, bt->npoints, sizeof(*bt->table), GFP_KERNEL);
	if (!bt->table)
		return -ENOMEM;
	ret = device_property_read_u32_array(bt->dev, prop, (u32 *)bt->table, n);
	if (ret)
		return ret;
	for (i = 1; i < bt->npoints; i++)
		if (bt->table[i].temp <= bt->table[i - 1].temp ||
		    bt->table[i].mv >= bt->table[i - 1].mv)
			return dev_err_probe(bt->dev, -EINVAL, "%s: not monotonic\n", prop);
	return 0;
}

static void mt6359_bat_off(void *data)
{
	struct mt6359_bat_thermal *bt = data;

	guard(mutex)(&bt->lock);
	bt->suspended = true;
	mt6359_bat_stop(bt);
}

static int mt6359_bat_thermal_probe(struct platform_device *pdev)
{
	struct mt6397_chip *pmic = dev_get_drvdata(pdev->dev.parent);
	struct device *dev = &pdev->dev;
	struct mt6359_bat_thermal *bt;
	int i, irq, ret;

	bt = devm_kzalloc(dev, sizeof(*bt), GFP_KERNEL);
	if (!bt)
		return -ENOMEM;
	bt->dev = dev;
	bt->regmap = pmic->regmap;
	platform_set_drvdata(pdev, bt);
	ret = devm_mutex_init(dev, &bt->lock);
	if (ret)
		return ret;
	bt->channel = devm_iio_channel_get(dev, "sensor-channel");
	if (IS_ERR(bt->channel))
		return dev_err_probe(dev, PTR_ERR(bt->channel), "ADC channel\n");
	ret = mt6359_bat_read_table(bt);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mt6359_bat_off, bt);
	if (ret)
		return ret;

	bt->tz = devm_thermal_of_zone_register(dev, 0, bt, &mt6359_bat_thermal_ops);
	if (IS_ERR(bt->tz))
		return dev_err_probe(dev, PTR_ERR(bt->tz), "thermal zone\n");

	devm_thermal_add_hwmon_sysfs(dev, bt->tz);

	for (i = 0; i < 2; i++) {
		irq = platform_get_irq(pdev, i);
		if (irq < 0)
			return irq;
		ret = devm_request_threaded_irq(dev, irq, NULL, mt6359_bat_irq,
						IRQF_ONESHOT, dev_name(dev), bt);
		if (ret)
			return dev_err_probe(dev, ret, "interrupt\n");
	}
	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	return mt6359_bat_register_iio(bt);
}

/*
 * The interrupt controller of the PMIC wakes the system for every interrupt
 * that is enabled. Without a charger there is nothing to adapt: switch the
 * detection off, for no measurements and no wakeup.
 */
static int mt6359_bat_thermal_prepare(struct device *dev)
{
	struct mt6359_bat_thermal *bt = dev_get_drvdata(dev);
	int ret;

	if (device_may_wakeup(dev) && power_supply_is_system_supplied() > 0)
		return 0;

	guard(mutex)(&bt->lock);
	bt->suspended = true;
	ret = mt6359_bat_stop(bt);
	/* complete() is not called for a device that failed to prepare */
	if (ret) {
		bt->suspended = false;
		mt6359_bat_start(bt);
	}
	return ret;
}

static void mt6359_bat_thermal_complete(struct device *dev)
{
	struct mt6359_bat_thermal *bt = dev_get_drvdata(dev);

	guard(mutex)(&bt->lock);
	if (!bt->suspended)
		return;
	bt->suspended = false;
	if (mt6359_bat_start(bt))
		dev_err(dev, "cannot restart the temperature detection\n");
}

static const struct dev_pm_ops mt6359_bat_thermal_pm_ops = {
	.prepare = pm_sleep_ptr(mt6359_bat_thermal_prepare),
	.complete = pm_sleep_ptr(mt6359_bat_thermal_complete),
};

static const struct of_device_id mt6359_bat_thermal_of_match[] = {
	{ .compatible = "mediatek,mt6359-battery-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6359_bat_thermal_of_match);

static struct platform_driver mt6359_bat_thermal_driver = {
	.driver = {
		.name = "mt6359-battery-thermal",
		.of_match_table = mt6359_bat_thermal_of_match,
		.pm = pm_sleep_ptr(&mt6359_bat_thermal_pm_ops),
	},
	.probe = mt6359_bat_thermal_probe,
};
module_platform_driver(mt6359_bat_thermal_driver);

MODULE_DESCRIPTION("MediaTek MT6359 battery thermistor");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
