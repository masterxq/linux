// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6359 PMIC: 26 MHz clock buffers of the DCXO.
 *
 * The DCXO of the MT6359 drives the 26 MHz crystal clock to several buffered
 * outputs (XO_EXTBUF1..7, there is no XO_EXTBUF5). Each output has a mode
 * field and a manual enable bit: in mode 0 the output follows the enable bit
 * (software control), the other modes hand it to hardware request signals of
 * the SoC (SRCLKEN) or the connectivity and modem subsystems.
 *
 * Only outputs that are under software control are switched here: prepare
 * sets the enable bit, unprepare clears it. The mode of an output is never
 * changed, so outputs that the boot firmware hands to hardware control are
 * left alone and their prepare/unprepare do nothing. Outputs keep their boot
 * state until a consumer releases them; the clock core does not switch off
 * unused outputs, they may feed chips that have no driver.
 */

#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <dt-bindings/clock/mediatek,mt6359-clk.h>

#define MT6359_DCXO_CW00		0x788
#define MT6359_DCXO_CW09		0x79e
/* each control word has a write-1-to-set and a write-1-to-clear alias */
#define MT6359_DCXO_SET			0x2
#define MT6359_DCXO_CLR			0x4

#define MT6359_XO_MODE_SW		0
#define MT6359_XO_RATE			26000000

struct mt6359_xo_desc {
	const char *name;
	u16 reg;
	u8 mode_shift;		/* 2-bit mode field */
	u8 en_shift;		/* manual enable */
};

static const struct mt6359_xo_desc mt6359_xo_descs[] = {
	[MT6359_CLK_XO_EXTBUF1] = { "xo_extbuf1", MT6359_DCXO_CW00, 0, 2 },
	[MT6359_CLK_XO_EXTBUF2] = { "xo_extbuf2", MT6359_DCXO_CW00, 3, 5 },
	[MT6359_CLK_XO_EXTBUF3] = { "xo_extbuf3", MT6359_DCXO_CW00, 6, 8 },
	[MT6359_CLK_XO_EXTBUF4] = { "xo_extbuf4", MT6359_DCXO_CW00, 9, 11 },
	[MT6359_CLK_XO_EXTBUF6] = { "xo_extbuf6", MT6359_DCXO_CW09, 9, 11 },
	[MT6359_CLK_XO_EXTBUF7] = { "xo_extbuf7", MT6359_DCXO_CW09, 12, 14 },
};

struct mt6359_xo {
	struct clk_hw hw;
	struct regmap *regmap;
	const struct mt6359_xo_desc *desc;
};

struct mt6359_clk {
	struct mt6359_xo xo[ARRAY_SIZE(mt6359_xo_descs)];
	struct clk_hw_onecell_data *data;
};

static struct mt6359_xo *to_mt6359_xo(struct clk_hw *hw)
{
	return container_of(hw, struct mt6359_xo, hw);
}

static int mt6359_xo_read(struct mt6359_xo *xo, bool *sw, bool *en)
{
	const struct mt6359_xo_desc *d = xo->desc;
	unsigned int val;
	int ret;

	ret = regmap_read(xo->regmap, d->reg, &val);
	if (ret)
		return ret;
	*sw = ((val >> d->mode_shift) & 0x3) == MT6359_XO_MODE_SW;
	*en = val & BIT(d->en_shift);
	return 0;
}

static int mt6359_xo_switch(struct clk_hw *hw, bool on)
{
	struct mt6359_xo *xo = to_mt6359_xo(hw);
	const struct mt6359_xo_desc *d = xo->desc;
	bool sw, en;
	int ret;

	ret = mt6359_xo_read(xo, &sw, &en);
	if (ret)
		return ret;
	/* under hardware control: the request signals switch the output */
	if (!sw)
		return 0;

	return regmap_write(xo->regmap, d->reg + (on ? MT6359_DCXO_SET : MT6359_DCXO_CLR),
			    BIT(d->en_shift));
}

static int mt6359_xo_prepare(struct clk_hw *hw)
{
	return mt6359_xo_switch(hw, true);
}

static void mt6359_xo_unprepare(struct clk_hw *hw)
{
	mt6359_xo_switch(hw, false);
}

static int mt6359_xo_is_prepared(struct clk_hw *hw)
{
	bool sw, en;

	if (mt6359_xo_read(to_mt6359_xo(hw), &sw, &en))
		return 0;
	return !sw || en;
}

static unsigned long mt6359_xo_recalc_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	return MT6359_XO_RATE;
}

static const struct clk_ops mt6359_xo_ops = {
	.prepare = mt6359_xo_prepare,
	.unprepare = mt6359_xo_unprepare,
	.is_prepared = mt6359_xo_is_prepared,
	.recalc_rate = mt6359_xo_recalc_rate,
};

static int mt6359_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6397_chip *chip = dev_get_drvdata(dev->parent);
	struct mt6359_clk *mc;
	unsigned int i;
	int ret;

	if (!dev->of_node)
		return -ENODEV;

	mc = devm_kzalloc(dev, sizeof(*mc), GFP_KERNEL);
	if (!mc)
		return -ENOMEM;
	mc->data = devm_kzalloc(dev, struct_size(mc->data, hws, ARRAY_SIZE(mt6359_xo_descs)),
				GFP_KERNEL);
	if (!mc->data)
		return -ENOMEM;
	mc->data->num = ARRAY_SIZE(mt6359_xo_descs);

	for (i = 0; i < ARRAY_SIZE(mt6359_xo_descs); i++) {
		struct mt6359_xo *xo = &mc->xo[i];
		struct clk_init_data init = {
			.name = mt6359_xo_descs[i].name,
			.ops = &mt6359_xo_ops,
			/* the outputs may feed chips without a driver */
			.flags = CLK_IGNORE_UNUSED,
		};

		xo->regmap = chip->regmap;
		xo->desc = &mt6359_xo_descs[i];
		xo->hw.init = &init;
		ret = devm_clk_hw_register(dev, &xo->hw);
		if (ret)
			return dev_err_probe(dev, ret, "register %s\n", init.name);
		mc->data->hws[i] = &xo->hw;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, mc->data);
}

static const struct of_device_id mt6359_clk_of_match[] = {
	{ .compatible = "mediatek,mt6359-clk" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6359_clk_of_match);

static struct platform_driver mt6359_clk_driver = {
	.driver = {
		.name = "mt6359-clk",
		.of_match_table = mt6359_clk_of_match,
	},
	.probe = mt6359_clk_probe,
};
module_platform_driver(mt6359_clk_driver);

MODULE_DESCRIPTION("MediaTek MT6359 PMIC clock buffers");
MODULE_LICENSE("GPL");
