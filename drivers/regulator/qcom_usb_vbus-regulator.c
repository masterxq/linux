// SPDX-License-Identifier: GPL-2.0-only
//
// Qualcomm PMIC VBUS output regulator driver
//
// Copyright (c) 2020, The Linux Foundation. All rights reserved.

#include <linux/module.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/regmap.h>

#define CMD_OTG				0x40
#define OTG_EN				BIT(0)
#define OTG_CURRENT_LIMIT_CFG		0x52
#define OTG_CURRENT_LIMIT_MASK		GENMASK(2, 0)
#define OTG_CFG				0x53
#define OTG_EN_SRC_CFG			BIT(1)

/*
 * SMB2 (PMI8998, PM660): registers at offset 0xa0 and above of a peripheral
 * are write protected. A write to one of them only takes effect directly
 * after 0xa5 was written to SEC_ACCESS of the same peripheral.
 */
#define SMB2_OTG_ENG_OTG_CFG		0xc0
#define SMB2_ENG_BUCKBOOST_HALT1_8_MODE	BIT(0)
#define SMB2_SEC_ACCESS			0xd0
#define SMB2_SEC_ACCESS_UNLOCK		0xa5

/* SMB2: the USBIN peripheral follows the OTG peripheral at +0x200 */
#define SMB2_USBIN_INT_RT_STS		0x210
#define SMB2_USBIN_PLUGIN_RT_STS	BIT(4)
#define SMB2_USBIN_CMD_IL		0x240
#define SMB2_USBIN_SUSPEND		BIT(0)

#define PM4125_VBOOST_EN		0x50
#define PM4125_VBOOST_SEL		0x52
#define PM4125_VBOOST_CFG_MASK		GENMASK(1, 0)
#define PM4125_VBOOST_CFG		0x56
#define PM4125_VBOOST_EN_SRC_CFG	BIT(0)

struct qcom_usb_vbus_reg_data {
	u16 cmd_otg;
	u16 otg_cfg;
	u8  otg_en_src_cfg;
	u16 csel_reg;
	u8 csel_mask;
	const unsigned int *curr_table;
	unsigned int n_current_limits;
	u16 vsel_reg;
	u8 vsel_mask;
	const unsigned int *volt_table;
	unsigned int n_voltages;
	const struct regulator_ops *ops;
	bool smb2;
};

struct qcom_usb_vbus {
	struct device *dev;
	struct regmap *regmap;
	u32 base;
	const struct qcom_usb_vbus_reg_data *data;
	/* USBIN suspend state before the boost was enabled */
	bool usbin_suspended;
};

static const unsigned int pm8150b_curr_table[] = {
	500000, 1000000, 1500000, 2000000, 2500000, 3000000,
};

static const unsigned int pm4125_vboost_table[] = {
	4250000, 4500000, 4750000, 5000000,
};

static const struct regulator_ops qcom_usb_vbus_reg_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_current_limit = regulator_get_current_limit_regmap,
	.set_current_limit = regulator_set_current_limit_regmap,
};

static const struct qcom_usb_vbus_reg_data pm8150b_data = {
	.cmd_otg = CMD_OTG,
	.otg_cfg = OTG_CFG,
	.otg_en_src_cfg = OTG_EN_SRC_CFG,
	.csel_reg = OTG_CURRENT_LIMIT_CFG,
	.csel_mask = OTG_CURRENT_LIMIT_MASK,
	.curr_table = pm8150b_curr_table,
	.n_current_limits = ARRAY_SIZE(pm8150b_curr_table),
	.ops = &qcom_usb_vbus_reg_ops,
};

static const unsigned int pmi8998_curr_table[] = {
	250000, 500000, 750000, 1000000, 1250000, 1500000, 1750000, 2000000,
};

static int smb2_vbus_set_halt1_8(struct qcom_usb_vbus *vbus, bool halt)
{
	int ret;

	ret = regmap_write(vbus->regmap, vbus->base + SMB2_SEC_ACCESS,
			   SMB2_SEC_ACCESS_UNLOCK);
	if (ret)
		return ret;

	/* Always write, so the unlock is used by this register */
	return regmap_write_bits(vbus->regmap,
				 vbus->base + SMB2_OTG_ENG_OTG_CFG,
				 SMB2_ENG_BUCKBOOST_HALT1_8_MODE,
				 halt ? SMB2_ENG_BUCKBOOST_HALT1_8_MODE : 0);
}

static int smb2_vbus_set_usbin_suspend(struct qcom_usb_vbus *vbus,
				       bool suspend)
{
	return regmap_update_bits(vbus->regmap,
				  vbus->base + SMB2_USBIN_CMD_IL,
				  SMB2_USBIN_SUSPEND,
				  suspend ? SMB2_USBIN_SUSPEND : 0);
}

/*
 * The SMB2 boost shares the buck-boost converter and the USBIN path with the
 * charger: USBIN is suspended while boosting, so the charger does not draw
 * from the boost output, and the converter's 1-in-8 mode is halted.
 */
static int smb2_vbus_enable(struct regulator_dev *rdev)
{
	struct qcom_usb_vbus *vbus = rdev_get_drvdata(rdev);
	unsigned int val;
	int ret;

	ret = regmap_read(vbus->regmap, vbus->base + SMB2_USBIN_INT_RT_STS,
			  &val);
	if (ret)
		return ret;

	if (val & SMB2_USBIN_PLUGIN_RT_STS) {
		dev_warn(vbus->dev, "VBUS is already present, not boosting\n");
		return -EBUSY;
	}

	ret = regmap_read(vbus->regmap, vbus->base + SMB2_USBIN_CMD_IL, &val);
	if (ret)
		return ret;
	vbus->usbin_suspended = val & SMB2_USBIN_SUSPEND;

	ret = smb2_vbus_set_usbin_suspend(vbus, true);
	if (ret)
		return ret;

	ret = smb2_vbus_set_halt1_8(vbus, true);
	if (ret)
		goto err_usbin;

	ret = regulator_enable_regmap(rdev);
	if (ret)
		goto err_halt;

	dev_dbg(vbus->dev, "boost on\n");

	return 0;

err_halt:
	smb2_vbus_set_halt1_8(vbus, false);
err_usbin:
	smb2_vbus_set_usbin_suspend(vbus, vbus->usbin_suspended);
	return ret;
}

static int smb2_vbus_disable(struct regulator_dev *rdev)
{
	struct qcom_usb_vbus *vbus = rdev_get_drvdata(rdev);
	int ret;

	ret = regulator_disable_regmap(rdev);
	if (ret)
		return ret;

	ret = smb2_vbus_set_halt1_8(vbus, false);
	if (ret)
		return ret;

	dev_dbg(vbus->dev, "boost off\n");

	return smb2_vbus_set_usbin_suspend(vbus, vbus->usbin_suspended);
}

static const struct regulator_ops qcom_usb_vbus_smb2_reg_ops = {
	.enable = smb2_vbus_enable,
	.disable = smb2_vbus_disable,
	.is_enabled = regulator_is_enabled_regmap,
	.get_current_limit = regulator_get_current_limit_regmap,
	.set_current_limit = regulator_set_current_limit_regmap,
};

static const struct qcom_usb_vbus_reg_data pmi8998_data = {
	.cmd_otg = CMD_OTG,
	.otg_cfg = OTG_CFG,
	.otg_en_src_cfg = OTG_EN_SRC_CFG,
	.csel_reg = OTG_CURRENT_LIMIT_CFG,
	.csel_mask = OTG_CURRENT_LIMIT_MASK,
	.curr_table = pmi8998_curr_table,
	.n_current_limits = ARRAY_SIZE(pmi8998_curr_table),
	.ops = &qcom_usb_vbus_smb2_reg_ops,
	.smb2 = true,
};

static const struct regulator_ops qcom_usb_vbus_pm4125_reg_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.list_voltage = regulator_list_voltage_table,
};

static const struct qcom_usb_vbus_reg_data pm4125_data = {
	.cmd_otg = PM4125_VBOOST_EN,
	.otg_cfg = PM4125_VBOOST_CFG,
	.otg_en_src_cfg = PM4125_VBOOST_EN_SRC_CFG,
	.vsel_reg = PM4125_VBOOST_SEL,
	.vsel_mask = PM4125_VBOOST_CFG_MASK,
	.volt_table = pm4125_vboost_table,
	.n_voltages = ARRAY_SIZE(pm4125_vboost_table),
	.ops = &qcom_usb_vbus_pm4125_reg_ops,
};

/*
 * The PMIC keeps the boost running across a warm reset. Switch it off when
 * nothing has asked for it, so the port never sources VBUS on its own.
 */
static void qcom_usb_vbus_force_off(struct qcom_usb_vbus *vbus)
{
	unsigned int val;

	if (regmap_read(vbus->regmap, vbus->base + vbus->data->cmd_otg, &val) ||
	    !(val & OTG_EN))
		return;

	dev_info(vbus->dev, "switching off the VBUS output\n");
	regmap_clear_bits(vbus->regmap, vbus->base + vbus->data->cmd_otg,
			  OTG_EN);

	if (vbus->data->smb2) {
		smb2_vbus_set_halt1_8(vbus, false);
		smb2_vbus_set_usbin_suspend(vbus, false);
	}
}

static int qcom_usb_vbus_regulator_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct qcom_usb_vbus_reg_data *data;
	struct regulator_dev *rdev;
	struct regulator_desc *rdesc;
	struct regmap *regmap;
	struct regulator_config config = { };
	struct regulator_init_data *init_data;
	struct qcom_usb_vbus *vbus;
	int ret;
	u32 base;

	ret = of_property_read_u32(dev->of_node, "reg", &base);
	if (ret < 0) {
		dev_err(dev, "no base address found\n");
		return ret;
	}

	data = of_device_get_match_data(dev);
	if (!data)
		return -EINVAL;

	regmap = dev_get_regmap(dev->parent, NULL);
	if (!regmap) {
		dev_err(dev, "Failed to get regmap\n");
		return -ENOENT;
	}

	vbus = devm_kzalloc(dev, sizeof(*vbus), GFP_KERNEL);
	if (!vbus)
		return -ENOMEM;

	vbus->dev = dev;
	vbus->regmap = regmap;
	vbus->base = base;
	vbus->data = data;
	platform_set_drvdata(pdev, vbus);

	qcom_usb_vbus_force_off(vbus);

	rdesc = devm_kzalloc(dev, sizeof(*rdesc), GFP_KERNEL);
	if (!rdesc)
		return -ENOMEM;

	rdesc->name = "usb_vbus";
	rdesc->ops = data->ops;
	rdesc->owner = THIS_MODULE;
	rdesc->type = REGULATOR_VOLTAGE;
	rdesc->enable_reg = base + data->cmd_otg;
	rdesc->enable_mask = OTG_EN;

	if (data->curr_table) {
		rdesc->curr_table = data->curr_table;
		rdesc->n_current_limits = data->n_current_limits;
		rdesc->csel_reg = base + data->csel_reg;
		rdesc->csel_mask = data->csel_mask;
	}

	if (data->volt_table) {
		rdesc->volt_table = data->volt_table;
		rdesc->n_voltages = data->n_voltages;
		rdesc->vsel_reg = base + data->vsel_reg;
		rdesc->vsel_mask = data->vsel_mask;
	}

	init_data = of_get_regulator_init_data(dev, dev->of_node, rdesc);
	if (!init_data)
		return -ENOMEM;

	config.dev = dev;
	config.init_data = init_data;
	config.of_node = dev->of_node;
	config.regmap = regmap;
	config.driver_data = vbus;

	rdev = devm_regulator_register(dev, rdesc, &config);
	if (IS_ERR(rdev)) {
		ret = PTR_ERR(rdev);
		dev_err(dev, "not able to register vbus reg %d\n", ret);
		return ret;
	}

	/* Disable HW logic for VBUS enable */
	regmap_update_bits(regmap, base + data->otg_cfg, data->otg_en_src_cfg, 0);

	return 0;
}

static void qcom_usb_vbus_regulator_shutdown(struct platform_device *pdev)
{
	qcom_usb_vbus_force_off(platform_get_drvdata(pdev));
}

static const struct of_device_id qcom_usb_vbus_regulator_match[] = {
	{ .compatible = "qcom,pm8150b-vbus-reg", .data = &pm8150b_data },
	{ .compatible = "qcom,pm4125-vbus-reg",  .data = &pm4125_data },
	{ .compatible = "qcom,pmi8998-vbus-reg", .data = &pmi8998_data },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_usb_vbus_regulator_match);

static struct platform_driver qcom_usb_vbus_regulator_driver = {
	.driver		= {
		.name	= "qcom-usb-vbus-regulator",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table = qcom_usb_vbus_regulator_match,
	},
	.probe		= qcom_usb_vbus_regulator_probe,
	.shutdown	= qcom_usb_vbus_regulator_shutdown,
};
module_platform_driver(qcom_usb_vbus_regulator_driver);

MODULE_DESCRIPTION("Qualcomm USB vbus regulator driver");
MODULE_LICENSE("GPL");
