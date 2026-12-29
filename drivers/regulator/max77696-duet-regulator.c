/*
 * MAX77696 bucks, LDOs and load switches on the Kindle Oasis (Lab126 duet).
 *
 * Register layout from the Lab126 3.0 driver (include/max77696_registers.h,
 * drivers/regulator/max77696-{buck,ldo,lsw}.c):
 *   BUCKn  VOUT 0x31/0x33/0x35..0x38, 600 mV + 12.5 mV steps;
 *          VOUTCNFG 0x39..0x3e, BUCKPWRMD bits 5:4 (0 = off)
 *   LDOn   CNFG1 0x43 + 2(n-1): PWRMD bits 7:6 (0 = off), TV bits 5:0
 *   LSWn   CNTRL 0x5c..0x5f: OUTLS bit 0
 * A rail counts as on whenever its power-mode field is non-zero: the PMIC's
 * flexible power sequencer may hold it in a low-power mode, and the regulator
 * core must not "enable" (rewrite) a rail it only misread as off.
 *
 * Suspend: deep sleep asserts PMIC_STBY_REQ, and the sequencer then drops
 * BUCK1 (VDDARM), which sits in FPS2 at power-up slot 3 with the longest slot
 * time (TFPS 7); left so, deep sleep here never came back (the board reset).
 * Lab126's max77696_buck_suspend() moves BUCK1 to slot 0 and TFPS 0 for the
 * length of a suspend; do the same. Its LDO driver also lowers LDO7 from 3.2 V
 * to 1.8 V over a suspend.
 *
 * Licensed under the GPL-2.
 */
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/suspend.h>

#define MAX77696_LDO7_CNFG1	0x4f
#define MAX77696_LDO_TV_MASK	0x3f
#define MAX77696_LDO7_TV_SUSPEND	0x14	/* 800 mV + 20 * 50 mV */
#define MAX77696_CNFG_FPS2	0x82
#define MAX77696_FPSBUCK1	0x8c
/* FPSBUCK: SRC bits 7:6 (2 = FPS2), PU slot bits 5:3, PD slot bits 2:0 */
#define MAX77696_FPSBUCK1_SUSPEND	((2 << 6) | (0 << 3) | 7)

/*
 * What the stock drivers switch off in suspend and this board keeps on: the
 * USB PHY (LDO2, only without a cable), the panel logic (LSW1) and the touch
 * controller (LSW2, LSW3). Behind bit 5 of pm_imx6.duet_sleep.
 */
#define DUET_SLEEP_RAILS_OFF	BIT(5)
#define MAX77696_CHG_INT_OK	0x0a
#define MAX77696_CHGINA_OK	BIT(6)
extern unsigned int duet_sleep;

static const struct {
	u8 reg, mask, val;
} max77696_sleep_rails[] = {
	{ 0x45, 0xc0 }, { 0x5c, 0x01 }, { 0x5d, 0x01 }, { 0x5e, 0x01 },
	{ 0x39, 0x30, 0x10 }, { 0x3a, 0x30, 0x10 },	/* BUCK1, 2: dynamic standby */
};

struct max77696_regulator {
	unsigned int rail[ARRAY_SIZE(max77696_sleep_rails)];
	bool rail_cut[ARRAY_SIZE(max77696_sleep_rails)];
	struct regmap *map;
	unsigned int fpsbuck1, cnfg_fps2, ldo7;
	bool fps_patched;
};

static int max77696_is_enabled(struct regulator_dev *rdev)
{
	unsigned int val;
	int ret = regmap_read(rdev->regmap, rdev->desc->enable_reg, &val);

	return ret ? ret : !!(val & rdev->desc->enable_mask);
}

static const struct regulator_ops max77696_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = max77696_is_enabled,
};

static const struct regulator_ops max77696_lsw_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = max77696_is_enabled,
};

#define BUCK(_n, _vout)							\
	{								\
		.name = "buck" #_n, .of_match = "buck" #_n,		\
		.regulators_node = "regulators", .id = _n - 1,		\
		.ops = &max77696_ops, .type = REGULATOR_VOLTAGE,	\
		.owner = THIS_MODULE, .n_voltages = 224,		\
		.min_uV = 600000, .uV_step = 12500,			\
		.ramp_delay = 2500,					\
		.vsel_reg = _vout, .vsel_mask = 0xff,			\
		.enable_reg = 0x38 + _n, .enable_mask = 0x30,		\
		.enable_val = 0x30,					\
	}

#define LDO(_n, _min, _step)						\
	{								\
		.name = "ldo" #_n, .of_match = "ldo" #_n,		\
		.regulators_node = "regulators", .id = 5 + _n,		\
		.ops = &max77696_ops, .type = REGULATOR_VOLTAGE,	\
		.owner = THIS_MODULE, .n_voltages = 64,			\
		.min_uV = _min, .uV_step = _step,			\
		.vsel_reg = 0x41 + 2 * _n, .vsel_mask = 0x3f,		\
		.enable_reg = 0x41 + 2 * _n, .enable_mask = 0xc0,	\
		.enable_val = 0xc0,					\
	}

#define LSW(_n)								\
	{								\
		.name = "lsw" #_n, .of_match = "lsw" #_n,		\
		.regulators_node = "regulators", .id = 15 + _n,		\
		.ops = &max77696_lsw_ops, .type = REGULATOR_VOLTAGE,	\
		.owner = THIS_MODULE,					\
		.enable_reg = 0x5b + _n, .enable_mask = 0x01,		\
	}

static const struct regulator_desc max77696_regulators[] = {
	BUCK(1, 0x31), BUCK(2, 0x33), BUCK(3, 0x35),
	BUCK(4, 0x36), BUCK(5, 0x37), BUCK(6, 0x38),
	LDO(1, 800000, 50000), LDO(2, 800000, 50000), LDO(3, 800000, 50000),
	LDO(4, 800000, 25000), LDO(5, 800000, 25000), LDO(6, 800000, 50000),
	LDO(7, 800000, 50000), LDO(8, 800000, 25000), LDO(9, 800000, 25000),
	LDO(10, 2400000, 50000),
	LSW(1), LSW(2), LSW(3), LSW(4),
};

static int max77696_regulator_probe(struct platform_device *pdev)
{
	struct regulator_config config = { };
	struct regmap *map = dev_get_regmap(pdev->dev.parent, NULL);
	struct max77696_regulator *priv;
	int i;

	if (!map)
		return -ENODEV;
	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->map = map;
	platform_set_drvdata(pdev, priv);
	config.dev = pdev->dev.parent;
	config.regmap = map;
	for (i = 0; i < ARRAY_SIZE(max77696_regulators); i++) {
		struct regulator_dev *rdev = devm_regulator_register(&pdev->dev,
				&max77696_regulators[i], &config);
		if (IS_ERR(rdev)) {
			dev_err(&pdev->dev, "%s: %ld\n", max77696_regulators[i].name,
				PTR_ERR(rdev));
			return PTR_ERR(rdev);
		}
	}
	return 0;
}

static int max77696_regulator_suspend(struct device *dev)
{
	struct max77696_regulator *priv = dev_get_drvdata(dev);
	int ret;

	/* only deep sleep asserts PMIC_STBY_REQ */
	if (pm_suspend_target_state != PM_SUSPEND_MEM)
		return 0;

	ret = regmap_read(priv->map, MAX77696_FPSBUCK1, &priv->fpsbuck1);
	if (!ret)
		ret = regmap_read(priv->map, MAX77696_CNFG_FPS2, &priv->cnfg_fps2);
	if (!ret)
		ret = regmap_write(priv->map, MAX77696_FPSBUCK1,
				   MAX77696_FPSBUCK1_SUSPEND);
	if (ret)
		goto err;
	ret = regmap_write(priv->map, MAX77696_CNFG_FPS2, 0);
	if (ret) {
		/* no resume follows a failed suspend */
		regmap_write(priv->map, MAX77696_FPSBUCK1, priv->fpsbuck1);
		goto err;
	}
	priv->fps_patched = true;
	/* only costs power if it fails */
	if (regmap_read(priv->map, MAX77696_LDO7_CNFG1, &priv->ldo7) ||
	    regmap_update_bits(priv->map, MAX77696_LDO7_CNFG1,
			       MAX77696_LDO_TV_MASK, MAX77696_LDO7_TV_SUSPEND)) {
		dev_warn(dev, "LDO7 not lowered\n");
		priv->ldo7 = 0;
	}
	return 0;
err:
	dev_err(dev, "FPS setup for suspend: %d\n", ret);
	return ret;
}

static int max77696_regulator_resume(struct device *dev)
{
	struct max77696_regulator *priv = dev_get_drvdata(dev);
	int ret, ret2;

	if (!priv->fps_patched)
		return 0;
	priv->fps_patched = false;
	if (priv->ldo7) {
		if (regmap_write(priv->map, MAX77696_LDO7_CNFG1, priv->ldo7))
			dev_err(dev, "LDO7 not restored\n");
		usleep_range(1000, 2000);
	}
	ret = regmap_write(priv->map, MAX77696_FPSBUCK1, priv->fpsbuck1);
	ret2 = regmap_write(priv->map, MAX77696_CNFG_FPS2, priv->cnfg_fps2);
	if (ret || ret2)
		dev_err(dev, "FPS restore after suspend: %d %d\n", ret, ret2);
	return ret ? ret : ret2;
}

/* Late, so that the panel and touch drivers are done with their supplies. */
static int max77696_regulator_suspend_late(struct device *dev)
{
	struct max77696_regulator *priv = dev_get_drvdata(dev);
	unsigned int ok;
	int i;

	if (pm_suspend_target_state != PM_SUSPEND_MEM ||
	    !(duet_sleep & DUET_SLEEP_RAILS_OFF))
		return 0;
	if (regmap_read(priv->map, MAX77696_CHG_INT_OK, &ok))
		ok = MAX77696_CHGINA_OK;
	for (i = ok & MAX77696_CHGINA_OK ? 1 : 0; i < ARRAY_SIZE(max77696_sleep_rails); i++) {
		if (regmap_read(priv->map, max77696_sleep_rails[i].reg, &priv->rail[i]))
			continue;
		/* set even if the write fails: it may have reached the chip */
		priv->rail_cut[i] = true;
		if (regmap_write(priv->map, max77696_sleep_rails[i].reg,
				 (priv->rail[i] & ~max77696_sleep_rails[i].mask) |
				 max77696_sleep_rails[i].val))
			dev_warn(dev, "rail 0x%02x not cut\n", max77696_sleep_rails[i].reg);
	}
	return 0;
}

static int max77696_regulator_resume_early(struct device *dev)
{
	struct max77696_regulator *priv = dev_get_drvdata(dev);
	bool cut = false;
	int i, try;

	for (i = 0; i < ARRAY_SIZE(max77696_sleep_rails); i++) {
		if (!priv->rail_cut[i])
			continue;
		cut = true;
		priv->rail_cut[i] = false;
		for (try = 0; try < 3; try++)
			if (!regmap_write(priv->map, max77696_sleep_rails[i].reg, priv->rail[i]))
				break;
		if (try == 3)
			dev_err(dev, "rail 0x%02x not restored\n", max77696_sleep_rails[i].reg);
	}
	if (cut)
		usleep_range(2000, 3000);
	return 0;
}

static const struct dev_pm_ops max77696_regulator_pm = {
	SYSTEM_SLEEP_PM_OPS(max77696_regulator_suspend, max77696_regulator_resume)
	LATE_SYSTEM_SLEEP_PM_OPS(max77696_regulator_suspend_late,
				 max77696_regulator_resume_early)
};

static struct platform_driver max77696_regulator_driver = {
	.driver = {
		.name = "max77696-regulator",
		.pm = pm_sleep_ptr(&max77696_regulator_pm),
	},
	.probe = max77696_regulator_probe,
};

static int __init max77696_regulator_init(void)
{
	return platform_driver_register(&max77696_regulator_driver);
}
subsys_initcall(max77696_regulator_init);

MODULE_DESCRIPTION("MAX77696 regulators (Kindle Oasis)");
MODULE_LICENSE("GPL v2");
