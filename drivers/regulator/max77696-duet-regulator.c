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
 * Licensed under the GPL-2.
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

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
	int i;

	if (!map)
		return -ENODEV;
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

static struct platform_driver max77696_regulator_driver = {
	.driver = { .name = "max77696-regulator" },
	.probe = max77696_regulator_probe,
};

static int __init max77696_regulator_init(void)
{
	return platform_driver_register(&max77696_regulator_driver);
}
subsys_initcall(max77696_regulator_init);

MODULE_DESCRIPTION("MAX77696 regulators (Kindle Oasis)");
MODULE_LICENSE("GPL v2");
