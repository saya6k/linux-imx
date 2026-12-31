/*
 * MAX77696 EPD power block for the Kindle Oasis (Lab126 duet): a cell of the
 * MAX77696 core (max77696-duet-core.c), sharing its regmap.
 *
 * The Lab126 3.0 kernel drives it through its MAX77696 MFD (regulator/
 * max77696-epd.c).  Only what the EPDC driver needs is here: the DISPLAY rail
 * (EPDCNFG.EPDEN, the EPD supply sequencer, done when EPD_PWRSTAT goes high),
 * VCOM (EPDCNFG.VCOMEN), and DISP_GATED (LSW1), turned on at probe as stock does.  The VCOM level is left as the PMIC holds it: the
 * stock system set it from the panel and the handoff does not reset the PMIC.
 *
 * Licensed under the GPL-2.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/platform_device.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define EPDCNFG		0x60
#define EPDCNFG_EPDEN	BIT(7)
#define EPDCNFG_VCOMEN	BIT(6)
#define EPDINT		0x62
#define EPDVCOM		0x64
#define EPDVCOMR	0xb4
#define VCOM_STEP_UV	9985
#define LSW1_CNTRL	0x5c	/* DISP_GATED: the panel's 3.2 V logic supply */
#define LSW_OUTLS	BIT(0)

struct duet_epd {
	struct regmap *map;
	struct gpio_desc *pwrgood;
	struct device *dev;
};

static int duet_display_enable(struct regulator_dev *rdev)
{
	struct duet_epd *epd = rdev_get_drvdata(rdev);
	unsigned int fault = 0;
	int ret, ms;

	ret = regmap_update_bits(epd->map, EPDCNFG, EPDCNFG_EPDEN, EPDCNFG_EPDEN);
	if (ret)
		return ret;
	/* Stock waits on the POK interrupt; poll the same line, up to 100 ms. */
	for (ms = 0; ms < 100; ms += 2) {
		if (gpiod_get_value_cansleep(epd->pwrgood))
			return 0;
		usleep_range(2000, 2500);
	}
	regmap_read(epd->map, EPDINT, &fault);
	dev_err(epd->dev, "EPD power not good after 100 ms (EPDINT=0x%02x)\n", fault);
	return -ETIMEDOUT;
}

static int duet_display_disable(struct regulator_dev *rdev)
{
	struct duet_epd *epd = rdev_get_drvdata(rdev);

	return regmap_update_bits(epd->map, EPDCNFG, EPDCNFG_EPDEN, 0);
}

static int duet_display_is_enabled(struct regulator_dev *rdev)
{
	struct duet_epd *epd = rdev_get_drvdata(rdev);
	unsigned int v;

	if (regmap_read(epd->map, EPDCNFG, &v) || !(v & EPDCNFG_EPDEN))
		return 0;
	return gpiod_get_value_cansleep(epd->pwrgood);
}

static int duet_vcom_get_voltage(struct regulator_dev *rdev)
{
	struct duet_epd *epd = rdev_get_drvdata(rdev);
	unsigned int lo, hi;
	int ret;

	ret = regmap_read(epd->map, EPDVCOM, &lo);
	if (!ret)
		ret = regmap_read(epd->map, EPDVCOMR, &hi);
	if (ret)
		return ret;
	return (((hi & 1) << 8) | lo) * VCOM_STEP_UV;
}

static const struct regulator_ops duet_display_ops = {
	.enable = duet_display_enable,
	.disable = duet_display_disable,
	.is_enabled = duet_display_is_enabled,
};

static const struct regulator_ops duet_vcom_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_voltage = duet_vcom_get_voltage,
};

static const struct regulator_desc duet_epd_desc[] = {
	{
		.name = "DISPLAY",
		.of_match = of_match_ptr("DISPLAY"),
		.regulators_node = of_match_ptr("regulators"),
		.ops = &duet_display_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
	},
	{
		.name = "VCOM",
		.of_match = of_match_ptr("VCOM"),
		.regulators_node = of_match_ptr("regulators"),
		.ops = &duet_vcom_ops,
		.type = REGULATOR_VOLTAGE,
		.enable_reg = EPDCNFG,
		.enable_mask = EPDCNFG_VCOMEN,
		.owner = THIS_MODULE,
	},
};

static int duet_epd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config config = { };
	struct duet_epd *epd;
	unsigned int cnfg, vcom, lsw, lsw_after;
	int i;

	epd = devm_kzalloc(dev, sizeof(*epd), GFP_KERNEL);
	if (!epd)
		return -ENOMEM;
	epd->dev = dev;
	epd->map = dev_get_regmap(dev->parent, NULL);
	if (!epd->map)
		return -ENODEV;
	epd->pwrgood = devm_gpiod_get(dev, "pwrgood", GPIOD_IN);
	if (IS_ERR(epd->pwrgood))
		return PTR_ERR(epd->pwrgood);

	/*
	 * The stock EPD driver turns on DISP_GATED (LSW1) at probe and off in
	 * suspend; the handoff comes through that suspend path, so it is off here
	 * and the panel's source/gate drivers have no logic supply.
	 */
	regmap_read(epd->map, LSW1_CNTRL, &lsw);
	regmap_update_bits(epd->map, LSW1_CNTRL, LSW_OUTLS, LSW_OUTLS);
	regmap_read(epd->map, LSW1_CNTRL, &lsw_after);
	regmap_read(epd->map, EPDCNFG, &cnfg);
	config.dev = dev;
	config.driver_data = epd;
	platform_set_drvdata(pdev, epd);
	config.regmap = epd->map;
	for (i = 0; i < ARRAY_SIZE(duet_epd_desc); i++) {
		struct regulator_dev *rdev =
			devm_regulator_register(dev, &duet_epd_desc[i], &config);
		if (IS_ERR(rdev))
			return PTR_ERR(rdev);
		if (i == 1)
			vcom = duet_vcom_get_voltage(rdev);
	}
	dev_info(dev, "DISP_GATED 0x%02x->0x%02x EPDCNFG=0x%02x VCOM=%u uV, power good=%d\n",
		 lsw, lsw_after, cnfg, vcom, gpiod_get_value_cansleep(epd->pwrgood));
	return 0;
}

static const struct of_device_id duet_epd_of_match[] = {
	{ .compatible = "amazon,duet-max77696-epd" },
	{ }
};
MODULE_DEVICE_TABLE(of, duet_epd_of_match);

#ifdef CONFIG_PM_SLEEP
static int duet_epd_restore(struct device *dev)
{
	struct duet_epd *epd = dev_get_drvdata(dev);

	/* KindleOS/handoff leaves DISP_GATED (LSW1) off; re-enable panel logic supply. */
	return regmap_update_bits(epd->map, LSW1_CNTRL, LSW_OUTLS, LSW_OUTLS);
}

static const struct dev_pm_ops duet_epd_pm_ops = {
	.restore = duet_epd_restore,
};
#endif

static struct platform_driver duet_epd_driver = {
	.driver = {
		.name = "duet-max77696-epd",
		.of_match_table = duet_epd_of_match,
#ifdef CONFIG_PM_SLEEP
		.pm = &duet_epd_pm_ops,
#endif
	},
	.probe = duet_epd_probe,
};
module_platform_driver(duet_epd_driver);

MODULE_DESCRIPTION("Kindle Oasis MAX77696 EPD power (probe)");
MODULE_LICENSE("GPL v2");
