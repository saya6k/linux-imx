/*
 * MAX77696 PMIC on the Kindle Oasis (Lab126 duet): MFD core.
 *
 * The Lab126 3.0 kernel drives the chip through its own framework
 * (drivers/mfd/max77696-*.c, about 25k lines).  This is a fresh 4.9 driver
 * built from that source's register map.  The core owns the main I2C address
 * (0x3c), shares one uncached regmap with its cells (the probe's init still
 * writes a few registers itself), demultiplexes the two top-level interrupt
 * registers for the cells and for the chip's other I2C functions (RTC 0x68,
 * UIC 0x35, fuel gauge 0x34, which are their own DT nodes), and powers off.
 *
 * Licensed under the GPL-2.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mfd/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/reboot.h>
#include <linux/regmap.h>

#define GLBLCNFG0	0x00
#define GLBLCNFG0_FSHDN	BIT(2)
#define GLBLCNFG2	0x02
#define GLBLCNFG2_WAKES	(BIT(3) | BIT(2) | BIT(1))	/* RTCAWK, WDWK, MROWK */
#define INTTOP1		0xa2	/* status; mask at +1 */

static const struct regmap_config max77696_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.cache_type = REGCACHE_NONE,
};

/*
 * hwirq numbers as the DT uses them: INTTOP1 bits 0-7.  INTTOP2 (CHGB, EPD,
 * WLED, ADC at 0xa4/0xa5) is not wired up yet: 4.9's regmap-irq has no
 * per-chip register stride for the interleaved status/mask pairs.
 */
static const struct regmap_irq max77696_irqs[] = {
	REGMAP_IRQ_REG(0, 0, BIT(0)),	/* UIC */
	REGMAP_IRQ_REG(1, 0, BIT(1)),	/* LDO */
	REGMAP_IRQ_REG(2, 0, BIT(2)),	/* CHGA */
	REGMAP_IRQ_REG(3, 0, BIT(3)),	/* RTC */
	REGMAP_IRQ_REG(4, 0, BIT(4)),	/* GPIO */
	REGMAP_IRQ_REG(5, 0, BIT(5)),	/* FG */
	REGMAP_IRQ_REG(6, 0, BIT(6)),	/* BUCK */
	REGMAP_IRQ_REG(7, 0, BIT(7)),	/* TOPSYS: EN0 (power key) and the global events */
};

static const struct regmap_irq_chip max77696_irq_chip = {
	.name = "max77696",
	.status_base = INTTOP1,
	.mask_base = INTTOP1 + 1,
	.num_regs = 1,
	.irqs = max77696_irqs,
	.num_irqs = ARRAY_SIZE(max77696_irqs),
};

static const struct resource onkey_res[] = {
	DEFINE_RES_IRQ_NAMED(7, "topsys"),
};

static const struct resource charger_res[] = {
	DEFINE_RES_IRQ_NAMED(2, "chga"),
};

static const struct mfd_cell max77696_cells[] = {
	{ .name = "max77696-regulator", },
	{ .name = "duet-max77696-epd", .of_compatible = "amazon,duet-max77696-epd", },
	{ .name = "max77696-onkey", .resources = onkey_res, .num_resources = 1, },
	{ .name = "max77696-charger", .resources = charger_res, .num_resources = 1, },
	{ .name = "max77696-backlight", },
	{ .name = "max77696-leds", },
	{ .name = "max77696-adc", },
};

static struct regmap *poweroff_map;

/*
 * readom android-core 1064/1065, measured on this device: a full shutdown
 * that resets the registers (FSHDN | SFTPDRR) and Lab126's factory ship both
 * turn the Oasis straight back on; clearing the RTC alarm, watchdog and
 * manual-reset wakes and then a full shutdown that keeps the registers stays
 * off, and holding the power key about ten seconds starts it again.  Done from
 * a power-off notifier, while interrupts (and so I2C) still work.
 */
static int max77696_poweroff_notify(struct notifier_block *nb, unsigned long code, void *unused)
{
	if (code != SYS_POWER_OFF || !poweroff_map)
		return NOTIFY_DONE;
	regmap_update_bits(poweroff_map, GLBLCNFG2, GLBLCNFG2_WAKES, 0);
	regmap_write(poweroff_map, GLBLCNFG0, 0);
	regmap_write(poweroff_map, GLBLCNFG0, GLBLCNFG0_FSHDN);
	mdelay(1000);
	return NOTIFY_DONE;
}

static struct notifier_block max77696_poweroff_nb = {
	.notifier_call = max77696_poweroff_notify,
	.priority = INT_MIN,	/* the last thing done */
};

static int max77696_probe(struct i2c_client *client)
{
	struct regmap_irq_chip_data *irq_data = NULL;
	struct regmap *map;
	unsigned int cid = 0;
	int ret;

	map = devm_regmap_init_i2c(client, &max77696_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);
	regmap_read(map, 0x20, &cid);
	dev_info(&client->dev, "MAX77696 at 0x%02x (CID 0x%02x), irq %d\n", client->addr, cid, client->irq);

	if (client->irq > 0) {
		ret = devm_regmap_add_irq_chip(&client->dev, map, client->irq,
				IRQF_ONESHOT | IRQF_SHARED, 0, &max77696_irq_chip, &irq_data);
		if (ret) {
			dev_err(&client->dev, "interrupts: %d\n", ret);
			irq_data = NULL;
		}
	}
	if (of_property_read_bool(client->dev.of_node, "system-power-controller")) {
		poweroff_map = map;
		register_reboot_notifier(&max77696_poweroff_nb);
	}
	return devm_mfd_add_devices(&client->dev, PLATFORM_DEVID_NONE, max77696_cells,
				    ARRAY_SIZE(max77696_cells), NULL, 0,
				    irq_data ? regmap_irq_get_domain(irq_data) : NULL);
}

static const struct of_device_id max77696_of_match[] = {
	{ .compatible = "maxim,max77696" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77696_of_match);

static const struct i2c_device_id max77696_id[] = {
	{ "max77696", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max77696_id);

static struct i2c_driver max77696_driver = {
	.driver = {
		.name = "max77696",
		.of_match_table = max77696_of_match,
	},
	.probe = max77696_probe,
	.id_table = max77696_id,
};

static int __init max77696_init(void)
{
	return i2c_add_driver(&max77696_driver);
}
/* Before the regulator and EPD cells' consumers (cpufreq, EPDC) probe. */
subsys_initcall(max77696_init);

MODULE_DESCRIPTION("MAX77696 PMIC core (Kindle Oasis)");
MODULE_LICENSE("GPL v2");
