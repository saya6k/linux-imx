/*
 * MAX77696 on the Kindle Oasis (Lab126 duet): power key, charger status,
 * front light and the two status LEDs, cells of max77696-duet-core.c sharing its regmap.
 *
 * Registers from the Lab126 3.0 source (include/max77696_registers.h,
 * max77696-onkey.c, max77696-charger.c, max77696-bl.c):
 *   GLBLINT 0x05 (EN0_R bit 7 = key down, EN0_F bit 6 = key up), GLBLINTM 0x06,
 *   GLBLSTAT 0x07 (EN0_S bit 7: key held);
 *   CHG_INT_OK 0x0a (CHGINA bit 6: input present), CHG_DTLS_01 0x0c (bits 3:0);
 *   LEDBST_CNTRL1 0x6c (LED1EN bit 7), LED1CURRENT_1/_2 0x6d/0x6e (12 bits);
 *   STATnLEDSET 0x71/0x72 (LEDEN bit 7 = manual, LEDSET 6:0), STATnFLASH
 *   0x73/0x74 (FLASHD 7:4, FLASHP 3:0; on 0xf0, off 0x0f), leds-max77696.c.
 * The charger itself keeps the configuration the stock system gave it.
 *
 * Licensed under the GPL-2.
 */
#include <linux/backlight.h>
#include <linux/input.h>
#include <linux/leds.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#define GLBLINT		0x05
#define GLBLINTM	0x06
#define GLBLSTAT	0x07
#define EN0_R		BIT(7)
#define EN0_F		BIT(6)
#define EN0_S		BIT(7)
#define GLBL_IRQ	BIT(0)	/* GLBLINTM bit 0 gates the PMIC's IRQ output as a whole */

struct onkey {
	struct device *dev;
	struct regmap *map;
	struct input_dev *input;
};

static irqreturn_t onkey_irq(int irq, void *data)
{
	struct onkey *k = data;
	unsigned int ints = 0, stat = 0;

	regmap_read(k->map, GLBLINT, &ints);	/* read clears */
	regmap_read(k->map, GLBLSTAT, &stat);
	if (ints & (EN0_R | EN0_F)) {
		bool down = stat & EN0_S;

		/* let Android read the key before it suspends again */
		pm_wakeup_event(k->dev, 500);
		/* a press that woke the board is often over by the time this runs */
		if (!down && (ints & EN0_R) && (ints & EN0_F)) {
			input_report_key(k->input, KEY_POWER, 1);
			input_sync(k->input);
		}
		input_report_key(k->input, KEY_POWER, down);
		input_sync(k->input);
	}
	return IRQ_HANDLED;
}

static int onkey_probe(struct platform_device *pdev)
{
	struct onkey *k = devm_kzalloc(&pdev->dev, sizeof(*k), GFP_KERNEL);
	int irq, ret;
	unsigned int dummy;

	if (!k)
		return -ENOMEM;
	k->dev = &pdev->dev;
	k->map = dev_get_regmap(pdev->dev.parent, NULL);
	irq = platform_get_irq_byname(pdev, "topsys");
	if (!k->map || irq < 0)
		return irq < 0 ? irq : -ENODEV;
	k->input = devm_input_allocate_device(&pdev->dev);
	if (!k->input)
		return -ENOMEM;
	k->input->name = "max77696-onkey";
	k->input->phys = "max77696-onkey/input0";
	platform_set_drvdata(pdev, k);
	input_set_capability(k->input, EV_KEY, KEY_POWER);
	ret = input_register_device(k->input);
	if (ret)
		return ret;
	regmap_read(k->map, GLBLINT, &dummy);
	regmap_write(k->map, GLBLINTM, (u8)~(EN0_R | EN0_F | GLBL_IRQ));
	ret = devm_request_threaded_irq(&pdev->dev, irq, NULL, onkey_irq,
					IRQF_ONESHOT, "max77696-onkey", k);
	if (ret)
		return ret;
	device_init_wakeup(&pdev->dev, true);
	ret = dev_pm_set_wake_irq(&pdev->dev, irq);
	if (ret)
		dev_warn(&pdev->dev, "no wake irq: %d\n", ret);
	dev_info(&pdev->dev, "power key on irq %d\n", irq);
	return 0;
}

static int onkey_restore(struct device *dev)
{
	struct onkey *k = dev_get_drvdata(dev);
	unsigned int dummy;

	regmap_read(k->map, GLBLINT, &dummy);
	return regmap_write(k->map, GLBLINTM, (u8)~(EN0_R | EN0_F | GLBL_IRQ));
}

static const struct dev_pm_ops onkey_pm_ops = {
	.restore = pm_sleep_ptr(onkey_restore),
};

static struct platform_driver onkey_driver = {
	.driver = {
		.name = "max77696-onkey",
		.pm = pm_sleep_ptr(&onkey_pm_ops),
	},
	.probe = onkey_probe,
};

#define CHG_INT		0x08	/* clears on read; KindleOS unmasks CHGINA, CHG and THM */
#define CHG_INT_OK	0x0a
#define CHGINA_OK	BIT(6)
#define CHG_DTLS_01	0x0c
#define CHG_CNFG_00	0x0f
#define CHG_CNFG_02	0x11
#define CHG_CNFG_06	0x15
#define CHG_CNFG_09	0x18
#define GPIO1_CNFG	0x76	/* DO bit 3, input bit 1 */
#define GPIO1_DO	BIT(3)
#define GPIO1_IN	BIT(1)

static struct regmap *g_duet_chg_map;

void duet_max77696_ensure_charging(void)
{
	if (!g_duet_chg_map)
		return;
	/* Unlock protected charger config registers (CHGPROT = 3 << 2) */
	regmap_write(g_duet_chg_map, CHG_CNFG_06, 0x0c);
	/* MODE=5 (Charger + Buck ON), WDTEN=0 */
	regmap_write(g_duet_chg_map, CHG_CNFG_00, 0x05);
	/* Factory value for WHISKY, whose cell is 247 mAh: 133mA (0x04 * 33.3mA) */
	regmap_write(g_duet_chg_map, CHG_CNFG_02, 0x04);
	/* Factory MAX77696_CHARGER_A_ICL_ILIM_0P5A = 0x99 (500mA CHGINA limit) */
	regmap_write(g_duet_chg_map, CHG_CNFG_09, 0x99);
	/* Re-lock protected charger config registers */
	regmap_write(g_duet_chg_map, CHG_CNFG_06, 0x00);
}
EXPORT_SYMBOL_GPL(duet_max77696_ensure_charging);

/*
 * The battery cover's 5 V output hangs on the PMIC's GPIO1, not on the SoC pin of the first
 * boards: input lets the cover feed us, high stops it.  KindleOS leaves it either way.
 */
int duet_max77696_cover_boost(bool on)
{
	if (!g_duet_chg_map)
		return -EPROBE_DEFER;
	return regmap_update_bits(g_duet_chg_map, GPIO1_CNFG, GPIO1_DO | GPIO1_IN,
				  on ? GPIO1_IN : GPIO1_DO);
}
EXPORT_SYMBOL_GPL(duet_max77696_cover_boost);

#if IS_ENABLED(CONFIG_POWER_SODA_DUET)
extern bool duet_soda_is_docked(void);
extern bool duet_soda_usb_connected(void);
#else
static inline bool duet_soda_is_docked(void) { return false; }
static inline bool duet_soda_usb_connected(void) { return false; }
#endif

static enum power_supply_property charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
};

static int charger_get(struct power_supply *psy, enum power_supply_property psp,
		       union power_supply_propval *val)
{
	struct regmap *map = power_supply_get_drvdata(psy);
	unsigned int ok, dtls;
	bool ext_online;
	int ret = regmap_read(map, CHG_INT_OK, &ok);

	if (!ret)
		ret = regmap_read(map, CHG_DTLS_01, &dtls);
	if (ret)
		return ret;
	/*
	 * With the battery cover attached and no USB cable plugged in, the
	 * cover feeds CHGINA to keep the main cell topped up while the
	 * combined device is discharging. Only report online/charging when
	 * external USB power is actually present.
	 */
	ext_online = !!(ok & CHGINA_OK);
	if (duet_soda_is_docked() && !duet_soda_usb_connected())
		ext_online = false;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = ext_online ? 1 : 0;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		/* CHG_DTLS: 0 dead battery, 1 fast CC, 2 fast CV, 3 top-off, 4 done. */
		if (!ext_online)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if ((dtls & 0xf) <= 3)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if ((dtls & 0xf) == 4)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct power_supply_desc charger_desc = {
	.name = "max77696-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = charger_props,
	.num_properties = ARRAY_SIZE(charger_props),
	.get_property = charger_get,
};

static char *charger_supplied_to[] = { "battery", "max170xx_battery" };

void duet_max77696_leds_update(bool cable);

/* A plug or unplug, asleep too (as stock), or a change of the charging state. */
static irqreturn_t charger_irq(int irq, void *data)
{
	struct power_supply *psy = data;
	struct regmap *map = power_supply_get_drvdata(psy);
	unsigned int ints, ok;

	pm_wakeup_event(psy->dev.parent, 500);
	if (regmap_read(map, CHG_INT, &ints) || regmap_read(map, CHG_INT_OK, &ok))
		return IRQ_NONE;
	duet_max77696_leds_update((ok & CHGINA_OK) &&
				  !(duet_soda_is_docked() && !duet_soda_usb_connected()));
	power_supply_changed(psy);
	return IRQ_HANDLED;
}

static int charger_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = { };
	struct power_supply *psy;
	unsigned int ints;
	int irq, ret;

	cfg.drv_data = dev_get_regmap(pdev->dev.parent, NULL);
	if (!cfg.drv_data)
		return -ENODEV;
	g_duet_chg_map = cfg.drv_data;
	duet_max77696_ensure_charging();
	dev_info(&pdev->dev, "max77696 charger configured: ILIM=500mA, FCC=133mA\n");
	cfg.supplied_to = charger_supplied_to;
	cfg.num_supplicants = ARRAY_SIZE(charger_supplied_to);
	psy = devm_power_supply_register(&pdev->dev, &charger_desc, &cfg);
	if (IS_ERR(psy))
		return PTR_ERR(psy);
	platform_set_drvdata(pdev, psy);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return 0;	/* the LEDs then follow the once-a-second cable check */
	regmap_read(cfg.drv_data, CHG_INT, &ints);
	ret = devm_request_threaded_irq(&pdev->dev, irq, NULL, charger_irq, IRQF_ONESHOT,
					"max77696-charger", psy);
	if (ret) {
		dev_warn(&pdev->dev, "no charger interrupt: %d\n", ret);
		return 0;
	}
	device_init_wakeup(&pdev->dev, true);
	ret = dev_pm_set_wake_irq(&pdev->dev, irq);
	if (ret)
		dev_warn(&pdev->dev, "no wake irq: %d\n", ret);
	return 0;
}

static int charger_restore(struct device *dev)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	unsigned int ints, ok;

	duet_max77696_ensure_charging();
	if (g_duet_chg_map) {
		regmap_read(g_duet_chg_map, CHG_INT, &ints);
		if (!regmap_read(g_duet_chg_map, CHG_INT_OK, &ok))
			duet_max77696_leds_update((ok & CHGINA_OK) &&
				!(duet_soda_is_docked() && !duet_soda_usb_connected()));
	}
	if (psy)
		power_supply_changed(psy);
	return 0;
}

static const struct dev_pm_ops charger_pm_ops = {
	.restore = pm_sleep_ptr(charger_restore),
};

static struct platform_driver charger_driver = {
	.driver = {
		.name = "max77696-charger",
		.pm = pm_sleep_ptr(&charger_pm_ops),
	},
	.probe = charger_probe,
};

#define LEDBST_CNTRL1	0x6c
#define LED1EN		BIT(7)
#define LED1CURRENT_1	0x6d
#define LED1CURRENT_2	0x6e

/*
 * The Kindle's own front light steps (stock 5.16.2.1.1 libfrontlight, the
 * 8.1 port's lights HAL): 25 slider positions and the "max" switch, 12-bit
 * linear current. Android 10's base image writes 0..100 (its framework, Settings
 * and lights HAL all use this one sysfs file), spread here over the steps.
 */
static const u16 fl_steps[] = {
	1, 2, 3, 4, 6, 14, 28, 49, 78, 120, 167, 245, 336, 465, 607, 775, 969,
	1162, 1382, 1627, 1898, 2195, 2531, 2893, 3280, 4095,
};
#define FL_MAX	100

static int fl_current(int level)
{
	int last = ARRAY_SIZE(fl_steps) - 1, pos, i, frac;

	if (level <= 0)
		return 0;
	if (level >= FL_MAX)
		return fl_steps[last];
	/* 1..100 onto 0..last, in 1/256 steps, linear between the Kindle's own. */
	pos = (level - 1) * last * 256 / (FL_MAX - 1);
	i = pos >> 8;
	frac = pos & 0xff;
	return fl_steps[i] + ((fl_steps[i + 1] - fl_steps[i]) * frac >> 8);
}

static int bl_update(struct backlight_device *bd)
{
	struct regmap *map = bl_get_data(bd);
	int b = fl_current(bd->props.brightness);
	int ret;

	if (bd->props.power != FB_BLANK_UNBLANK ||
	    (bd->props.state & (BL_CORE_FBBLANK | BL_CORE_SUSPENDED)))
		b = 0;
	ret = regmap_write(map, LED1CURRENT_1, b >> 4);
	if (!ret)
		ret = regmap_write(map, LED1CURRENT_2, b & 0xf);
	if (!ret)
		ret = regmap_update_bits(map, LEDBST_CNTRL1, LED1EN, b ? LED1EN : 0);
	return ret;
}

static int bl_get(struct backlight_device *bd)
{
	struct regmap *map = bl_get_data(bd);
	unsigned int en, hi, lo, raw;
	int level;

	if (regmap_read(map, LEDBST_CNTRL1, &en) || regmap_read(map, LED1CURRENT_1, &hi) ||
	    regmap_read(map, LED1CURRENT_2, &lo))
		return 0;
	if (!(en & LED1EN))
		return 0;
	/* The lowest level that gives at least the current on the PMIC. */
	raw = (hi << 4) | (lo & 0xf);
	for (level = 1; level < FL_MAX && fl_current(level) < raw; level++)
		;
	return level;
}

/*
 * Single-channel front light (no colour temperature). Expose max_color=0 so the
 * patched UI hides colour controls, and a no-op color=0 so PhoneWindowManager's
 * persistRidiFrontlight() (which checks bright >= 0 && color >= 0) still saves
 * brightness changes from edge swipes and button toggles.
 */
static ssize_t max_color_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "0\n");
}
static DEVICE_ATTR_RO(max_color);

static ssize_t color_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "0\n");
}

static ssize_t color_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_RW(color);

static struct attribute *bl_extra_attrs[] = {
	&dev_attr_max_color.attr,
	&dev_attr_color.attr,
	NULL,
};

static const struct attribute_group bl_extra_group = {
	.attrs = bl_extra_attrs,
};

static const struct backlight_ops bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = bl_update,
	.get_brightness = bl_get,
};

static int bl_probe(struct platform_device *pdev)
{
	struct backlight_properties props = { };
	struct regmap *map = dev_get_regmap(pdev->dev.parent, NULL);
	struct backlight_device *bd;
	int ret;

	if (!map)
		return -ENODEV;
	props.type = BACKLIGHT_RAW;
	props.max_brightness = FL_MAX;
	/* The name the Android 10 base image's framework and Settings write to. */
	bd = devm_backlight_device_register(&pdev->dev, "lm3630a_led", &pdev->dev, map,
					    &bl_ops, &props);
	if (IS_ERR(bd))
		return PTR_ERR(bd);
	ret = sysfs_create_group(&bd->dev.kobj, &bl_extra_group);
	if (ret)
		dev_warn(&pdev->dev, "failed to add color sysfs attrs: %d\n", ret);
	/* Keep what the stock system left on the front light. */
	bd->props.brightness = bl_get(bd);
	return 0;
}

static struct platform_driver bl_driver = {
	.driver = { .name = "max77696-backlight" },
	.probe = bl_probe,
};

#define STATLEDSET(n)	(0x71 + (n))
#define STATFLASH(n)	(0x73 + (n))

struct statled {
	struct led_classdev cdev;
	struct regmap *map;
	int n;
};

static int statled_set(struct led_classdev *cdev, enum led_brightness b)
{
	struct statled *l = container_of(cdev, struct statled, cdev);
	int ret = regmap_write(l->map, STATLEDSET(l->n), 0x80 | (b & 0x7f));

	return ret ? ret : regmap_write(l->map, STATFLASH(l->n), b ? 0xf0 : 0x0f);
}

static struct statled *duet_leds[2];	/* 0 green, 1 amber */
static DEFINE_MUTEX(duet_leds_lock);

/*
 * As stock: amber while charging, green when full, dark without a cable.
 */
static int duet_leds_last = 2;

void duet_max77696_leds_update(bool cable)
{
	unsigned int dtls;
	int n, lit = 2;	/* none */

	guard(mutex)(&duet_leds_lock);
	if (!duet_leds[1])
		return;
	if (cable) {
		if (regmap_read(duet_leds[0]->map, CHG_DTLS_01, &dtls))
			return;
		if ((dtls & 0xf) <= 4)
			lit = (dtls & 0xf) == 4 ? 0 : 1;
	}
	if (lit == duet_leds_last)
		return;
	duet_leds_last = lit;
	for (n = 0; n < 2; n++)
		led_set_brightness(&duet_leds[n]->cdev, n == lit ? 0x1f : 0);
}

static int statled_probe(struct platform_device *pdev)
{
	struct regmap *map = dev_get_regmap(pdev->dev.parent, NULL);
	int n, ret;

	if (!map)
		return -ENODEV;
	for (n = 0; n < 2; n++) {
		struct statled *l = devm_kzalloc(&pdev->dev, sizeof(*l), GFP_KERNEL);

		if (!l)
			return -ENOMEM;
		l->map = map;
		l->n = n;
		l->cdev.name = n ? "max77696:stat2" : "max77696:stat1";
		l->cdev.max_brightness = 127;
		l->cdev.brightness_set_blocking = statled_set;
		ret = devm_led_classdev_register(&pdev->dev, &l->cdev);
		if (ret)
			return ret;
		/*
		 * Started on the charger, KindleOS leaves its light on, and it
		 * would stay on for good, asleep and unplugged too.
		 */
		led_set_brightness(&l->cdev, 0);
		duet_leds[n] = l;
	}
	return 0;
}

static int statled_restore(struct device *dev)
{
	int n;

	guard(mutex)(&duet_leds_lock);
	duet_leds_last = -1;
	for (n = 0; n < 2; n++) {
		if (duet_leds[n])
			led_set_brightness(&duet_leds[n]->cdev, 0);
	}
	return 0;
}

static const struct dev_pm_ops statled_pm_ops = {
	.restore = pm_sleep_ptr(statled_restore),
};

static struct platform_driver statled_driver = {
	.driver = {
		.name = "max77696-leds",
		.pm = pm_sleep_ptr(&statled_pm_ops),
	},
	.probe = statled_probe,
};

static struct platform_driver * const drivers[] = { &onkey_driver, &charger_driver, &bl_driver,
						    &statled_driver };

static int __init cells_init(void)
{
	return platform_register_drivers(drivers, ARRAY_SIZE(drivers));
}
module_init(cells_init);

MODULE_DESCRIPTION("MAX77696 power key, charger status and front light (Kindle Oasis)");
MODULE_LICENSE("GPL v2");
