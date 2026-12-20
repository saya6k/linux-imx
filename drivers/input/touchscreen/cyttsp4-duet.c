// SPDX-License-Identifier: GPL-2.0
/*
 * Kindle Oasis 1 (duet): the Cypress Gen4 touch controller at 0x24 on the
 * SoC's I2C2. The mainline cyttsp4 driver takes platform data only, so this
 * gives it what the stock board file gives Lab126's driver
 * (arch/arm/mach-mx6/mx6_cyttsp4.c in the 3.0.35 source): INTB on GPIO4_3,
 * XRES on GPIO4_5, the same reset timing, wake-up by pulling INTB low for
 * 2 ms. The controller reports panel pixels (0..1071 x 0..1447, measured
 * on the device), not the stock board's 758x1024. Both pads are already GPIOs
 * as the stock kernel muxed them (pinctrl_touch in the probe DTS).
 */
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/platform_data/cyttsp4.h>

#define DUET_TOUCH_INTB	(3 * 32 + 3)	/* GPIO4_3, pad KEY_ROW5 */
#define DUET_TOUCH_RST	(3 * 32 + 5)	/* GPIO4_5, pad KEY_ROW6 */
#define CY_IGNORE_VALUE	0xFFFF

static int duet_touch_xres(struct cyttsp4_core_platform_data *pdata,
			   struct device *dev)
{
	gpio_set_value(pdata->rst_gpio, 1);
	msleep(20);
	gpio_set_value(pdata->rst_gpio, 0);
	msleep(40);
	gpio_set_value(pdata->rst_gpio, 1);
	msleep(20);
	return 0;
}

static int duet_touch_init(struct cyttsp4_core_platform_data *pdata, int on,
			   struct device *dev)
{
	int rc;

	if (!on) {
		gpio_free(pdata->rst_gpio);
		gpio_free(pdata->irq_gpio);
		return 0;
	}
	rc = gpio_request_one(pdata->rst_gpio, GPIOF_OUT_INIT_HIGH, "touch_rst");
	if (rc)
		return rc;
	rc = gpio_request_one(pdata->irq_gpio, GPIOF_IN, "touch_intb");
	if (rc)
		gpio_free(pdata->rst_gpio);
	return rc;
}

/* Stock does nothing to put it to sleep; the driver's own command does that. */
static int duet_touch_power(struct cyttsp4_core_platform_data *pdata, int on,
			    struct device *dev, atomic_t *ignore_irq)
{
	int rc;

	if (!on)
		return 0;
	if (ignore_irq)
		atomic_set(ignore_irq, 1);
	rc = gpio_direction_output(pdata->irq_gpio, 0);
	if (!rc) {
		mdelay(2);
		rc = gpio_direction_input(pdata->irq_gpio);
	}
	if (ignore_irq)
		atomic_set(ignore_irq, 0);
	msleep(10);
	return rc;
}

static int duet_touch_irq_stat(struct cyttsp4_core_platform_data *pdata,
			       struct device *dev)
{
	return gpio_get_value(pdata->irq_gpio);
}

static struct cyttsp4_core_platform_data duet_touch_core = {
	.irq_gpio	= DUET_TOUCH_INTB,
	.rst_gpio	= DUET_TOUCH_RST,
	.xres		= duet_touch_xres,
	.init		= duet_touch_init,
	.power		= duet_touch_power,
	.irq_stat	= duet_touch_irq_stat,
};

/* X, Y, P, W, ID, MAJ, MIN, OR: signal, min, max, fuzz, flat */
static const u16 duet_touch_abs[] = {
	ABS_MT_POSITION_X, 0, 1071, 0, 0,
	ABS_MT_POSITION_Y, 0, 1447, 0, 0,
	CY_IGNORE_VALUE, 0, 255, 0, 0,
	CY_IGNORE_VALUE, 0, 255, 0, 0,
	ABS_MT_TRACKING_ID, 0, 15, 0, 0,
	CY_IGNORE_VALUE, 0, 255, 0, 0,
	CY_IGNORE_VALUE, 0, 255, 0, 0,
	CY_IGNORE_VALUE, (u16)-128, 127, 0, 0,
};

static struct touch_framework duet_touch_framework = {
	.abs	= duet_touch_abs,
	.size	= ARRAY_SIZE(duet_touch_abs),
};

static struct cyttsp4_mt_platform_data duet_touch_mt = {
	.frmwrk		= &duet_touch_framework,
	/*
	 * CY_FLAG_INV_Y (cyttsp4_core.h): held upright, raw X runs left to right
	 * but raw Y runs bottom to top (taps at the four corners on the device).
	 */
	.flags		= 0x20,
	.inp_dev_name	= CYTTSP4_MT_NAME,
};

static struct cyttsp4_platform_data duet_touch_pdata = {
	.core_pdata	= &duet_touch_core,
	.mt_pdata	= &duet_touch_mt,
};

static int __init duet_touch_register(void)
{
	struct i2c_board_info info = {
		I2C_BOARD_INFO(CYTTSP4_I2C_NAME, 0x24),
		.platform_data = &duet_touch_pdata,
	};
	struct device_node *np;
	struct i2c_adapter *adap;
	struct i2c_client *client;

	if (!of_machine_is_compatible("amazon,duet"))
		return 0;
	np = of_find_node_by_path("i2c1");	/* alias of the SoC's I2C2 */
	adap = np ? of_find_i2c_adapter_by_node(np) : NULL;
	of_node_put(np);
	if (!adap) {
		pr_err("duet touch: no I2C2 adapter\n");
		return -ENODEV;
	}
	client = i2c_new_client_device(adap, &info);
	put_device(&adap->dev);
	return IS_ERR(client) ? PTR_ERR(client) : 0;
}
late_initcall(duet_touch_register);
