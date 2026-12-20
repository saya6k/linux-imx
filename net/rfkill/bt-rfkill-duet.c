/*
 * Broadcom BCM4343W Bluetooth rfkill power control on the Kindle Oasis (duet).
 * Exposes /sys/class/rfkill/rfkill0/state (type "bluetooth") for Android's
 * Broadcom libbt-vendor HAL.
 *
 * Licensed under the GPL-2.
 */
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rfkill.h>

struct duet_bt_rfkill {
	struct gpio_desc *reset;	/* BT_REG_ON (active high) */
	struct gpio_desc *wake;		/* BT_DEV_WAKE (active low) */
	struct rfkill *rfkill;
};

static int duet_bt_set_block(void *data, bool blocked)
{
	struct duet_bt_rfkill *bt = data;

	if (blocked) {
		gpiod_set_value_cansleep(bt->reset, 0);
		if (bt->wake)
			gpiod_set_value_cansleep(bt->wake, 0);
	} else {
		if (bt->wake)
			gpiod_set_value_cansleep(bt->wake, 1);
		gpiod_set_value_cansleep(bt->reset, 1);
	}
	return 0;
}

static const struct rfkill_ops duet_bt_rfkill_ops = {
	.set_block = duet_bt_set_block,
};

static int duet_bt_probe(struct platform_device *pdev)
{
	struct duet_bt_rfkill *bt = devm_kzalloc(&pdev->dev, sizeof(*bt), GFP_KERNEL);
	int ret;

	if (!bt)
		return -ENOMEM;
	bt->reset = devm_gpiod_get(&pdev->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(bt->reset))
		return PTR_ERR(bt->reset);
	bt->wake = devm_gpiod_get_optional(&pdev->dev, "wake", GPIOD_OUT_LOW);
	if (IS_ERR(bt->wake))
		return PTR_ERR(bt->wake);

	bt->rfkill = rfkill_alloc("duet-bt", &pdev->dev, RFKILL_TYPE_BLUETOOTH,
				  &duet_bt_rfkill_ops, bt);
	if (!bt->rfkill)
		return -ENOMEM;
	rfkill_init_sw_state(bt->rfkill, true);
	ret = rfkill_register(bt->rfkill);
	if (ret) {
		rfkill_destroy(bt->rfkill);
		return ret;
	}
	platform_set_drvdata(pdev, bt);
	dev_info(&pdev->dev, "Bluetooth rfkill registered\n");
	return 0;
}

static void duet_bt_remove(struct platform_device *pdev)
{
	struct duet_bt_rfkill *bt = platform_get_drvdata(pdev);

	rfkill_unregister(bt->rfkill);
	rfkill_destroy(bt->rfkill);
}

static const struct of_device_id duet_bt_of_match[] = {
	{ .compatible = "amazon,duet-bt-rfkill" },
	{ },
};
MODULE_DEVICE_TABLE(of, duet_bt_of_match);

static struct platform_driver duet_bt_driver = {
	.probe = duet_bt_probe,
	.remove = duet_bt_remove,
	.driver = {
		.name = "duet-bt-rfkill",
		.of_match_table = duet_bt_of_match,
	},
};
module_platform_driver(duet_bt_driver);

MODULE_DESCRIPTION("Kindle Oasis (duet) Bluetooth rfkill");
MODULE_LICENSE("GPL v2");
