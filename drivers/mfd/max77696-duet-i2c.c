/*
 * MAX77696 on the Kindle Oasis (Lab126 duet): the functions behind the chip's
 * other I2C addresses, the RTC (0x68) and the USB interface/charger detector
 * (UIC, 0x35).  Their interrupts come through the core's INTTOP registers
 * (max77696-duet-core.c): the RTC is hwirq 3.
 *
 * Licensed under the GPL-2.
 */
#include <linux/bcd.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/rtc.h>
#include <linux/workqueue.h>

static const struct regmap_config map8 = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.cache_type = REGCACHE_NONE,
};

/*
 * RTC (Lab126 rtc-max77696.c, include/max77696_registers.h): RTCINT 0x00,
 * RTCINTM 0x01, RTCCNTL 0x03 (BCD bit 0, 24h bit 1), RTCUPDATE0 0x04 (UDR bit 0:
 * write the buffer to the counters; RBUDR bit 4: refresh the read buffer),
 * time SEC..DOM 0x07..0x0d, alarm 1 enable 0x0e and SEC..DOM 0x0f..0x15.
 * Stock runs it binary and 12-hour (PM bit 6); the day of week is one-hot.
 */
enum { SEC, MIN, HOUR, DOW, MONTH, YEAR, DOM, NREGS };
#define RTCINT		0x00
#define RTCINTM		0x01
#define RTCCNTL		0x03
#define RTCUPDATE0	0x04
#define UDR		BIT(0)
#define RBUDR		BIT(4)
#define RTCTIME		0x07
#define RTCAE1		0x0e
#define RTCALARM1	0x0f
#define RTCA1		BIT(1)
#define PM		BIT(6)

struct mrtc {
	struct regmap *map;
	struct rtc_device *rtc;
	bool bcd, h24;
};

static int mrtc_update(struct mrtc *r, unsigned int bit)
{
	unsigned int v;
	int i, ret = regmap_update_bits(r->map, RTCUPDATE0, bit, bit);

	for (i = 0; !ret && i < 20; i++) {
		usleep_range(1000, 1500);
		ret = regmap_read(r->map, RTCUPDATE0, &v);
		if (!ret && !(v & bit))
			return 0;
	}
	return ret ? ret : -ETIMEDOUT;
}

static int from(struct mrtc *r, u8 v) { return r->bcd ? bcd2bin(v) : v; }
static u8 to(struct mrtc *r, int v) { return r->bcd ? bin2bcd(v) : v; }

static void regs2tm(struct mrtc *r, const u8 *b, struct rtc_time *tm)
{
	tm->tm_sec = from(r, b[SEC] & 0x7f);
	tm->tm_min = from(r, b[MIN] & 0x7f);
	tm->tm_hour = from(r, b[HOUR] & 0x3f);
	if (!r->h24)
		tm->tm_hour = tm->tm_hour % 12 + ((b[HOUR] & PM) ? 12 : 0);
	tm->tm_wday = (b[DOW] & 0x7f) ? __fls(b[DOW] & 0x7f) : 0;
	tm->tm_mon = from(r, b[MONTH] & 0x1f) - 1;
	tm->tm_year = from(r, b[YEAR]) + 100;
	tm->tm_mday = from(r, b[DOM] & 0x3f);
}

static void tm2regs(struct mrtc *r, const struct rtc_time *tm, u8 *b)
{
	int h = tm->tm_hour;

	b[SEC] = to(r, tm->tm_sec);
	b[MIN] = to(r, tm->tm_min);
	if (r->h24)
		b[HOUR] = to(r, h);
	else
		b[HOUR] = to(r, h % 12 ? h % 12 : 12) | (h >= 12 ? PM : 0);
	b[DOW] = BIT(tm->tm_wday);
	b[MONTH] = to(r, tm->tm_mon + 1);
	b[YEAR] = to(r, tm->tm_year - 100);
	b[DOM] = to(r, tm->tm_mday);
}

static int mrtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct mrtc *r = dev_get_drvdata(dev);
	u8 b[NREGS];
	int ret = mrtc_update(r, RBUDR);

	if (!ret)
		ret = regmap_bulk_read(r->map, RTCTIME, b, NREGS);
	if (ret)
		return ret;
	regs2tm(r, b, tm);
	return rtc_valid_tm(tm);
}

static int mrtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct mrtc *r = dev_get_drvdata(dev);
	u8 b[NREGS];
	int ret;

	if (tm->tm_year < 100 || tm->tm_year > 199)
		return -EINVAL;
	tm2regs(r, tm, b);
	ret = regmap_bulk_write(r->map, RTCTIME, b, NREGS);
	return ret ? ret : mrtc_update(r, UDR);
}

static int mrtc_read_alarm(struct device *dev, struct rtc_wkalrm *a)
{
	struct mrtc *r = dev_get_drvdata(dev);
	unsigned int ae, mask;
	u8 b[NREGS];
	int ret = mrtc_update(r, RBUDR);

	if (!ret)
		ret = regmap_bulk_read(r->map, RTCALARM1, b, NREGS);
	if (!ret)
		ret = regmap_read(r->map, RTCAE1, &ae);
	if (!ret)
		ret = regmap_read(r->map, RTCINTM, &mask);
	if (ret)
		return ret;
	regs2tm(r, b, &a->time);
	a->enabled = ae && !(mask & RTCA1);
	return 0;
}

static int mrtc_alarm_irq_enable(struct device *dev, unsigned int on)
{
	struct mrtc *r = dev_get_drvdata(dev);

	return regmap_update_bits(r->map, RTCINTM, RTCA1, on ? 0 : RTCA1);
}

static int mrtc_set_alarm(struct device *dev, struct rtc_wkalrm *a)
{
	struct mrtc *r = dev_get_drvdata(dev);
	u8 b[NREGS];
	int ret;

	tm2regs(r, &a->time, b);
	b[DOW] = 0;		/* stock never matches the day of week */
	ret = regmap_bulk_write(r->map, RTCALARM1, b, NREGS);
	if (!ret)	/* every field but the day of week */
		ret = regmap_write(r->map, RTCAE1, 0x7f & ~BIT(DOW));
	if (!ret)
		ret = mrtc_update(r, UDR);
	if (!ret)
		ret = mrtc_alarm_irq_enable(dev, a->enabled);
	return ret;
}

static const struct rtc_class_ops mrtc_ops = {
	.read_time = mrtc_read_time,
	.set_time = mrtc_set_time,
	.read_alarm = mrtc_read_alarm,
	.set_alarm = mrtc_set_alarm,
	.alarm_irq_enable = mrtc_alarm_irq_enable,
};

static irqreturn_t mrtc_irq(int irq, void *data)
{
	struct mrtc *r = data;
	unsigned int ints = 0;

	regmap_read(r->map, RTCINT, &ints);	/* read clears */
	if (ints & RTCA1)
		rtc_update_irq(r->rtc, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

static int mrtc_probe(struct i2c_client *client)
{
	struct mrtc *r = devm_kzalloc(&client->dev, sizeof(*r), GFP_KERNEL);
	unsigned int cntl, dummy;
	int ret;

	if (!r)
		return -ENOMEM;
	r->map = devm_regmap_init_i2c(client, &map8);
	if (IS_ERR(r->map))
		return PTR_ERR(r->map);
	ret = regmap_read(r->map, RTCCNTL, &cntl);
	if (ret)
		return ret;
	r->bcd = cntl & BIT(0);
	r->h24 = cntl & BIT(1);
	i2c_set_clientdata(client, r);
	/* Mask everything but alarm 1, and only once the alarm is asked for. */
	regmap_write(r->map, RTCINTM, 0x3f);
	regmap_read(r->map, RTCINT, &dummy);
	device_init_wakeup(&client->dev, client->irq > 0);
	r->rtc = devm_rtc_device_register(&client->dev, "max77696-rtc", &mrtc_ops, THIS_MODULE);
	if (IS_ERR(r->rtc))
		return PTR_ERR(r->rtc);
	if (client->irq > 0) {
		ret = devm_request_threaded_irq(&client->dev, client->irq, NULL, mrtc_irq,
						IRQF_ONESHOT, "max77696-rtc", r);
		if (ret)
			dev_warn(&client->dev, "no alarm interrupt: %d\n", ret);
	}
	dev_info(&client->dev, "RTCCNTL 0x%02x (%s, %s)\n", cntl, r->bcd ? "BCD" : "binary",
		 r->h24 ? "24h" : "12h");
	return 0;
}

/* The alarm wakes the system (freeze and mem): mark its PMIC interrupt as a wake source. */
static int __maybe_unused mrtc_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);

	if (client->irq > 0 && device_may_wakeup(dev))
		enable_irq_wake(client->irq);
	return 0;
}

static int __maybe_unused mrtc_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);

	if (client->irq > 0 && device_may_wakeup(dev))
		disable_irq_wake(client->irq);
	return 0;
}

static SIMPLE_DEV_PM_OPS(mrtc_pm, mrtc_suspend, mrtc_resume);

static const struct of_device_id mrtc_of[] = { { .compatible = "maxim,max77696-rtc" }, { } };
static const struct i2c_device_id mrtc_id[] = { { "max77696-rtc", 0 }, { } };

static struct i2c_driver mrtc_driver = {
	.driver = { .name = "max77696-rtc", .of_match_table = mrtc_of, .pm = &mrtc_pm },
	.probe = mrtc_probe,
	.id_table = mrtc_id,
};

/*
 * UIC: the Kindle's USB VBUS does not reach the SoC.  Stock watches the UIC's
 * VBVOLT (STATUS1 0x03 bit 4) and, while it is set, forces the B-session in
 * ANADIG_USB1_VBUS_DETECT (VBUS_OVERRIDE_EN bit 3, BVALID 5, VBUSVALID 7 set;
 * SESSEND 4 cleared), which the controller then sees as a cable
 * (arch/arm/mach-mx6/usb_dr.c arcotg_usb_force_detect).  The PHY supply,
 * LDO2, is kept on by the DT.  Polled once a second.
 */
#define UIC_STATUS1	0x03
#define VBVOLT		BIT(4)
#define ANADIG_VBUS	0x1a0
#define OVERRIDE_ON	(BIT(3) | BIT(5) | BIT(7))
#define SESSEND		BIT(4)

/* Stock turns the ID-pin ADC off in suspend (max77696_uic_suspend). */
#define UIC_INTMASK2		0x06
#define UIC_SYSCTRL2		0x08
#define UIC_ADC_BIT		BIT(0)	/* in both registers */
#define DUET_SLEEP_RAILS_OFF	BIT(5)	/* arch/arm/mach-imx/pm-imx6.c */
extern unsigned int duet_sleep;

extern void duet_max77696_leds_update(bool cable);

struct uic {
	int led_wait;
	unsigned int intmask2, sysctrl2;
	bool adc_cut;
	struct regmap *map, *anatop;
	struct delayed_work work;
	int vbus;
	struct device *dev;
};

static void uic_work(struct work_struct *w)
{
	struct uic *u = container_of(to_delayed_work(w), struct uic, work);
	unsigned int st;

	if (!regmap_read(u->map, UIC_STATUS1, &st) && !!(st & VBVOLT) != u->vbus) {
		u->vbus = !!(st & VBVOLT);
		if (u->vbus) {
			regmap_write(u->anatop, ANADIG_VBUS + 8, SESSEND);
			regmap_write(u->anatop, ANADIG_VBUS + 4, OVERRIDE_ON);
		} else {
			regmap_write(u->anatop, ANADIG_VBUS + 8, BIT(5) | BIT(7));
			regmap_write(u->anatop, ANADIG_VBUS + 4, BIT(3) | SESSEND);
		}
		dev_info(u->dev, "USB cable %s (STATUS1 0x%02x)\n", u->vbus ? "in" : "out", st);
		duet_max77696_leds_update(u->vbus);
		u->led_wait = 2;
	} else if (u->vbus > 0 && --u->led_wait <= 0) {
		duet_max77696_leds_update(true);
		u->led_wait = 15;
	}
	schedule_delayed_work(&u->work, HZ);
}

static int uic_probe(struct i2c_client *client)
{
	struct uic *u = devm_kzalloc(&client->dev, sizeof(*u), GFP_KERNEL);
	unsigned int devid;

	if (!u)
		return -ENOMEM;
	u->dev = &client->dev;
	u->map = devm_regmap_init_i2c(client, &map8);
	if (IS_ERR(u->map))
		return PTR_ERR(u->map);
	u->anatop = syscon_regmap_lookup_by_phandle(client->dev.of_node, "fsl,anatop");
	if (IS_ERR(u->anatop))
		return PTR_ERR(u->anatop);
	if (regmap_read(u->map, 0x00, &devid))
		return -ENODEV;
	u->vbus = -1;
	i2c_set_clientdata(client, u);
	INIT_DELAYED_WORK(&u->work, uic_work);
	schedule_delayed_work(&u->work, 0);
	dev_info(&client->dev, "UIC device id 0x%02x\n", devid);
	return 0;
}

static void uic_remove(struct i2c_client *client)
{
	struct uic *u = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&u->work);
}

static int uic_suspend(struct device *dev)
{
	struct uic *u = i2c_get_clientdata(to_i2c_client(dev));

	if (!(duet_sleep & DUET_SLEEP_RAILS_OFF) ||
	    regmap_read(u->map, UIC_INTMASK2, &u->intmask2) ||
	    regmap_read(u->map, UIC_SYSCTRL2, &u->sysctrl2))
		return 0;
	u->adc_cut = true;
	regmap_write(u->map, UIC_INTMASK2, u->intmask2 & ~UIC_ADC_BIT);
	regmap_write(u->map, UIC_SYSCTRL2, u->sysctrl2 & ~UIC_ADC_BIT);
	return 0;
}

static int uic_resume(struct device *dev)
{
	struct uic *u = i2c_get_clientdata(to_i2c_client(dev));

	if (!u->adc_cut)
		return 0;
	u->adc_cut = false;
	if (regmap_write(u->map, UIC_INTMASK2, u->intmask2) ||
	    regmap_write(u->map, UIC_SYSCTRL2, u->sysctrl2))
		dev_err(dev, "ADC not restored\n");
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(uic_pm, uic_suspend, uic_resume);

static const struct of_device_id uic_of[] = { { .compatible = "maxim,max77696-uic" }, { } };
static const struct i2c_device_id uic_id[] = { { "max77696-uic", 0 }, { } };

static struct i2c_driver uic_driver = {
	.driver = { .name = "max77696-uic", .of_match_table = uic_of, .pm = pm_sleep_ptr(&uic_pm) },
	.probe = uic_probe,
	.remove = uic_remove,
	.id_table = uic_id,
};

static int __init max77696_i2c_init(void)
{
	int ret = i2c_add_driver(&mrtc_driver);

	return ret ? ret : i2c_add_driver(&uic_driver);
}
module_init(max77696_i2c_init);

MODULE_DESCRIPTION("MAX77696 RTC and USB detector (Kindle Oasis)");
MODULE_LICENSE("GPL v2");
