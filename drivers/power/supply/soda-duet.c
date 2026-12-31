/*
 * Kindle Oasis (Lab126 duet) battery cover ("soda") driver for Linux 4.9.
 *
 * The cover connects over pogo pins using a bit-banged I2C bus whose SDA line
 * (EPDC_PWRCTRL1, GPIO2_8) is shared with the dock/undock interrupt and a
 * dedicated pull-up line (EPDC_PWRWAKEUP, GPIO2_14). Inside the cover are:
 *   - TI SN27741 fuel gauge at 7-bit I2C address 0x55
 *   - SMB1358 charger at 7-bit I2C address 0x1b
 *
 * External USB power presence is sensed on CHG_DET_L (SD1_CLK, GPIO5_15,
 * active low). When the cover is attached without external USB power, the
 * cover charges the main cell, so the PMIC's CHGINA reads present even though
 * the combined system is discharging. We export duet_soda_is_docked() and
 * duet_soda_usb_connected() so max77696-charger reports ONLINE=0 unless real
 * USB power is connected, and expose /sys/class/power_supply/soda_fg plus
 * soda_dock_sts / soda_usb_charger_conn for Android's health HAL.
 *
 * Licensed under the GPL-2.
 */
#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/i2c-algo-bit.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#define SODA_CHG_ADDR		0x1b
#define SODA_FG_ADDR		0x55

/* SN27741 fuel gauge registers (little-endian 16-bit) */
#define FG_REG_TEMP		0x06	/* 0.1 K */
#define FG_REG_VOLT		0x08	/* mV */
#define FG_REG_NAC		0x0c	/* Nominal available capacity (mAh) */
#define FG_REG_FCC		0x12	/* Full charge capacity (mAh) */
#define FG_REG_AVGCURRENT	0x14	/* signed mA */
#define FG_REG_CYCCNT		0x2a	/* cycles */
#define FG_REG_SOC		0x2c	/* % (0..100) */

/* SMB1358 charger registers */
#define CHG_REG_CFG_17		0x17
#define CHG_REG_CFG_1C		0x1c
#define CHG_REG_CFG_1E		0x1e
#define CHG_REG_CMD_40		0x40
#define CHG_REG_CMD_42		0x42
#define CHG_REG_CMD_4A		0x4a
#define CHG_CMD_40_VOLATILE	BIT(6)
#define CHG_CMD_42_ENABLE	BIT(1)
#define CHG_CMD_4A_DONE		BIT(5)

/* Safe cover charging temperature range (deg C) */
#define SODA_TEMP_MIN_C		0
#define SODA_TEMP_MAX_C		60
#define SODA_FULL_SOC		95

/* i.MX6SL IOMUXC pad control offsets for EPDC_PWRCTRL1 (SDA) and EPDC_PWRWAKEUP (PU) */
#define IMX6SL_IOMUXC_BASE	0x020e0000
#define IMX6SL_IOMUXC_SIZE	0x1000
#define PAD_OFF_SDA		0x3ec
#define PAD_OFF_PU		0x3d8

#define SODA_POLL_MS		15000
#define SODA_DOCK_DEB_MS	100

struct duet_soda {
	struct device *dev;
	void __iomem *iomuxc;
	struct mutex lock;

	int scl_gpio;
	int sda_gpio;
	int sda_pu_gpio;
	int ext_chg_gpio;
	int vbus_en_gpio;
	int otg_sw_gpio;

	int dock_irq;
	int ext_chg_irq;
	bool dock_irq_active;
	bool sda_data_mode;
	bool vbus_on;
	int boost_on;	/* -1: as KindleOS left it */

	struct i2c_adapter adap;
	struct i2c_algo_bit_data bit_data;

	struct power_supply *fg_psy;
	struct power_supply *chg_psy;

	struct delayed_work poll_work;
	struct delayed_work vbus_work;

	bool fg_valid;
	int volt_mv;
	int curr_ma;
	int temp_c;
	int soc;
	int nac_mah;
	int fcc_mah;
	int cycles;
};

static atomic_t g_soda_docked = ATOMIC_INIT(0);
static atomic_t g_soda_usb_conn = ATOMIC_INIT(0);

bool duet_soda_is_docked(void)
{
	return atomic_read(&g_soda_docked) != 0;
}
EXPORT_SYMBOL_GPL(duet_soda_is_docked);

bool duet_soda_usb_connected(void)
{
	return atomic_read(&g_soda_usb_conn) != 0;
}
EXPORT_SYMBOL_GPL(duet_soda_usb_connected);

/* Stock open-drain helper: 1 drives high, 0 floats as input. */
static void soda_gpio_od(int gpio, bool high)
{
	if (!gpio_is_valid(gpio))
		return;
	if (high)
		gpio_direction_output(gpio, 1);
	else
		gpio_direction_input(gpio);
}

static bool soda_dock_pin_low(struct duet_soda *s)
{
	return !gpio_get_value(s->sda_gpio);
}

static bool soda_usb_pin_low(struct duet_soda *s)
{
	return !gpio_get_value(s->ext_chg_gpio);
}

static void soda_setsda(void *data, int state)
{
	struct duet_soda *s = data;

	gpio_direction_output(s->sda_gpio, state ? 1 : 0);
}

static void soda_setscl(void *data, int state)
{
	struct duet_soda *s = data;

	gpio_direction_output(s->scl_gpio, state ? 1 : 0);
}

static int soda_getsda(void *data)
{
	struct duet_soda *s = data;

	gpio_direction_input(s->sda_gpio);
	return gpio_get_value(s->sda_gpio);
}

static int soda_getscl(void *data)
{
	struct duet_soda *s = data;

	gpio_direction_input(s->scl_gpio);
	return gpio_get_value(s->scl_gpio);
}

static int soda_i2c_read(struct duet_soda *s, u8 addr, u8 reg, u8 *buf, u16 len)
{
	struct i2c_msg msgs[2] = {
		{ .addr = addr, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};
	int ret = i2c_transfer(&s->adap, msgs, 2);

	return ret == 2 ? 0 : (ret < 0 ? ret : -EIO);
}

static int soda_i2c_write_byte(struct duet_soda *s, u8 addr, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = { .addr = addr, .flags = 0, .len = 2, .buf = buf };
	int ret = i2c_transfer(&s->adap, &msg, 1);

	return ret == 1 ? 0 : (ret < 0 ? ret : -EIO);
}

static int soda_fg_read_u16(struct duet_soda *s, u8 reg, u16 *out)
{
	u8 buf[2];
	int ret = soda_i2c_read(s, SODA_FG_ADDR, reg, buf, 2);

	if (ret)
		return ret;
	*out = buf[0] | ((u16)buf[1] << 8);
	return 0;
}

static void soda_config_sda_pad(struct duet_soda *s, bool data_mode)
{
	if (data_mode) {
		writel(0x00400048, s->iomuxc + PAD_OFF_SDA);
		writel(0x00400848, s->iomuxc + PAD_OFF_PU);
		gpio_direction_output(s->sda_pu_gpio, 1);
		usleep_range(1000, 1500);
		gpio_direction_output(s->sda_gpio, 1);
		usleep_range(1000, 1500);
	} else {
		writel(0x00400848, s->iomuxc + PAD_OFF_SDA);
		writel(0x0041b040, s->iomuxc + PAD_OFF_PU);
		gpio_direction_input(s->sda_pu_gpio);
		usleep_range(1000, 1500);
		gpio_direction_input(s->sda_gpio);
		usleep_range(1000, 1500);
	}
}

static irqreturn_t soda_dock_irq_fn(int irq, void *data);

static void soda_enter_data_mode(struct duet_soda *s)
{
	if (s->sda_data_mode)
		return;
	if (s->dock_irq_active) {
		disable_irq(s->dock_irq);
		s->dock_irq_active = false;
	}
	soda_config_sda_pad(s, true);
	s->sda_data_mode = true;
}

static void soda_enter_intr_mode(struct duet_soda *s)
{
	bool docked;

	if (!s->sda_data_mode && s->dock_irq_active)
		return;
	soda_config_sda_pad(s, false);
	s->sda_data_mode = false;
	docked = soda_dock_pin_low(s);
	irq_set_irq_type(s->dock_irq, docked ? IRQF_TRIGGER_HIGH : IRQF_TRIGGER_LOW);
	if (!s->dock_irq_active) {
		enable_irq(s->dock_irq);
		s->dock_irq_active = true;
	}
}

static void soda_set_vbus(struct duet_soda *s, bool enable)
{
	if (s->vbus_on == enable)
		return;
	soda_gpio_od(s->vbus_en_gpio, enable);
	s->vbus_on = enable;
	if (s->chg_psy)
		power_supply_changed(s->chg_psy);
}

extern void duet_max77696_ensure_charging(void);
extern int duet_max77696_cover_boost(bool on);

/*
 * On a worn cell the gauge can read near 100 % until just before it is empty, so a low voltage
 * counts as low whatever the gauge says. An unreadable gauge counts as low too.
 */
static bool soda_main_below(int soc, int mv)
{
	struct power_supply *main_psy;
	union power_supply_propval val;
	bool below;

	main_psy = power_supply_get_by_name("max170xx_battery");
	if (!main_psy)
		return true;
	below = power_supply_get_property(main_psy, POWER_SUPPLY_PROP_CAPACITY, &val) ||
		val.intval < soc ||
		power_supply_get_property(main_psy, POWER_SUPPLY_PROP_VOLTAGE_AVG, &val) ||
		val.intval < mv * 1000;
	power_supply_put(main_psy);
	return below;
}

static void soda_set_boost(struct duet_soda *s, bool enable)
{
	if (s->boost_on == enable)
		return;
	if (duet_max77696_cover_boost(enable))
		return;
	s->boost_on = enable;
	dev_info(s->dev, "cover->internal boost %s (cover=%d%%)\n",
		 enable ? "ON" : "OFF", s->soc);
}

static void soda_update_charger_hw(struct duet_soda *s)
{
	bool docked = atomic_read(&g_soda_docked) != 0;
	bool usb = atomic_read(&g_soda_usb_conn) != 0;
	bool temp_ok = s->fg_valid &&
		       s->temp_c >= SODA_TEMP_MIN_C &&
		       s->temp_c <= SODA_TEMP_MAX_C;
	bool want_chg = docked && usb && temp_ok;
	bool want_boost = false;
	u8 val;

	if (docked && !usb && temp_ok) {
		if (s->boost_on > 0)
			want_boost = s->soc > 3 && soda_main_below(95, 4100);
		else
			want_boost = s->soc > 5 && soda_main_below(85, 3950);
	}

	soda_set_boost(s, want_boost);
	soda_set_vbus(s, want_chg);
	if (want_chg || want_boost || usb)
		duet_max77696_ensure_charging();
	if (!docked)
		return;
	if (soda_i2c_read(s, SODA_CHG_ADDR, CHG_REG_CMD_40, &val, 1) == 0) {
		val |= CHG_CMD_40_VOLATILE;
		soda_i2c_write_byte(s, SODA_CHG_ADDR, CHG_REG_CMD_40, val);
	}
	if (soda_i2c_read(s, SODA_CHG_ADDR, CHG_REG_CMD_42, &val, 1) == 0) {
		if (want_chg)
			val |= CHG_CMD_42_ENABLE;
		else
			val &= ~CHG_CMD_42_ENABLE;
		soda_i2c_write_byte(s, SODA_CHG_ADDR, CHG_REG_CMD_42, val);
	}
}

static void soda_clear_fg(struct duet_soda *s)
{
	s->fg_valid = false;
	s->volt_mv = -1;
	s->curr_ma = 0;
	s->temp_c = 25;
	s->soc = -1;
	s->nac_mah = -1;
	s->fcc_mah = -1;
	s->cycles = -1;
}

static bool soda_poll_fg_locked(struct duet_soda *s)
{
	u16 volt, temp, soc, nac, fcc, curr, cyc;

	if (soda_fg_read_u16(s, FG_REG_VOLT, &volt) ||
	    soda_fg_read_u16(s, FG_REG_SOC, &soc) ||
	    soda_fg_read_u16(s, FG_REG_NAC, &nac) ||
	    soda_fg_read_u16(s, FG_REG_FCC, &fcc)) {
		return false;
	}
	if (fcc == 0 || soc > 100 || volt < 2000 || volt > 5000)
		return false;

	s->volt_mv = volt;
	s->soc = soc;
	s->nac_mah = nac;
	s->fcc_mah = fcc;
	if (soda_fg_read_u16(s, FG_REG_AVGCURRENT, &curr) == 0)
		s->curr_ma = (s16)curr;
	if (soda_fg_read_u16(s, FG_REG_TEMP, &temp) == 0)
		s->temp_c = ((int)temp / 10) - 273;
	if (soda_fg_read_u16(s, FG_REG_CYCCNT, &cyc) == 0)
		s->cycles = cyc;
	s->fg_valid = true;
	return true;
}

static void soda_poll_work_fn(struct work_struct *work)
{
	struct duet_soda *s = container_of(work, struct duet_soda, poll_work.work);
	bool ok;

	mutex_lock(&s->lock);
	if (!atomic_read(&g_soda_docked)) {
		soda_set_vbus(s, false);
		soda_clear_fg(s);
		soda_enter_intr_mode(s);
		mutex_unlock(&s->lock);
		return;
	}

	soda_enter_data_mode(s);
	ok = soda_poll_fg_locked(s);
	if (!ok) {
		/* Re-check if cover was removed while polling. */
		soda_enter_intr_mode(s);
		if (!soda_dock_pin_low(s)) {
			atomic_set(&g_soda_docked, 0);
			soda_set_vbus(s, false);
			soda_clear_fg(s);
			dev_info(s->dev, "cover undocked (poll)\n");
		}
	} else {
		soda_update_charger_hw(s);
		soda_enter_intr_mode(s);
	}
	mutex_unlock(&s->lock);

	if (s->fg_psy)
		power_supply_changed(s->fg_psy);
	if (atomic_read(&g_soda_docked))
		schedule_delayed_work(&s->poll_work, msecs_to_jiffies(SODA_POLL_MS));
}

static void soda_vbus_work_fn(struct work_struct *work)
{
	struct duet_soda *s = container_of(work, struct duet_soda, vbus_work.work);

	mutex_lock(&s->lock);
	if (atomic_read(&g_soda_docked)) {
		soda_enter_data_mode(s);
		if (!s->fg_valid)
			soda_poll_fg_locked(s);
		soda_update_charger_hw(s);
		soda_enter_intr_mode(s);
	} else {
		soda_set_vbus(s, false);
	}
	mutex_unlock(&s->lock);

	if (s->chg_psy)
		power_supply_changed(s->chg_psy);
	if (s->fg_psy)
		power_supply_changed(s->fg_psy);
}

static irqreturn_t soda_dock_irq_fn(int irq, void *data)
{
	struct duet_soda *s = data;
	bool docked;

	msleep(SODA_DOCK_DEB_MS);
	mutex_lock(&s->lock);
	if (s->sda_data_mode) {
		mutex_unlock(&s->lock);
		return IRQ_HANDLED;
	}
	docked = soda_dock_pin_low(s);
	if (docked != (atomic_read(&g_soda_docked) != 0)) {
		atomic_set(&g_soda_docked, docked ? 1 : 0);
		irq_set_irq_type(s->dock_irq, docked ? IRQF_TRIGGER_HIGH : IRQF_TRIGGER_LOW);
		dev_info(s->dev, "cover %s\n", docked ? "docked" : "undocked");
		if (!docked) {
			soda_set_vbus(s, false);
			soda_clear_fg(s);
		}
	}
	mutex_unlock(&s->lock);

	if (docked)
		mod_delayed_work(system_wq, &s->poll_work, msecs_to_jiffies(100));
	else if (s->fg_psy)
		power_supply_changed(s->fg_psy);
	mod_delayed_work(system_wq, &s->vbus_work, msecs_to_jiffies(200));
	return IRQ_HANDLED;
}

static irqreturn_t soda_usb_irq_fn(int irq, void *data)
{
	struct duet_soda *s = data;
	bool conn;

	msleep(SODA_DOCK_DEB_MS);
	conn = soda_usb_pin_low(s);
	if (conn != (atomic_read(&g_soda_usb_conn) != 0)) {
		atomic_set(&g_soda_usb_conn, conn ? 1 : 0);
		dev_info(s->dev, "external USB %s\n", conn ? "connected" : "disconnected");
		mod_delayed_work(system_wq, &s->vbus_work, msecs_to_jiffies(200));
	}
	return IRQ_HANDLED;
}

static enum power_supply_property soda_fg_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
};

static int soda_fg_get_prop(struct power_supply *psy,
			    enum power_supply_property psp,
			    union power_supply_propval *val)
{
	struct duet_soda *s = power_supply_get_drvdata(psy);
	bool docked = atomic_read(&g_soda_docked) != 0;

	if (psp == POWER_SUPPLY_PROP_PRESENT) {
		val->intval = docked && s->fg_valid ? 1 : 0;
		return 0;
	}
	if (!docked || !s->fg_valid) {
		switch (psp) {
		case POWER_SUPPLY_PROP_CAPACITY:
		case POWER_SUPPLY_PROP_CHARGE_NOW:
		case POWER_SUPPLY_PROP_CHARGE_FULL:
		case POWER_SUPPLY_PROP_CYCLE_COUNT:
			val->intval = -1;
			return 0;
		case POWER_SUPPLY_PROP_STATUS:
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
			return 0;
		default:
			return -ENODEV;
		}
	}

	switch (psp) {
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = s->soc;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		val->intval = s->nac_mah;	/* mAh, matches health HAL contract */
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = s->fcc_mah;	/* mAh */
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = s->volt_mv * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		val->intval = s->curr_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = s->temp_c * 10;
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = s->cycles;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		if (s->soc >= SODA_FULL_SOC && atomic_read(&g_soda_usb_conn))
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (atomic_read(&g_soda_usb_conn) && s->vbus_on)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct power_supply_desc soda_fg_desc = {
	.name = "soda_fg",
	.type = POWER_SUPPLY_TYPE_UNKNOWN,
	.properties = soda_fg_props,
	.num_properties = ARRAY_SIZE(soda_fg_props),
	.get_property = soda_fg_get_prop,
};

static enum power_supply_property soda_chg_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
};

static int soda_chg_get_prop(struct power_supply *psy,
			     enum power_supply_property psp,
			     union power_supply_propval *val)
{
	struct duet_soda *s = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = atomic_read(&g_soda_usb_conn);
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = atomic_read(&g_soda_usb_conn) && s->vbus_on ? 1 : 0;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct power_supply_desc soda_chg_desc = {
	.name = "soda_chg",
	.type = POWER_SUPPLY_TYPE_UNKNOWN,
	.properties = soda_chg_props,
	.num_properties = ARRAY_SIZE(soda_chg_props),
	.get_property = soda_chg_get_prop,
};

static ssize_t soda_dock_sts_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n", atomic_read(&g_soda_docked));
}
static DEVICE_ATTR_RO(soda_dock_sts);

static ssize_t soda_usb_charger_conn_show(struct device *dev,
					  struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n", atomic_read(&g_soda_usb_conn));
}
static DEVICE_ATTR_RO(soda_usb_charger_conn);

static struct attribute *soda_attrs[] = {
	&dev_attr_soda_dock_sts.attr,
	&dev_attr_soda_usb_charger_conn.attr,
	NULL,
};
static const struct attribute_group soda_group = {
	.attrs = soda_attrs,
};

static int duet_soda_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct duet_soda *s;
	struct power_supply_config psy_cfg = {};
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	mutex_init(&s->lock);
	soda_clear_fg(s);
	platform_set_drvdata(pdev, s);

	s->scl_gpio = of_get_named_gpio(np, "scl-gpios", 0);
	s->sda_gpio = of_get_named_gpio(np, "sda-gpios", 0);
	s->sda_pu_gpio = of_get_named_gpio(np, "sda-pu-gpios", 0);
	s->boost_on = -1;
	s->ext_chg_gpio = of_get_named_gpio(np, "ext-chg-gpios", 0);
	s->vbus_en_gpio = of_get_named_gpio(np, "vbus-en-gpios", 0);
	s->otg_sw_gpio = of_get_named_gpio(np, "otg-sw-gpios", 0);

	if (!gpio_is_valid(s->scl_gpio) || !gpio_is_valid(s->sda_gpio) ||
	    !gpio_is_valid(s->sda_pu_gpio) || !gpio_is_valid(s->ext_chg_gpio) ||
	    !gpio_is_valid(s->vbus_en_gpio)) {
		dev_err(dev, "missing required soda GPIOs in DT\n");
		return -EINVAL;
	}

	s->iomuxc = devm_ioremap(dev, IMX6SL_IOMUXC_BASE, IMX6SL_IOMUXC_SIZE);
	if (!s->iomuxc)
		return -ENOMEM;

	ret = devm_gpio_request_one(dev, s->scl_gpio, GPIOF_OUT_INIT_HIGH, "soda_scl");
	if (ret) return ret;
	ret = devm_gpio_request_one(dev, s->sda_gpio, GPIOF_IN, "soda_sda");
	if (ret) return ret;
	ret = devm_gpio_request_one(dev, s->sda_pu_gpio, GPIOF_IN, "soda_sda_pu");
	if (ret) return ret;
	ret = devm_gpio_request_one(dev, s->ext_chg_gpio, GPIOF_IN, "soda_ext_chg");
	if (ret) return ret;
	ret = devm_gpio_request_one(dev, s->vbus_en_gpio, GPIOF_IN, "soda_vbus_en");
	if (ret) return ret;
	if (gpio_is_valid(s->otg_sw_gpio))
		devm_gpio_request_one(dev, s->otg_sw_gpio, GPIOF_IN, "soda_otg_sw");

	s->bit_data.data = s;
	s->bit_data.setsda = soda_setsda;
	s->bit_data.setscl = soda_setscl;
	s->bit_data.getsda = soda_getsda;
	s->bit_data.getscl = soda_getscl;
	s->bit_data.udelay = 10;
	s->bit_data.timeout = msecs_to_jiffies(100);

	s->adap.owner = THIS_MODULE;
	s->adap.class = I2C_CLASS_HWMON;
	s->adap.algo_data = &s->bit_data;
	s->adap.dev.parent = dev;
	strscpy(s->adap.name, "duet-soda-i2c", sizeof(s->adap.name));
	ret = i2c_bit_add_bus(&s->adap);
	if (ret) {
		dev_err(dev, "i2c_bit_add_bus failed: %d\n", ret);
		return ret;
	}

	INIT_DELAYED_WORK(&s->poll_work, soda_poll_work_fn);
	INIT_DELAYED_WORK(&s->vbus_work, soda_vbus_work_fn);

	psy_cfg.drv_data = s;
	s->fg_psy = devm_power_supply_register(dev, &soda_fg_desc, &psy_cfg);
	if (IS_ERR(s->fg_psy)) {
		i2c_del_adapter(&s->adap);
		return PTR_ERR(s->fg_psy);
	}
	s->chg_psy = devm_power_supply_register(dev, &soda_chg_desc, &psy_cfg);
	if (IS_ERR(s->chg_psy)) {
		i2c_del_adapter(&s->adap);
		return PTR_ERR(s->chg_psy);
	}

	s->ext_chg_irq = gpio_to_irq(s->ext_chg_gpio);
	ret = devm_request_threaded_irq(dev, s->ext_chg_irq, NULL, soda_usb_irq_fn,
					IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"soda_ext_chg", s);
	if (ret)
		dev_warn(dev, "ext_chg irq %d failed: %d\n", s->ext_chg_irq, ret);

	/* Put SDA in dock-detect mode first to sample initial dock state. */
	soda_config_sda_pad(s, false);
	s->sda_data_mode = false;
	atomic_set(&g_soda_usb_conn, soda_usb_pin_low(s) ? 1 : 0);
	atomic_set(&g_soda_docked, soda_dock_pin_low(s) ? 1 : 0);

	s->dock_irq = gpio_to_irq(s->sda_gpio);
	ret = devm_request_threaded_irq(dev, s->dock_irq, NULL, soda_dock_irq_fn,
					(atomic_read(&g_soda_docked) ? IRQF_TRIGGER_HIGH : IRQF_TRIGGER_LOW) |
					IRQF_ONESHOT,
					"soda_dock", s);
	if (ret) {
		dev_warn(dev, "dock irq %d failed: %d\n", s->dock_irq, ret);
	} else {
		s->dock_irq_active = true;
	}

	if (sysfs_create_group(&dev->kobj, &soda_group))
		dev_warn(dev, "failed to create soda sysfs group\n");

	dev_info(dev, "initialized (docked=%d usb=%d)\n",
		 atomic_read(&g_soda_docked), atomic_read(&g_soda_usb_conn));
	if (atomic_read(&g_soda_docked))
		schedule_delayed_work(&s->poll_work, msecs_to_jiffies(250));
	return 0;
}

static void duet_soda_remove(struct platform_device *pdev)
{
	struct duet_soda *s = platform_get_drvdata(pdev);

	sysfs_remove_group(&pdev->dev.kobj, &soda_group);
	cancel_delayed_work_sync(&s->poll_work);
	cancel_delayed_work_sync(&s->vbus_work);
	soda_set_vbus(s, false);
	i2c_del_adapter(&s->adap);
}

static const struct of_device_id duet_soda_of_match[] = {
	{ .compatible = "amazon,duet-soda" },
	{ }
};
MODULE_DEVICE_TABLE(of, duet_soda_of_match);

/*
 * Keep cover-to-body charging consistent across sleep: start only when the main
 * cell actually needs charging (same thresholds as awake), and turn boost off
 * once full so brief alarm wakeups do not leave the 5 V boost running all night.
 */
static int duet_soda_suspend(struct device *dev)
{
	struct duet_soda *s = dev_get_drvdata(dev);
	bool want_boost = false;

	mutex_lock(&s->lock);
	if (duet_soda_is_docked() && !duet_soda_usb_connected() && s->fg_valid &&
	    s->temp_c >= SODA_TEMP_MIN_C && s->temp_c <= SODA_TEMP_MAX_C) {
		if (s->boost_on > 0)
			want_boost = s->soc > 3 && soda_main_below(95, 4100);
		else
			want_boost = s->soc > 5 && soda_main_below(85, 3950);
	}
	soda_set_boost(s, want_boost);
	if (want_boost)
		duet_max77696_ensure_charging();
	mutex_unlock(&s->lock);
	return 0;
}
static int duet_soda_freeze(struct device *dev)
{
	struct duet_soda *s = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&s->poll_work);
	cancel_delayed_work_sync(&s->vbus_work);
	return 0;
}

static int duet_soda_poweroff(struct device *dev)
{
	struct duet_soda *s = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&s->poll_work);
	cancel_delayed_work_sync(&s->vbus_work);
	mutex_lock(&s->lock);
	soda_set_boost(s, false);
	soda_set_vbus(s, false);
	mutex_unlock(&s->lock);
	return 0;
}

static int duet_soda_restore(struct device *dev)
{
	struct duet_soda *s = dev_get_drvdata(dev);

	mutex_lock(&s->lock);
	/* Hardware state may have been reset by KindleOS or poweroff. */
	s->boost_on = -1;
	s->vbus_on = false;
	soda_config_sda_pad(s, false);
	s->sda_data_mode = false;
	atomic_set(&g_soda_usb_conn, soda_usb_pin_low(s) ? 1 : 0);
	atomic_set(&g_soda_docked, soda_dock_pin_low(s) ? 1 : 0);
	mutex_unlock(&s->lock);
	schedule_delayed_work(&s->poll_work, msecs_to_jiffies(250));
	return 0;
}

static const struct dev_pm_ops duet_soda_pm_ops = {
	.suspend = pm_sleep_ptr(duet_soda_suspend),
	.freeze = pm_sleep_ptr(duet_soda_freeze),
	.thaw = pm_sleep_ptr(duet_soda_restore),
	.poweroff = pm_sleep_ptr(duet_soda_poweroff),
	.restore = pm_sleep_ptr(duet_soda_restore),
};

static struct platform_driver duet_soda_driver = {
	.driver = {
		.name = "soda",
		.pm = pm_sleep_ptr(&duet_soda_pm_ops),
		.of_match_table = duet_soda_of_match,
	},
	.probe = duet_soda_probe,
	.remove = duet_soda_remove,
};
module_platform_driver(duet_soda_driver);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Kindle Oasis battery cover (soda) driver");
