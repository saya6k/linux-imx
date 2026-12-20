/*
 * MAX77696 ADC display-temperature reader on the Kindle Oasis (Lab126 duet),
 * a cell of max77696-duet-core.c sharing its regmap.
 *
 * Registers and NTC lookup table from the Lab126 3.0 source
 * (stock/max77696_registers.h, stock/max77696-adc.c, stock/max77696.h).
 *
 * Licensed under the GPL-2.
 */
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>

/* ADC registers (stock/max77696_registers.h:1182-1234). */
#define ADCCNTL			0x26
#define ADCCNTL_ADCCONV		BIT(4)
#define ADCCNTL_ADCAVG_MASK	(BIT(3) | BIT(2))
#define ADCCNTL_ADCAVG_SHIFT	2
#define ADCCNTL_ADCAVG_32	(3 << ADCCNTL_ADCAVG_SHIFT)
#define ADCCNTL_ADCEN		BIT(0)

#define ADCDLY			0x27
#define ADCDLY_MASK		0x1f	/* bits 4:0; (val + 2) * 500 ns */

#define ADCSEL0			0x28	/* physical channels 0..7 */
#define ADCSEL1			0x29	/* physical channels 8..15 */

#define ADCCHSEL		0x2a
#define ADCCHSEL_MASK		0x1f	/* bits 4:0 */

#define ADCDATAL		0x2b
#define ADCDATAH		0x2c
#define ADCINTM			0x2f

#define ADCICNFG		0x30
#define ADCICNFG_IADCMUX_MASK	(BIT(3) | BIT(2))
#define ADCICNFG_IADCMUX_SHIFT	2
#define ADCICNFG_IADC_MASK	(BIT(1) | BIT(0))
#define ADCICNFG_IADC_50UA	3	/* stock/max77696-adc.c:173-181 */

/* Physical channels and AIN mux values (stock/max77696-adc.c:401-451). */
#define ADC_PHYS_CH_AIN0	9	/* e-ink panel NTC thermistor */
#define ADC_PHYS_CH_AIN2	12	/* analog ground island reference */
#define ADC_AIN_MUX_AIN0	0
#define ADC_AIN_MUX_AIN2	2

#define ADC_CONV_TIMEOUT_MS	10	/* stock/max77696-adc.c:42 */

#define NTC_TEMP_MAX		75
/*
 * ADC codes for 75 C down to -10 C in 1 C steps (stock/max77696-adc.c:896-991).
 * Codes rise monotonically as temperature falls; index i is (75 - i) C.
 */
static const u16 ntc_codes[] = {
	0x095, 0x09a, 0x09f, 0x0a4, 0x0aa, 0x0af,
	0x0b4, 0x0ba, 0x0bf, 0x0c5, 0x0ca, 0x0d0, 0x0d6, 0x0dc, 0x0e3, 0x0e9,
	0x0f0, 0x0f7, 0x0fe, 0x105, 0x10d, 0x114, 0x11d, 0x125, 0x12d, 0x136,
	0x140, 0x149, 0x153, 0x15d, 0x168, 0x172, 0x17e, 0x189, 0x195, 0x1a2,
	0x1af, 0x1bc, 0x1ca, 0x1d8, 0x1e6, 0x1f6, 0x205, 0x215, 0x226, 0x237,
	0x249, 0x25b, 0x26e, 0x281, 0x295, 0x2a9, 0x2be, 0x2d4, 0x2ea, 0x301,
	0x319, 0x331, 0x34a, 0x363, 0x37e, 0x399, 0x3b4, 0x3d1, 0x3ee, 0x40c,
	0x42b, 0x44a, 0x46a, 0x48b, 0x4ad, 0x4d0, 0x4f3, 0x517, 0x53c, 0x562,
	0x589, 0x5b1, 0x5da, 0x603, 0x62e, 0x659, 0x686, 0x6b3, 0x6e1, 0x710,
};

struct max77696_adc {
	struct regmap *map;
};

static DEFINE_MUTEX(adc_lock);
static struct max77696_adc *adc_dev;

int duet_max77696_display_temp(int *celsius);

/* Matches stock lkup_temp_data(): clamps at endpoints, floors between steps. */
static int ntc_code_to_celsius(int code)
{
	int lo = 0;
	int hi = ARRAY_SIZE(ntc_codes) - 1;

	if (code <= ntc_codes[lo])
		return NTC_TEMP_MAX;
	if (code >= ntc_codes[hi])
		return NTC_TEMP_MAX - hi;

	while (lo < hi) {
		int mid = (lo + hi) / 2;

		if (ntc_codes[mid] < code)
			lo = mid + 1;
		else
			hi = mid;
	}
	return NTC_TEMP_MAX - lo;
}

static int max77696_adc_read_ain(struct max77696_adc *adc, u8 phys_ch,
				 u8 ain_mux, u16 *val)
{
	unsigned int cntl, hi, lo, dummy;
	unsigned long deadline;
	u8 sel1 = BIT(phys_ch - 8);
	int ret;

	/*
	 * Setting ADCEN forces the internal reference on.  Write ADCAVG each
	 * time because the power-down write to ADCCNTL below clears it.
	 */
	ret = regmap_write(adc->map, ADCCNTL, ADCCNTL_ADCAVG_32 | ADCCNTL_ADCEN);
	if (ret)
		return ret;

	ret = regmap_write(adc->map, ADCSEL0, 0);
	if (ret)
		goto out;
	ret = regmap_write(adc->map, ADCSEL1, sel1);
	if (ret)
		goto out;
	ret = regmap_update_bits(adc->map, ADCICNFG,
				 ADCICNFG_IADCMUX_MASK | ADCICNFG_IADC_MASK,
				 (ain_mux << ADCICNFG_IADCMUX_SHIFT) |
				 ADCICNFG_IADC_50UA);
	if (ret)
		goto out;

	ret = regmap_write(adc->map, ADCCNTL,
			   ADCCNTL_ADCCONV | ADCCNTL_ADCAVG_32 | ADCCNTL_ADCEN);
	if (ret)
		goto out;

	deadline = jiffies + msecs_to_jiffies(ADC_CONV_TIMEOUT_MS);
	for (;;) {
		usleep_range(1000, 1500);
		ret = regmap_read(adc->map, ADCCNTL, &cntl);
		if (ret)
			goto out;
		if (!(cntl & ADCCNTL_ADCCONV))
			break;
		if (time_after(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			goto out;
		}
	}

	ret = regmap_update_bits(adc->map, ADCCHSEL, ADCCHSEL_MASK, phys_ch);
	if (ret)
		goto out;
	/* Stock driver reads ADCCHSEL back before reading ADCDATAH/ADCDATAL. */
	regmap_read(adc->map, ADCCHSEL, &dummy);

	ret = regmap_read(adc->map, ADCDATAH, &hi);
	if (ret)
		goto out;
	ret = regmap_read(adc->map, ADCDATAL, &lo);
	if (ret)
		goto out;

	*val = ((hi & 0xff) << 8) | (lo & 0xff);

out:
	/* Release the channel and power the ADC block down, as stock does. */
	regmap_write(adc->map, ADCSEL1, 0);
	regmap_write(adc->map, ADCCNTL, 0);
	return ret;
}

int duet_max77696_display_temp(int *celsius)
{
	u16 ain0, ain2;
	int ret;

	mutex_lock(&adc_lock);
	if (!adc_dev) {
		ret = -ENODEV;
		goto unlock;
	}
	ret = max77696_adc_read_ain(adc_dev, ADC_PHYS_CH_AIN0, ADC_AIN_MUX_AIN0, &ain0);
	if (ret)
		goto unlock;
	/* The Oasis has an analog ground island: subtract AIN2 (stock:1038-1062). */
	ret = max77696_adc_read_ain(adc_dev, ADC_PHYS_CH_AIN2, ADC_AIN_MUX_AIN2, &ain2);
	if (ret)
		goto unlock;
	*celsius = ntc_code_to_celsius(abs((int)ain0 - (int)ain2));
unlock:
	mutex_unlock(&adc_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(duet_max77696_display_temp);

static ssize_t display_temp_c_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	int t, ret = duet_max77696_display_temp(&t);

	return ret ? ret : sprintf(buf, "%d\n", t);
}
static DEVICE_ATTR_RO(display_temp_c);

static int max77696_adc_probe(struct platform_device *pdev)
{
	struct max77696_adc *adc;
	int ret;

	adc = devm_kzalloc(&pdev->dev, sizeof(*adc), GFP_KERNEL);
	if (!adc)
		return -ENOMEM;
	adc->map = dev_get_regmap(pdev->dev.parent, NULL);
	if (!adc->map)
		return -ENODEV;

	/* Polled, so mask the ADC interrupts (stock probe). */
	ret = regmap_write(adc->map, ADCINTM, 0xff);
	if (ret)
		return ret;
	regmap_update_bits(adc->map, ADCDLY, ADCDLY_MASK, 0);

	mutex_lock(&adc_lock);
	adc_dev = adc;
	mutex_unlock(&adc_lock);

	ret = device_create_file(&pdev->dev, &dev_attr_display_temp_c);
	if (ret)
		dev_warn(&pdev->dev, "no display_temp_c attribute: %d\n", ret);
	return 0;
}

static void max77696_adc_remove(struct platform_device *pdev)
{
	device_remove_file(&pdev->dev, &dev_attr_display_temp_c);
	mutex_lock(&adc_lock);
	adc_dev = NULL;
	mutex_unlock(&adc_lock);
}

static struct platform_driver max77696_adc_driver = {
	.driver = { .name = "max77696-adc", },
	.probe = max77696_adc_probe,
	.remove = max77696_adc_remove,
};
module_platform_driver(max77696_adc_driver);

MODULE_DESCRIPTION("Kindle Oasis MAX77696 display thermistor");
MODULE_LICENSE("GPL v2");
