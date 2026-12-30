// SPDX-License-Identifier: GPL-2.0-only
/*
 * Texas Instruments LM3644 / LM3643 IR Flood Illuminator Driver
 *
 * Binds to ACPI INT347D / TXNW3643 on Intel IPU6 laptops (e.g. Lenovo
 * ThinkPad X1 Carbon Gen 11) and exposes a standard Linux LED class device
 * auto-triggered by the OV9234 IR camera ("ov9234-streaming").
 */

#include <linux/acpi.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regmap.h>

#define LM3644_DRIVER_NAME		"lm3644_ir"

/* LM3644 / LM3643 I2C Register Map (7-bit address 0x63) */
#define LM3644_REG_ENABLE		0x01
#define LM3644_REG_IVFM			0x02
#define LM3644_REG_LED1_FLASH_BR	0x03
#define LM3644_REG_LED2_FLASH_BR	0x04
#define LM3644_REG_LED1_TORCH_BR	0x05
#define LM3644_REG_LED2_TORCH_BR	0x06
#define LM3644_REG_BOOST_CFG		0x07
#define LM3644_REG_TIMING_CFG		0x08
#define LM3644_REG_TEMP			0x09
#define LM3644_REG_FLAGS1		0x0a
#define LM3644_REG_FLAGS2		0x0b
#define LM3644_REG_DEVICE_ID		0x0c

/* Enable Register (0x01) bitfields */
#define LM3644_ENABLE_TX_PIN		BIT(7)
#define LM3644_MODE_STANDBY		0x00
#define LM3644_MODE_TORCH		(0x02 << 2)
#define LM3644_LED1_EN			BIT(0)
#define LM3644_LED2_EN			BIT(1)

#define LM3644_STANDBY_VAL		(LM3644_ENABLE_TX_PIN | LM3644_MODE_STANDBY)
#define LM3644_TORCH_BOTH_VAL		(LM3644_ENABLE_TX_PIN | LM3644_MODE_TORCH | \
					 LM3644_LED1_EN | LM3644_LED2_EN)

/* Torch brightness: 7-bit code 0x00..0x7f (~1.0 mA to ~179 mA per channel on LM3644) */
#define LM3644_TORCH_CODE_MAX		0x7f
#define LM3644_TORCH_CODE_DEFAULT	0x60 /* ~135 mA per channel (safe, bright IR flood) */

/* Device IDs (Register 0x0C) */
#define LM3644_DEV_ID_MASK		GENMASK(2, 0)
#define LM3644_DEV_ID_LM3644		0x02
#define LM3644_DEV_ID_LM3644TT		0x04

static unsigned int max_torch_level = LM3644_TORCH_CODE_DEFAULT;
module_param(max_torch_level, uint, 0444);
MODULE_PARM_DESC(max_torch_level,
		 "Maximum torch current code (1..127, ~1.4 mA/step per channel; default 96 = ~135 mA/ch)");

struct lm3644_ir {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock; /* Serializes LM3644 I2C register access */
	struct led_classdev led_cdev;
	u8 max_level;
};

static const struct regmap_config lm3644_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x0d,
	.cache_type = REGCACHE_NONE,
};

static void lm3644_ir_check_faults(struct lm3644_ir *ir)
{
	unsigned int flags1 = 0, flags2 = 0;

	/* Reading FLAGS1/FLAGS2 also clears latched hardware fault bits */
	if (!regmap_read(ir->regmap, LM3644_REG_FLAGS1, &flags1) &&
	    !regmap_read(ir->regmap, LM3644_REG_FLAGS2, &flags2) &&
	    (flags1 || flags2)) {
		dev_warn(ir->dev,
			 "LM3644 fault flags: flags1=0x%02x flags2=0x%02x\n",
			 flags1, flags2);
	}
}

static int lm3644_ir_set_standby(struct lm3644_ir *ir)
{
	return regmap_write(ir->regmap, LM3644_REG_ENABLE, LM3644_STANDBY_VAL);
}

static void lm3644_ir_standby_action(void *data)
{
	struct lm3644_ir *ir = data;

	mutex_lock(&ir->lock);
	lm3644_ir_check_faults(ir);
	lm3644_ir_set_standby(ir);
	mutex_unlock(&ir->lock);
}

static int lm3644_ir_brightness_set(struct led_classdev *led_cdev,
				    enum led_brightness brightness)
{
	struct lm3644_ir *ir = container_of(led_cdev, struct lm3644_ir, led_cdev);
	unsigned int code;
	int ret;

	mutex_lock(&ir->lock);

	if (brightness == LED_OFF) {
		/* Check any faults that latched while torch mode was active */
		lm3644_ir_check_faults(ir);
		ret = lm3644_ir_set_standby(ir);
		goto out_unlock;
	}

	/* Clear any stale latched fault flags before enabling boost/torch */
	lm3644_ir_check_faults(ir);

	code = clamp_val((unsigned int)brightness, 1U, ir->max_level) - 1;

	/* Independent LED1 & LED2 torch current (Bit[7] = 0) */
	ret = regmap_write(ir->regmap, LM3644_REG_LED1_TORCH_BR, code);
	if (ret)
		goto out_unlock;

	ret = regmap_write(ir->regmap, LM3644_REG_LED2_TORCH_BR, code);
	if (ret)
		goto out_unlock;

	/* Enable continuous Torch mode on both IR LED channels */
	ret = regmap_write(ir->regmap, LM3644_REG_ENABLE, LM3644_TORCH_BOTH_VAL);

out_unlock:
	mutex_unlock(&ir->lock);
	return ret;
}

static int lm3644_ir_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lm3644_ir *ir;
	unsigned int dev_id = 0;
	int ret;

	ir = devm_kzalloc(dev, sizeof(*ir), GFP_KERNEL);
	if (!ir)
		return -ENOMEM;

	ir->dev = dev;
	ir->max_level = clamp_val(max_torch_level, 1U, LM3644_TORCH_CODE_MAX);
	ret = devm_mutex_init(dev, &ir->lock);
	if (ret)
		return ret;
	i2c_set_clientdata(client, ir);

	ir->regmap = devm_regmap_init_i2c(client, &lm3644_regmap_config);
	if (IS_ERR(ir->regmap))
		return dev_err_probe(dev, PTR_ERR(ir->regmap),
				     "Failed to initialize LM3644 regmap\n");

	ret = regmap_read(ir->regmap, LM3644_REG_DEVICE_ID, &dev_id);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read LM3644 Device ID\n");

	if ((dev_id & LM3644_DEV_ID_MASK) != LM3644_DEV_ID_LM3644 &&
	    (dev_id & LM3644_DEV_ID_MASK) != LM3644_DEV_ID_LM3644TT) {
		return dev_err_probe(dev, -ENODEV,
				     "Unexpected LM3644 Device ID: 0x%02x\n", dev_id);
	}

	/* Clear stale fault bits and ensure LEDs start safely in standby */
	lm3644_ir_check_faults(ir);
	ret = lm3644_ir_set_standby(ir);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to place LM3644 in standby\n");

	/*
	 * Register standby teardown BEFORE devm_led_classdev_register() so
	 * LIFO devres unregisters the LED classdev (flushing triggers and
	 * workqueues) before forcing the LM3644 into hardware standby.
	 */
	ret = devm_add_action_or_reset(dev, lm3644_ir_standby_action, ir);
	if (ret)
		return ret;

	ir->led_cdev.name = "ov9234::ir_illuminator";
	ir->led_cdev.max_brightness = ir->max_level;
	ir->led_cdev.brightness = LED_OFF;
	ir->led_cdev.flags = LED_CORE_SUSPENDRESUME;
	ir->led_cdev.brightness_set_blocking = lm3644_ir_brightness_set;
	ir->led_cdev.default_trigger = "ov9234-streaming";

	ret = devm_led_classdev_register(dev, &ir->led_cdev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to register IR illuminator LED\n");

	dev_info(dev, "Initialized TI LM3644 IR illuminator (ID 0x%02x, trigger '%s', max_level=%u)\n",
		 dev_id, ir->led_cdev.default_trigger, ir->led_cdev.max_brightness);
	return 0;
}

static void lm3644_ir_shutdown(struct i2c_client *client)
{
	struct lm3644_ir *ir = i2c_get_clientdata(client);

	led_classdev_suspend(&ir->led_cdev);
	mutex_lock(&ir->lock);
	lm3644_ir_set_standby(ir);
	mutex_unlock(&ir->lock);
}

static int lm3644_ir_suspend(struct device *dev)
{
	struct lm3644_ir *ir = dev_get_drvdata(dev);

	/*
	 * LED_CORE_SUSPENDRESUME already flushes workqueues and turns the LED
	 * off before this callback; force standby defensively as well.
	 */
	mutex_lock(&ir->lock);
	lm3644_ir_set_standby(ir);
	mutex_unlock(&ir->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(lm3644_ir_pm_ops, lm3644_ir_suspend, NULL);

static const struct acpi_device_id lm3644_ir_acpi_match[] = {
	{ "INT347D", 0 },
	{ "TXNW3643", 0 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(acpi, lm3644_ir_acpi_match);

static struct i2c_driver lm3644_ir_driver = {
	.driver = {
		.name = LM3644_DRIVER_NAME,
		.pm = pm_sleep_ptr(&lm3644_ir_pm_ops),
		.acpi_match_table = ACPI_PTR(lm3644_ir_acpi_match),
	},
	.probe = lm3644_ir_probe,
	.shutdown = lm3644_ir_shutdown,
};
module_i2c_driver(lm3644_ir_driver);

MODULE_DESCRIPTION("TI LM3644 / LM3643 IR Flood Illuminator Driver (ACPI INT347D)");
MODULE_AUTHOR("Embedded Camera Subsystem Engineering");
MODULE_LICENSE("GPL");
