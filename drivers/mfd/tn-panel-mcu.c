// SPDX-License-Identifier: GPL-2.0-only
/*
 * TechNexion panel MCU GPIO, interrupt and PWM controller
 *
 * Copyright 2022 NXP
 * Copyright 2024 Ideas on Board Oy
 * Copyright 2025 Analog Devices Inc.
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/gpio/consumer.h>
#include <linux/mfd/tn-panel-mcu.h>
#include <linux/mfd/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/property.h>
#include <linux/bitmap.h>
#include <linux/types.h>

static const struct regmap_range tn_panel_mcu_volatile_ranges[] = {
	regmap_reg_range(TN_PANEL_MCU_ID, TN_PANEL_MCU_GPI_STATUS_B),
};

static const struct regmap_access_table tn_panel_mcu_volatile_regs = {
	.yes_ranges = tn_panel_mcu_volatile_ranges,
	.n_yes_ranges = ARRAY_SIZE(tn_panel_mcu_volatile_ranges),
};

static const struct regmap_config tn_panel_mcu_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = TN_PANEL_MCU_MAX_REG,
	.volatile_table = &tn_panel_mcu_volatile_regs,
	.cache_type = REGCACHE_MAPLE,
};

static int tn_panel_mcu_add_devices(struct tn_panel_mcu_dev *tn_panel_mcu)
{
	static const struct mfd_cell pwm = MFD_CELL_NAME("tn-panel-mcu-pwm");
	static const struct mfd_cell gpio = MFD_CELL_NAME("tn-panel-mcu-gpio");
	struct device *dev = tn_panel_mcu->dev;
	int ret;

	if (device_property_present(dev, "#pwm-cells")) {
		__set_bit(TN_PANEL_MCU_PWM_OUT, tn_panel_mcu->pin_usage);
		ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO,
					   &pwm, 1, NULL, 0, NULL);
		if (ret)
			return ret;
	}
	if (device_property_present(dev, "gpio-controller"))
		return devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO,
					    &gpio, 1, NULL, 0, NULL);
	return 0;
}

static void tn_panel_mcu_osc_disable(void *data)
{
	const struct tn_panel_mcu_dev *tn_panel_mcu = data;

	regmap_write(tn_panel_mcu->regmap, TN_PANEL_MCU_GENERAL_CFG, 0);
}

static void tn_panel_mcu_report_events(struct tn_panel_mcu_dev *tn_panel_mcu, int ev_cnt)
{
	unsigned int i;

	for (i = 0; i < ev_cnt; i++) {
		unsigned long event_code, active;
		unsigned int event;
		int ret;

		ret = regmap_read(tn_panel_mcu->regmap, TN_PANEL_MCU_FIFO_1 + i, &event);
		if (ret)
			return;

		event_code = FIELD_GET(TN_PANEL_MCU_EVENT_CODE_MASK, event);
		active = FIELD_GET(TN_PANEL_MCU_EVENT_ACTIVE_MASK, event);

		blocking_notifier_call_chain(&tn_panel_mcu->event_notifier, event_code, (void *)active);
	}
}

static irqreturn_t tn_panel_mcu_irq(int irq, void *data)
{
	struct tn_panel_mcu_dev *tn_panel_mcu = data;
	unsigned int status, ev_cnt;
	int ret;

	ret = regmap_read(tn_panel_mcu->regmap, TN_PANEL_MCU_INT_STATUS, &status);
	if (ret)
		return IRQ_HANDLED;

	if (status & TN_PANEL_MCU_OVRFLOW_INT)
		dev_err_ratelimited(tn_panel_mcu->dev, "Event overflow error\n");

	if (!(status & TN_PANEL_MCU_EVENT_INT))
		goto out_irq;

	ret = regmap_read(tn_panel_mcu->regmap, TN_PANEL_MCU_STATUS, &ev_cnt);
	if (ret)
		goto out_irq;

	ev_cnt = min_t(unsigned int, FIELD_GET(TN_PANEL_MCU_EC_MASK, ev_cnt),
		       TN_PANEL_MCU_EV_MAX);
	if (!ev_cnt)
		goto out_irq;

	tn_panel_mcu_report_events(tn_panel_mcu, ev_cnt);
out_irq:
	regmap_write(tn_panel_mcu->regmap, TN_PANEL_MCU_INT_STATUS, status);
	return IRQ_HANDLED;
}

static int tn_panel_mcu_setup(struct tn_panel_mcu_dev *tn_panel_mcu)
{
	unsigned int reg_val, i;
	int ret;

	/* Clear any possible event by reading all the FIFO entries */
	for (i = 0; i < TN_PANEL_MCU_EV_MAX; i++) {
		ret = regmap_read(tn_panel_mcu->regmap, TN_PANEL_MCU_FIFO_1 + i, &reg_val);
		if (ret)
			return ret;
	}

	ret = regmap_write(tn_panel_mcu->regmap, TN_PANEL_MCU_POLL_PTIME_CFG, 0);
	if (ret)
		return ret;

	/*
	 * Enable the internal oscillator, as it's shared between multiple
	 * functions.
	 */
	ret = regmap_write(tn_panel_mcu->regmap, TN_PANEL_MCU_GENERAL_CFG,
			   TN_PANEL_MCU_OSC_FREQ_500KHZ | TN_PANEL_MCU_INT_CFG | TN_PANEL_MCU_OSC_EN);
	if (ret)
		return ret;

	return devm_add_action_or_reset(tn_panel_mcu->dev, tn_panel_mcu_osc_disable, tn_panel_mcu);
}

static void tn_panel_mcu_irq_disable(void *data)
{
	struct tn_panel_mcu_dev *tn_panel_mcu = data;

	regmap_write(tn_panel_mcu->regmap, TN_PANEL_MCU_INT_EN, 0);
}

static int tn_panel_mcu_irq_enable(struct i2c_client *i2c,
			      struct tn_panel_mcu_dev *tn_panel_mcu)
{
	unsigned int stat;
	int ret;

	if (i2c->irq <= 0)
		return 0;

	ret = devm_request_threaded_irq(&i2c->dev, i2c->irq, NULL, tn_panel_mcu_irq,
					IRQF_ONESHOT, i2c->name, tn_panel_mcu);
	if (ret)
		return ret;

	/*
	 * Clear any possible outstanding interrupt before enabling them. We do that by reading
	 * the status register and writing back the same value.
	 */
	ret = regmap_read(tn_panel_mcu->regmap, TN_PANEL_MCU_INT_STATUS, &stat);
	if (ret)
		return ret;

	ret = regmap_write(tn_panel_mcu->regmap, TN_PANEL_MCU_INT_STATUS, stat);
	if (ret)
		return ret;

	ret = regmap_write(tn_panel_mcu->regmap, TN_PANEL_MCU_INT_EN, TN_PANEL_MCU_OVRFLOW_IEN | TN_PANEL_MCU_EVENT_IEN);
	if (ret)
		return ret;

	return devm_add_action_or_reset(&i2c->dev, tn_panel_mcu_irq_disable, tn_panel_mcu);
}

/* mode_lock serializes boot mode changes against system sleep. */
static ssize_t bsl_mode_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct tn_panel_mcu_dev *mcu = dev_get_drvdata(dev);
	bool bsl;

	mutex_lock(&mcu->mode_lock);
	bsl = mcu->bsl_mode;
	mutex_unlock(&mcu->mode_lock);

	return sysfs_emit(buf, "%u\n", bsl);
}

static ssize_t bsl_mode_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct tn_panel_mcu_dev *mcu = dev_get_drvdata(dev);
	bool bsl;
	int ret;

	ret = kstrtobool(buf, &bsl);
	if (ret)
		return ret;

	mutex_lock(&mcu->mode_lock);
	if (mcu->suspended) {
		ret = -EBUSY;
		goto out;
	}
	if (!bsl && !mcu->bsl_mode)
		goto out;

	if (!mcu->bsl_mode) {
		if (mcu->irq > 0)
			disable_irq(mcu->irq);
		/* Drain regmap accesses and keep child writes in the cache. */
		regcache_cache_only(mcu->regmap, true);
	}
	mcu->bsl_mode = true;

	/* Assert reset first to avoid triggering NMI in the application. */
	gpiod_set_value_cansleep(mcu->reset_gpio, 1);
	/* Active-low NMI: BSL (1) drives low, application (0) drives high. */
	gpiod_set_value_cansleep(mcu->nmi_gpio, bsl);
	fsleep(mcu->reset_assert_us);
	gpiod_set_value_cansleep(mcu->reset_gpio, 0);
	fsleep(mcu->reset_post_assert_us);

	if (!bsl) {
		regcache_cache_only(mcu->regmap, false);
		regcache_mark_dirty(mcu->regmap);
		ret = regcache_sync(mcu->regmap);
		if (ret) {
			/* Keep IRQ and child I/O quiesced; writing 0 retries. */
			regcache_cache_only(mcu->regmap, true);
			goto out;
		}
		mcu->bsl_mode = false;
		if (mcu->irq > 0)
			enable_irq(mcu->irq);
	}
out:
	mutex_unlock(&mcu->mode_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(bsl_mode);

static struct attribute *tn_panel_mcu_attrs[] = {
	&dev_attr_bsl_mode.attr,
	NULL,
};

static umode_t tn_panel_mcu_attr_visible(struct kobject *kobj,
				       struct attribute *attr, int index)
{
	struct tn_panel_mcu_dev *mcu = dev_get_drvdata(kobj_to_dev(kobj));

	return mcu->nmi_gpio && mcu->reset_gpio ? attr->mode : 0;
}

static const struct attribute_group tn_panel_mcu_attr_group = {
	.attrs = tn_panel_mcu_attrs,
	.is_visible = tn_panel_mcu_attr_visible,
};

static int tn_panel_mcu_i2c_probe(struct i2c_client *i2c)
{
	struct tn_panel_mcu_dev *tn_panel_mcu;
	struct gpio_desc *gpio, *nmi;
	u32 reset_post_assert_us = 10000, reset_assert_us = 30;
	u32 reset_pre_assert_us = 0;
	int ret;

	tn_panel_mcu = devm_kzalloc(&i2c->dev, sizeof(*tn_panel_mcu), GFP_KERNEL);
	if (!tn_panel_mcu)
		return -ENOMEM;

	i2c_set_clientdata(i2c, tn_panel_mcu);
	tn_panel_mcu->dev = &i2c->dev;
	tn_panel_mcu->irq = i2c->irq;
	mutex_init(&tn_panel_mcu->mode_lock);
	BLOCKING_INIT_NOTIFIER_HEAD(&tn_panel_mcu->event_notifier);

	device_property_read_u32(&i2c->dev, "tn,reset-pre-assert-us",
				 &reset_pre_assert_us);
	device_property_read_u32(&i2c->dev, "tn,reset-post-assert-us",
				 &reset_post_assert_us);
	device_property_read_u32(&i2c->dev, "tn,reset-assert-us", &reset_assert_us);

	/* Keep the active-low NMI input deasserted before resetting the MCU. */
	nmi = devm_gpiod_get_optional(&i2c->dev, "nmi", GPIOD_OUT_LOW);
	if (IS_ERR(nmi))
		return dev_err_probe(&i2c->dev, PTR_ERR(nmi),
				     "Failed to acquire NMI GPIO\n");

	gpio = devm_gpiod_get_optional(&i2c->dev, "reset",
				       reset_pre_assert_us ? GPIOD_OUT_LOW : GPIOD_OUT_HIGH);
	if (IS_ERR(gpio))
		return PTR_ERR(gpio);

	tn_panel_mcu->nmi_gpio = nmi;
	tn_panel_mcu->reset_gpio = gpio;
	tn_panel_mcu->reset_assert_us = max_t(u32, reset_assert_us, 1);
	tn_panel_mcu->reset_post_assert_us = max_t(u32, reset_post_assert_us, 10000);

	/* Apply the reset sequence before accessing the MCU over I2C. */
	if (gpio) {
		if (reset_pre_assert_us) {
			fsleep(reset_pre_assert_us);
			gpiod_set_value_cansleep(gpio, 1);
		}
		fsleep(reset_assert_us);
		gpiod_set_value_cansleep(gpio, 0);
		if (reset_post_assert_us)
			fsleep(reset_post_assert_us);
	}

	tn_panel_mcu->regmap = devm_regmap_init_i2c(i2c, &tn_panel_mcu_regmap_config);
	if (IS_ERR(tn_panel_mcu->regmap))
		return dev_err_probe(&i2c->dev, PTR_ERR(tn_panel_mcu->regmap),
				     "Failed to initialize register map\n");

	tn_panel_mcu->pin_usage = devm_bitmap_zalloc(&i2c->dev, TN_PANEL_MCU_PIN_MAX, GFP_KERNEL);
	if (!tn_panel_mcu->pin_usage)
		return -ENOMEM;

	ret = tn_panel_mcu_setup(tn_panel_mcu);
	if (ret)
		return ret;

	ret = tn_panel_mcu_add_devices(tn_panel_mcu);
	if (ret)
		return ret;

	ret = tn_panel_mcu_irq_enable(i2c, tn_panel_mcu);
	if (ret)
		return ret;

	return devm_device_add_group(&i2c->dev, &tn_panel_mcu_attr_group);
}

static int tn_panel_mcu_suspend(struct device *dev)
{
	struct tn_panel_mcu_dev *tn_panel_mcu = dev_get_drvdata(dev);

	mutex_lock(&tn_panel_mcu->mode_lock);
	tn_panel_mcu->suspended = true;
	if (!tn_panel_mcu->bsl_mode && tn_panel_mcu->irq > 0)
		disable_irq(tn_panel_mcu->irq);

	regcache_cache_only(tn_panel_mcu->regmap, true);
	mutex_unlock(&tn_panel_mcu->mode_lock);

	return 0;
}

static int tn_panel_mcu_resume(struct device *dev)
{
	struct tn_panel_mcu_dev *tn_panel_mcu = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&tn_panel_mcu->mode_lock);
	if (tn_panel_mcu->bsl_mode)
		goto out;

	regcache_cache_only(tn_panel_mcu->regmap, false);
	regcache_mark_dirty(tn_panel_mcu->regmap);

	ret = regcache_sync(tn_panel_mcu->regmap);
	if (ret) {
		regcache_cache_only(tn_panel_mcu->regmap, true);
		goto out;
	}

	if (tn_panel_mcu->irq > 0)
		enable_irq(tn_panel_mcu->irq);
out:
	if (!ret)
		tn_panel_mcu->suspended = false;
	mutex_unlock(&tn_panel_mcu->mode_lock);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(tn_panel_mcu_pm, tn_panel_mcu_suspend, tn_panel_mcu_resume);

static const struct of_device_id tn_panel_mcu_of_match[] = {
	{ .compatible = "technexion,tn-panel-mcu" },
	{ }
};
MODULE_DEVICE_TABLE(of, tn_panel_mcu_of_match);

static struct i2c_driver tn_panel_mcu_i2c_driver = {
	.driver = {
		.name = "tn-panel-mcu",
		.of_match_table = tn_panel_mcu_of_match,
		.pm = pm_sleep_ptr(&tn_panel_mcu_pm),
	},
	.probe = tn_panel_mcu_i2c_probe,
};
module_i2c_driver(tn_panel_mcu_i2c_driver);

MODULE_DESCRIPTION("TN_PANEL_MCU core driver");
MODULE_AUTHOR("Haibo Chen <haibo.chen@nxp.com>");
MODULE_LICENSE("GPL");
