// SPDX-License-Identifier: GPL-2.0-only
/*
 * TechNexion panel MCU GPIO driver
 *
 * Copyright 2022 NXP
 * Copyright 2024 Ideas on Board Oy
 * Copyright 2025 Analog Devices, Inc.
 */

#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/container_of.h>
#include <linux/device.h>
#include <linux/gpio/driver.h>
#include <linux/mfd/tn-panel-mcu.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/types.h>

/* The four exposed GPIOs occupy bits 0..3 of bank 0. */

struct tn_panel_mcu_gpio_chip {
	int (*bank)(unsigned int off);
	int (*bit)(unsigned int off);
	unsigned int gpo_data_a;
	unsigned int gpio_dir_a;
	unsigned int gpi_stat_a;
	unsigned int gpi_int_lvl_a;
	unsigned int gpi_ev_a;
	unsigned int gpi_ev_min;
	unsigned int gpi_ev_max;
};

struct tn_panel_mcu_gpio_dev {
	struct gpio_chip gpio_chip;
	struct notifier_block nb;
	const struct tn_panel_mcu_gpio_chip *info;
	struct regmap *regmap;
	unsigned long irq_mask;
	unsigned long irq_en;
	unsigned long irq_active_high;
	/* used for irqchip bus locking */
	struct mutex bus_lock;
};

static int tn_panel_mcu_gpio_bank(unsigned int off)
{
	return 0;
}

static int tn_panel_mcu_gpio_bit(unsigned int off)
{
	return BIT(off);
}

static int tn_panel_mcu_gpio_get_direction(struct gpio_chip *chip, unsigned int off)
{
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = gpiochip_get_data(chip);
	const struct tn_panel_mcu_gpio_chip *info = tn_panel_mcu_gpio->info;
	unsigned int val;
	int ret;

	ret = regmap_read(tn_panel_mcu_gpio->regmap, info->gpio_dir_a + info->bank(off), &val);
	if (ret)
		return ret;

	return val & info->bit(off) ? GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;
}

static int tn_panel_mcu_gpio_direction_input(struct gpio_chip *chip, unsigned int off)
{
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = gpiochip_get_data(chip);
	const struct tn_panel_mcu_gpio_chip *info = tn_panel_mcu_gpio->info;

	return regmap_clear_bits(tn_panel_mcu_gpio->regmap, info->gpio_dir_a + info->bank(off),
				 info->bit(off));
}

static int tn_panel_mcu_gpio_direction_output(struct gpio_chip *chip, unsigned int off, int val)
{
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = gpiochip_get_data(chip);
	const struct tn_panel_mcu_gpio_chip *info = tn_panel_mcu_gpio->info;
	unsigned int bank = info->bank(off);
	unsigned int bit = info->bit(off);
	int ret;

	ret = regmap_update_bits(tn_panel_mcu_gpio->regmap, info->gpo_data_a + bank,
				 bit, val ? bit : 0);
	if (ret)
		return ret;

	return regmap_set_bits(tn_panel_mcu_gpio->regmap, info->gpio_dir_a + bank,
			       bit);
}

static int tn_panel_mcu_gpio_get_value(struct gpio_chip *chip, unsigned int off)
{
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = gpiochip_get_data(chip);
	const struct tn_panel_mcu_gpio_chip *info = tn_panel_mcu_gpio->info;
	unsigned int bank = info->bank(off);
	unsigned int bit = info->bit(off);
	unsigned int reg;
	unsigned int val;
	int ret;

	/*
	 * The input status register doesn't reflect the pin state when the
	 * GPIO is configured as an output. Check the direction, and read the
	 * input status from GPI_STATUS or output value from GPO_DATA_OUT
	 * accordingly.
	 *
	 * We don't need any locking, as concurrent access to the same GPIO
	 * isn't allowed by the GPIO API, so there's no risk of the
	 * .direction_input(), .direction_output() or .set() operations racing
	 * with this.
	 */
	ret = regmap_read(tn_panel_mcu_gpio->regmap, info->gpio_dir_a + bank, &val);
	if (ret)
		return ret;
	reg = val & bit ? info->gpo_data_a : info->gpi_stat_a;
	ret = regmap_read(tn_panel_mcu_gpio->regmap, reg + bank, &val);
	if (ret)
		return ret;

	return !!(val & bit);
}

static int tn_panel_mcu_gpio_set_value(struct gpio_chip *chip, unsigned int off,
				  int val)
{
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = gpiochip_get_data(chip);
	const struct tn_panel_mcu_gpio_chip *info = tn_panel_mcu_gpio->info;
	unsigned int bit = tn_panel_mcu_gpio->info->bit(off);

	return regmap_update_bits(tn_panel_mcu_gpio->regmap, info->gpo_data_a + info->bank(off),
				  bit, val ? bit : 0);
}

static int tn_panel_mcu_gpio_request(struct gpio_chip *chip, unsigned int off)
{
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = gpiochip_get_data(chip);
	const struct tn_panel_mcu_gpio_chip *info = tn_panel_mcu_gpio->info;
	struct device *dev = chip->parent;
	struct tn_panel_mcu_dev *tn_panel_mcu = dev_get_drvdata(dev->parent);
	int ret;

	ret = test_and_set_bit(off, tn_panel_mcu->pin_usage);
	if (ret)
		return -EBUSY;

	/* make sure it's configured for GPIO */
	ret = regmap_clear_bits(tn_panel_mcu_gpio->regmap,
				TN_PANEL_MCU_PIN_CONFIG_A + info->bank(off),
				info->bit(off));
	if (ret)
		clear_bit(off, tn_panel_mcu->pin_usage);

	return ret;
}

static void tn_panel_mcu_gpio_free(struct gpio_chip *chip, unsigned int off)
{
	struct device *dev = chip->parent;
	struct tn_panel_mcu_dev *tn_panel_mcu = dev_get_drvdata(dev->parent);

	clear_bit(off, tn_panel_mcu->pin_usage);
}

static int tn_panel_mcu_gpio_event(struct notifier_block *nb, unsigned long event,
				  void *data)
{
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = container_of(nb, struct tn_panel_mcu_gpio_dev, nb);
	struct device *dev = tn_panel_mcu_gpio->gpio_chip.parent;
	unsigned long active = (unsigned long)data;
	unsigned int irq, irq_type;
	struct irq_data *irqd;
	bool active_high;
	unsigned int off;

	/* make sure the event is for me */
	if (event < tn_panel_mcu_gpio->info->gpi_ev_min || event > tn_panel_mcu_gpio->info->gpi_ev_max)
		return NOTIFY_DONE;

	off = event - tn_panel_mcu_gpio->info->gpi_ev_min;
	active_high = test_bit(off, &tn_panel_mcu_gpio->irq_active_high);

	irq = irq_find_mapping(tn_panel_mcu_gpio->gpio_chip.irq.domain, off);
	if (!irq)
		return NOTIFY_BAD;

	irqd = irq_get_irq_data(irq);
	if (!irqd) {
		dev_err(dev, "Could not get irq(%u) data\n", irq);
		return NOTIFY_BAD;
	}

	dev_dbg_ratelimited(dev, "GPIO event(%u) press=%lu, a_high=%u\n",
			    off, active, active_high);

	if (!active_high)
		active = !active;

	irq_type = irqd_get_trigger_type(irqd);

	if ((irq_type & IRQ_TYPE_EDGE_RISING && active) ||
	    (irq_type & IRQ_TYPE_EDGE_FALLING && !active))
		handle_nested_irq(irq);

	return NOTIFY_STOP;
}

static void tn_panel_mcu_irq_bus_lock(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = gpiochip_get_data(gc);

	mutex_lock(&tn_panel_mcu_gpio->bus_lock);
}

static void tn_panel_mcu_irq_bus_sync_unlock(struct irq_data *d)
{
	struct gpio_chip *chip = irq_data_get_irq_chip_data(d);
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = gpiochip_get_data(chip);
	const struct tn_panel_mcu_gpio_chip *info = tn_panel_mcu_gpio->info;
	irq_hw_number_t hwirq = irqd_to_hwirq(d);
	bool active_high = test_bit(hwirq, &tn_panel_mcu_gpio->irq_active_high);
	bool enabled = test_bit(hwirq, &tn_panel_mcu_gpio->irq_en);
	bool masked = test_bit(hwirq, &tn_panel_mcu_gpio->irq_mask);
	unsigned int bank = tn_panel_mcu_gpio->info->bank(hwirq);
	unsigned int bit = tn_panel_mcu_gpio->info->bit(hwirq);

	if (masked && !enabled)
		goto out_unlock;
	if (!masked && enabled)
		goto out_unlock;

	regmap_update_bits(tn_panel_mcu_gpio->regmap, info->gpi_int_lvl_a + bank, bit,
			   active_high ? bit : 0);
	regmap_update_bits(tn_panel_mcu_gpio->regmap, info->gpi_ev_a + bank, bit,
			   masked ? 0 : bit);
	assign_bit(hwirq, &tn_panel_mcu_gpio->irq_en, !masked);

out_unlock:
	mutex_unlock(&tn_panel_mcu_gpio->bus_lock);
}

static void tn_panel_mcu_irq_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	__set_bit(hwirq, &tn_panel_mcu_gpio->irq_mask);
	gpiochip_disable_irq(gc, hwirq);
}

static void tn_panel_mcu_irq_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	gpiochip_enable_irq(gc, hwirq);
	__clear_bit(hwirq, &tn_panel_mcu_gpio->irq_mask);
}

static int tn_panel_mcu_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	if (type != IRQ_TYPE_EDGE_RISING && type != IRQ_TYPE_EDGE_FALLING &&
	    type != IRQ_TYPE_EDGE_BOTH)
		return -EINVAL;

	assign_bit(hwirq, &tn_panel_mcu_gpio->irq_active_high,
		   type == IRQ_TYPE_EDGE_RISING);

	irq_set_handler_locked(d, handle_edge_irq);
	return 0;
}

static const struct irq_chip tn_panel_mcu_irq_chip = {
	.name = "tn-panel-mcu",
	.irq_mask = tn_panel_mcu_irq_mask,
	.irq_unmask = tn_panel_mcu_irq_unmask,
	.irq_bus_lock = tn_panel_mcu_irq_bus_lock,
	.irq_bus_sync_unlock = tn_panel_mcu_irq_bus_sync_unlock,
	.irq_set_type = tn_panel_mcu_irq_set_type,
	.flags = IRQCHIP_SKIP_SET_WAKE | IRQCHIP_IMMUTABLE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static void tn_panel_mcu_gpio_unreg_notifier(void *data)
{
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio = data;
	struct device *dev = tn_panel_mcu_gpio->gpio_chip.parent;
	struct tn_panel_mcu_dev *tn_panel_mcu = dev_get_drvdata(dev->parent);

	blocking_notifier_chain_unregister(&tn_panel_mcu->event_notifier,
					   &tn_panel_mcu_gpio->nb);
}

static int tn_panel_mcu_gpio_probe(struct platform_device *pdev)
{
	struct tn_panel_mcu_dev *tn_panel_mcu = dev_get_drvdata(pdev->dev.parent);
	const struct platform_device_id *id = platform_get_device_id(pdev);
	struct tn_panel_mcu_gpio_dev *tn_panel_mcu_gpio;
	struct device *dev = &pdev->dev;
	struct gpio_irq_chip *girq;
	struct gpio_chip *gc;
	int ret;

	tn_panel_mcu_gpio = devm_kzalloc(dev, sizeof(*tn_panel_mcu_gpio), GFP_KERNEL);
	if (!tn_panel_mcu_gpio)
		return -ENOMEM;

	tn_panel_mcu_gpio->regmap = tn_panel_mcu->regmap;

	tn_panel_mcu_gpio->info = (const struct tn_panel_mcu_gpio_chip *)id->driver_data;
	if (!tn_panel_mcu_gpio->info)
		return -ENODEV;

	device_set_of_node_from_dev(dev, dev->parent);

	gc = &tn_panel_mcu_gpio->gpio_chip;
	gc->parent = dev;
	gc->get_direction = tn_panel_mcu_gpio_get_direction;
	gc->direction_input = tn_panel_mcu_gpio_direction_input;
	gc->direction_output = tn_panel_mcu_gpio_direction_output;
	gc->get = tn_panel_mcu_gpio_get_value;
	gc->set = tn_panel_mcu_gpio_set_value;
	gc->request = tn_panel_mcu_gpio_request;
	gc->free = tn_panel_mcu_gpio_free;
	gc->can_sleep = true;

	gc->base = -1;
	gc->ngpio = TN_PANEL_MCU_PIN_MAX;
	gc->label = pdev->name;
	gc->owner = THIS_MODULE;

	if (device_property_present(dev->parent, "interrupt-controller")) {
		if (tn_panel_mcu->irq <= 0)
			return dev_err_probe(dev, -EINVAL,
					     "Unable to serve as interrupt controller without IRQ\n");

		girq = &tn_panel_mcu_gpio->gpio_chip.irq;
		gpio_irq_chip_set_chip(girq, &tn_panel_mcu_irq_chip);
		girq->handler = handle_bad_irq;
		girq->threaded = true;

		tn_panel_mcu_gpio->nb.notifier_call = tn_panel_mcu_gpio_event;
		ret = blocking_notifier_chain_register(&tn_panel_mcu->event_notifier,
						       &tn_panel_mcu_gpio->nb);
		if (ret)
			return ret;

		ret = devm_add_action_or_reset(dev, tn_panel_mcu_gpio_unreg_notifier,
					       tn_panel_mcu_gpio);
		if (ret)
			return ret;
	}

	/* everything masked by default */
	tn_panel_mcu_gpio->irq_mask = ~0UL;

	ret = devm_mutex_init(dev, &tn_panel_mcu_gpio->bus_lock);
	if (ret)
		return ret;
	ret = devm_gpiochip_add_data(dev, &tn_panel_mcu_gpio->gpio_chip,
				     tn_panel_mcu_gpio);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add GPIO chip\n");

	return 0;
}

static const struct tn_panel_mcu_gpio_chip tn_panel_mcu_gpio_chip_info = {
	.bank = tn_panel_mcu_gpio_bank,
	.bit = tn_panel_mcu_gpio_bit,
	.gpo_data_a = TN_PANEL_MCU_GPO_DATA_OUT_A,
	.gpio_dir_a = TN_PANEL_MCU_GPIO_DIRECTION_A,
	.gpi_stat_a = TN_PANEL_MCU_GPI_STATUS_A,
	.gpi_ev_min = TN_PANEL_MCU_GPI_EVENT_START,
	.gpi_ev_max = TN_PANEL_MCU_GPI_EVENT_END,
	.gpi_int_lvl_a = TN_PANEL_MCU_GPI_INT_LEVEL_A,
	.gpi_ev_a = TN_PANEL_MCU_GPI_EVENT_EN_A,
};

static const struct platform_device_id tn_panel_mcu_gpio_id_table[] = {
	{ "tn-panel-mcu-gpio", (kernel_ulong_t)&tn_panel_mcu_gpio_chip_info },
	{ /* Sentinel */ }
};
MODULE_DEVICE_TABLE(platform, tn_panel_mcu_gpio_id_table);

static struct platform_driver tn_panel_mcu_gpio_driver = {
	.driver	= {
		.name = "tn-panel-mcu-gpio",
	},
	.probe = tn_panel_mcu_gpio_probe,
	.id_table = tn_panel_mcu_gpio_id_table,
};
module_platform_driver(tn_panel_mcu_gpio_driver);

MODULE_AUTHOR("Haibo Chen <haibo.chen@nxp.com>");
MODULE_DESCRIPTION("GPIO TN_PANEL_MCU Driver");
MODULE_LICENSE("GPL");
