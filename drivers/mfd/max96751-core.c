// SPDX-License-Identifier: GPL-2.0-only
/*
 * Core MFD support for Analog Devices MAX96751 HDMI serializer
 *
 * Copyright 2026 TechNexion Ltd.
 */

#include <linux/device.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/mfd/core.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/of_gpio.h>
#include <linux/regulator/consumer.h>

#include <linux/mfd/maxim_serdes.h>
#include <linux/mfd/max96751.h>

static const struct mfd_cell max96751_mfd_cells[] = {
	{
		.name = "max96751-hdmi",
		.of_compatible = "maxim,max96751-hdmi",
		.of_reg = 0,
		.use_of_reg = true,
	},
};

static bool max96751_writable_register(struct device *dev,
				       unsigned int reg)
{
	switch (reg) {
	case MAX96751_DEV_ID ... MAX96751_DEV_VIDEO_CAP:
	case MAX96751_DEV_LF_STATUS1 ... MAX96751_DEV_LF_STATUS2:
	case MAX96751_TCTRL_PWR0:
	case MAX96751_TCTRL_CTRL3:
	case MAX96751_TCTRL_INTR3:
	case MAX96751_TCTRL_INTR5:
	case MAX96751_TCTRL_INTR7:
	case MAX96751_CC_I2C_7:
	case MAX96751_CC_BITLEN_LSB:
	case MAX96751_AUD_TX_AUDIO_TX5(0):
	case MAX96751_AUD_TX_AUDIO_TX5(1):
	case MAX96751_AUD_RX_AUDIO_RX9:
	case MAX96751_SPI_7:
	case MAX96751_WM_5:
		return false;

	default:
		return true;
	}
}

static bool max96751_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case MAX96751_TCTRL_CTRL0:
	case MAX96751_TCTRL_CTRL3:
	case MAX96751_TCTRL_INTR3:
	case MAX96751_TCTRL_INTR5:
	case MAX96751_TCTRL_INTR7:
	case MAX96751_GPIO_A(0):
	case MAX96751_GPIO_A(1):
	case MAX96751_GPIO_A(2):
	case MAX96751_GPIO_A(3):
	case MAX96751_GPIO_A(4):
	case MAX96751_GPIO_A(5):
	case MAX96751_GPIO_A(6):
	case MAX96751_GPIO_A(7):
	case MAX96751_GPIO_A(8):
	case MAX96751_GPIO_A(9):
	case MAX96751_GPIO_A(10):
	case MAX96751_GPIO_A(11):
	case MAX96751_GPIO_A(12):
	case MAX96751_GPIO_A(13):
	case MAX96751_GPIO_A(14):
	case MAX96751_GPIO_A(15):
	case MAX96751_GPIO_A(16):
	case MAX96751_GPIO_A(17):
	case MAX96751_GPIO_A(18):
	case MAX96751_GPIO_A(19):
		return true;

	default:
		return false;
	}
}

const struct regmap_config max96751_regmap_cfg = {
	.name = "max96751",
	.reg_bits = 16,
	.val_bits = 8,

	.max_register = 0x3E95,
	.writeable_reg = max96751_writable_register,
	.volatile_reg = max96751_volatile_reg,

	.cache_type = REGCACHE_RBTREE,
};
EXPORT_SYMBOL_GPL(max96751_regmap_cfg);

static int max96751_get_dt_gmsl_links_params(struct max96751 *max96751)
{
	struct device *dev = max96751->dev;
	unsigned int link_types[GMSL_MAX_LINKS];
	int ret;
	int val;

	ret = of_property_read_u32_array(dev->of_node, "maxim,gmsl-links-types",
					 link_types, GMSL_MAX_LINKS);
	if (ret < 0) {
		dev_warn(dev, "GMSL links types not set in DT, defaulting to pin configuration\n");

		ret = regmap_read(max96751->regmap, MAX96751_TCTRL_CTRL3, &val);
		if (ret)
			return -EIO;

		max96751->gmsl_links_types[GMSL_LINK_A] = !!(val & GMSL2_A);
		max96751->gmsl_links_types[GMSL_LINK_B] = !!(val & GMSL2_B);
	} else {
		max96751->gmsl_links_types[GMSL_LINK_A] = (link_types[GMSL_LINK_A] & 0x3) - 1;
		max96751->gmsl_links_types[GMSL_LINK_B] = (link_types[GMSL_LINK_B] & 0x3) - 1;
	}

	max96751->gmsl2_dual_link = of_property_present(dev->of_node, "maxim,gmsl2-dual-link");
	if (max96751->gmsl2_dual_link &&
	    (max96751->gmsl_links_types[GMSL_LINK_A] == LINK_TYPE_GMSL1 ||
	     max96751->gmsl_links_types[GMSL_LINK_B] == LINK_TYPE_GMSL1)) {
		dev_warn(dev, "ignoring dual-link DT setting because at least one link is GMSL1\n");

		max96751->gmsl2_dual_link = false;
	}

	ret = of_property_read_s32(dev->of_node, "maxim,gmsl2-link-speed", &val);
	if (ret < 0) {
		dev_warn(dev, "GMSL2 link speed not set in DT, using pin configuration\n");

		ret = regmap_read(max96751->regmap, MAX96751_DEV_CH_CTRL, &val);
		if (ret)
			return -EIO;

		max96751->gmsl2_link_speed = val & TX_RATE_MASK;

		return 0;
	}

	if (!ret && val != 3 && val != 6) {
		dev_err(dev, "wrong GMSL speed set in DT\n");
		return -EINVAL;
	}

	max96751->gmsl2_link_speed = val / 3;

	return 0;
}

static int max96751_set_link_params(struct max96751 *max96751)
{
	struct device *dev = max96751->dev;
	unsigned int reg_val;

	/* activating dual-link */
	if (!max96751->gmsl2_dual_link)
		return 0;

	regmap_read(max96751->regmap, MAX96751_DEV_VIDEO_CAP, &reg_val);
	if (!(reg_val & DUAL_CPBL_N)) {
		dev_dbg(dev, "configuring dual-link mode\n");

		/*
		 * Set link configuration but do not reset the link just yet, this will be
		 * done by the remote deserializer device once it probes.
		 */
		regmap_update_bits(max96751->regmap, MAX96751_TCTRL_CTRL0,
				   LINK_CFG_MASK | AUTO_LINK, LINK_CFG_DUAL_LINK);
	}

	return 0;
}

static void max96751_set_gpio_pull_resistor(struct max96751 *max96751, unsigned int gpio_pin,
					    unsigned int pull_type, unsigned int pull_strength)
{
	regmap_update_bits(max96751->regmap, MAX96751_GPIO_B(gpio_pin), PULL_UPDN_SEL_MASK,
			   pull_type << PULL_UPDN_SEL_SHIFT);
	regmap_update_bits(max96751->regmap, MAX96751_GPIO_A(gpio_pin), RES_CFG,
			   pull_strength ? RES_CFG : 0);
}

static void max96751_set_gpio_direction(struct max96751 *max96751, unsigned int gpio_pin,
					unsigned int direction)
{
	regmap_update_bits(max96751->regmap, MAX96751_GPIO_A(gpio_pin), GPIO_OUT_DIS, direction);
}

static void max96751_set_gpio_gmsl_tx(struct max96751 *max96751, unsigned int gpio_pin, bool en)
{
	regmap_update_bits(max96751->regmap, MAX96751_GPIO_A(gpio_pin), GPIO_TX_EN,
			   en ? GPIO_TX_EN : 0);
}

static void max96751_set_gpio_gmsl_rx(struct max96751 *max96751, unsigned int gpio_pin, bool en)
{
	regmap_update_bits(max96751->regmap, MAX96751_GPIO_A(gpio_pin), GPIO_RX_EN,
			   en ? GPIO_RX_EN : 0);
}

static void max96751_set_gpio_rx_id(struct max96751 *max96751, unsigned int local_gpio_pin,
				    unsigned int remote_gpio_pin)
{
	regmap_update_bits(max96751->regmap, MAX96751_GPIO_C(local_gpio_pin), GPIO_RX_ID_MASK,
			   remote_gpio_pin << GPIO_RX_ID_SHIFT);
}

static void max96751_config_standalone_gpio(struct max96751 *max96751, unsigned int gpio_pin,
					    unsigned int *pin_configs)
{
	struct device *dev = max96751->dev;

	dev_dbg(dev, "config standalone gpio %d: dir = %d, pull_type = %d, strength = %d\n",
		gpio_pin, pin_configs[0], pin_configs[1], pin_configs[2]);

	max96751_set_gpio_direction(max96751, gpio_pin, pin_configs[0]);
	max96751_set_gpio_pull_resistor(max96751, gpio_pin, pin_configs[1], pin_configs[2]);
	max96751_set_gpio_gmsl_tx(max96751, gpio_pin, false);
	max96751_set_gpio_gmsl_rx(max96751, gpio_pin, false);
}

static void max96751_config_tunneled_gpio(struct max96751 *max96751, unsigned int local_gpio_pin,
					  unsigned int *pin_configs, unsigned int remote_gpio_pin)
{
	struct device *dev = max96751->dev;

	dev_dbg(dev, "config tunneled gpio %d: dir = %d, pull_type = %d, strength = %d\n",
		local_gpio_pin, pin_configs[0], pin_configs[1], pin_configs[2]);

	max96751_set_gpio_direction(max96751, local_gpio_pin, pin_configs[0]);
	max96751_set_gpio_pull_resistor(max96751, local_gpio_pin, pin_configs[1], pin_configs[2]);
	max96751_set_gpio_gmsl_tx(max96751, local_gpio_pin, pin_configs[0] ? true : false);
	max96751_set_gpio_gmsl_rx(max96751, local_gpio_pin, pin_configs[0] ? false : true);

	if (!pin_configs[0])
		max96751_set_gpio_rx_id(max96751, local_gpio_pin, remote_gpio_pin);
}

static int max96751_set_gpio_pin(struct max96751 *max96751, struct device_node *gpios_node,
				 struct device_node *pin_node)
{
	struct device *dev = max96751->dev;
	unsigned int local_gpio_pin, remote_gpio_pin;
	unsigned int pin_configs[3];
	int ret;
	struct device_node *ep, *remote_pin_node;

	ret = of_property_read_u32(pin_node, "reg", &local_gpio_pin);
	if (ret)
		return ret;

	ret = of_property_read_u32_array(pin_node, "maxim,pin_config", pin_configs, 3);
	if (ret) {
		dev_err(dev, "Bad gpio pin configuration.\n");
		return ret;
	}

	ep = of_graph_get_endpoint_by_regs(gpios_node, local_gpio_pin, 0);
	if (!ep) {
		max96751_config_standalone_gpio(max96751, local_gpio_pin, pin_configs);
		return 0;
	}

	remote_pin_node = of_graph_get_remote_port(ep);
	if (!remote_pin_node) {
		dev_err(dev, "Couldn't find corresponding remote gpio pin\n");
		of_node_put(ep);
		return -ENODEV;
	}

	of_node_put(ep);

	ret = of_property_read_u32(remote_pin_node, "reg", &remote_gpio_pin);
	if (ret) {
		of_node_put(remote_pin_node);
		return ret;
	}

	of_node_put(remote_pin_node);

	max96751_config_tunneled_gpio(max96751, local_gpio_pin, pin_configs, remote_gpio_pin);

	return 0;
}

static int max96751_set_gpios(struct max96751 *max96751)
{
	struct device *dev = max96751->dev;
	struct device_node *dev_node = dev->of_node;
	struct device_node *gpios_node, *child;
	int ret;

	/* look for a gpio-config node that contains gpios' pin configurations */
	gpios_node = of_get_child_by_name(dev_node, "gpio-config");
	if (!gpios_node) {
		dev_info(dev, "No gpios DT node found, using GPIOs defaults.\n");
		return 0;
	}

	for_each_child_of_node(gpios_node, child) {
		ret = max96751_set_gpio_pin(max96751, gpios_node, child);
		if (ret) {
			of_node_put(gpios_node);
			of_node_put(child);
			return ret;
		}
	}

	of_node_put(gpios_node);
	return 0;
}

static int max96751_recover_link_rate(void *data, unsigned int rate)
{
	struct max96751 *max96751 = data;
	unsigned int val;
	int ret;

	if ((rate != 3 && rate != 6) || max96751->gmsl_links_used != 1 ||
	    max96751->gmsl2_dual_link)
		return -EINVAL;

	ret = regmap_update_bits(max96751->regmap, MAX96751_DEV_CH_CTRL,
				 TX_RATE_MASK, (rate / 3) << TX_RATE_SHIFT);
	if (ret)
		return ret;

	/* RESET_ONESHOT requires a locked link; RESET_LINK also works unlocked. */
	ret = regmap_update_bits(max96751->regmap, MAX96751_TCTRL_CTRL0,
				 RESET_LINK, RESET_LINK);
	if (ret)
		return ret;
	ret = regmap_update_bits(max96751->regmap, MAX96751_TCTRL_CTRL0,
				 RESET_LINK, 0);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(max96751->regmap, MAX96751_TCTRL_CTRL3, val,
				       val & LOCKED, 500, 1000000);
	if (ret)
		dev_err(max96751->dev, "GMSL link failed to lock at %u Gbps: %d\n",
			rate, ret);
	else
		dev_info(max96751->dev, "GMSL link recovered at %u Gbps\n", rate);

	return ret;
}

static void max96751_finish_link_setup(void *data)
{
	struct max96751 *max96751 = data;
	unsigned int link_cfg, reg_val;
	int ret;

	if (max96751->gmsl_links_types[GMSL_LINK_A] == LINK_TYPE_GMSL2 ||
	    max96751->gmsl_links_types[GMSL_LINK_B] == LINK_TYPE_GMSL2) {
		ret = regmap_update_bits(max96751->regmap, MAX96751_DEV_CH_CTRL, TX_RATE_MASK,
					 max96751->gmsl2_link_speed << TX_RATE_SHIFT);
		if (ret) {
			dev_err(max96751->dev, "Failed to set GMSL link speed: %d\n", ret);
			return;
		}
	}

	if (max96751->gmsl_links_used == 1) {
		if (max96751->gmsl_links_types[GMSL_LINK_A] >= LINK_TYPE_GMSL1)
			link_cfg = LINK_CFG_GMSL_A;
		else
			link_cfg = LINK_CFG_GMSL_B;
	} else if (max96751->gmsl_links_used == 2)
		link_cfg = LINK_CFG_SPLITTER;
	else if (max96751->gmsl2_dual_link)
		link_cfg = LINK_CFG_DUAL_LINK;
	else {
		dev_err(max96751->dev, "No GMSL link configured\n");
		return;
	}

	/* RESET_ONESHOT is a command, so force a write even if the cache matches. */
	ret = regmap_write_bits(max96751->regmap, MAX96751_TCTRL_CTRL0,
				LINK_CFG_MASK | AUTO_LINK | RESET_ONESHOT,
				link_cfg | RESET_ONESHOT);
	if (ret) {
		dev_err(max96751->dev, "Failed to reset GMSL link: %d\n", ret);
		return;
	}

	ret = regmap_read_poll_timeout(max96751->regmap, MAX96751_TCTRL_CTRL3, reg_val,
				       reg_val & LOCKED, 500, 1000000);
	if (ret) {
		dev_err(max96751->dev, "GMSL link did not lock after reset: %d\n", ret);
		return;
	}

	max96751->link_setup_finished = true;
}

static void max96751_power_cycle(struct max96751 *max96751)
{
	gpiod_set_value_cansleep(max96751->reset, 1);
	/*
	 * Minimum time to reset the chip is 1ms but, if we have power regulators on the board that
	 * provide power to a deserializer chip, it's safer to wait a little more in order for the
	 * regulator power to go down.
	 */
	msleep(20);
	gpiod_set_value_cansleep(max96751->reset, 0);

	/*
	 * Power-up completes in approx 2-3ms, according to specifications, but I2C access is
	 * available after 3-4ms. In reality, we need to wait around 10ms to be able to communicate
	 * with the chip on I2C.
	 */
	fsleep(10000);
}

int max96751_dev_init(struct max96751 *max96751, ulong expected_dev_id)
{
	struct device *dev = max96751->dev;
	int ret;
	unsigned int reg_val;

	dev_set_drvdata(dev, max96751);

	ret = devm_regulator_get_enable_optional(dev, "v12p0");
	if (ret < 0 && ret != -ENODEV)
		return ret;

	max96751->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(max96751->reset)) {
		ret = PTR_ERR(max96751->reset);
		dev_err(dev, "Failed to get reset gpio (%d)\n", ret);
		return ret;
	}

	max96751_power_cycle(max96751);

	ret = regmap_read(max96751->regmap, MAX96751_DEV_ID, &max96751->id);
	if (ret) {
		dev_err(dev, "Failed to read device id: %d\n", ret);
		return ret;
	}

	if (max96751->id != expected_dev_id) {
		dev_err(dev, "Wrong Maxim serializer detected: id 0x%x\n",
			max96751->id);
		return -ENODEV;
	}

	ret = regmap_read(max96751->regmap, MAX96751_DEV_REV, &max96751->rev);
	if (ret) {
		dev_err(dev, "Failed to read device revision: %d\n", ret);
		return ret;
	}

	max96751->rev &= DEV_REV_MASK;

	dev_info(dev, "Found Maxim serializer with id 0x%x and rev 0x%x\n",
		 max96751->id, max96751->rev);

	ret = max96751_get_dt_gmsl_links_params(max96751);
	if (ret)
		return ret;

	/* wait for at least one GMSL link to lock with default settings*/
	ret = regmap_read_poll_timeout(max96751->regmap, MAX96751_TCTRL_CTRL3, reg_val,
				       reg_val & LOCKED, 500, 300000);
	if (ret == -ETIMEDOUT &&
	    (max96751->gmsl_links_types[GMSL_LINK_A] == LINK_TYPE_GMSL2 ||
	     max96751->gmsl_links_types[GMSL_LINK_B] == LINK_TYPE_GMSL2)) {
		/* The independently powered deserializer may retain the configured rate. */
		dev_info(dev, "Retrying GMSL lock at %u Gbps\n",
			 max96751->gmsl2_link_speed * 3);
		ret = regmap_update_bits(max96751->regmap, MAX96751_DEV_CH_CTRL,
					 TX_RATE_MASK,
					 max96751->gmsl2_link_speed << TX_RATE_SHIFT);
		if (ret)
			return ret;

		ret = regmap_update_bits(max96751->regmap, MAX96751_TCTRL_CTRL0,
					 RESET_ONESHOT, RESET_ONESHOT);
		if (ret)
			return ret;

		ret = regmap_read_poll_timeout(max96751->regmap, MAX96751_TCTRL_CTRL3,
					       reg_val, reg_val & LOCKED, 500, 300000);
	}
	if (ret < 0) {
		dev_err(max96751->dev, "%s: no GMSL link locked, MAX96751_TCTRL_CTRL3 = 0x%02x\n",
			__func__, reg_val);
		return -ENODEV;
	}

	ret = max96751_set_link_params(max96751);
	if (ret)
		return ret;

	ret = max96751_set_gpios(max96751);
	if (ret)
		return ret;

	ret = maxim_serdes_chain_register_local(dev, max96751->gmsl_links_used,
						max96751_finish_link_setup, max96751);
	if (ret)
		return ret;
	ret = maxim_serdes_chain_register_rate_handler(dev, max96751_recover_link_rate,
						       max96751);
	if (ret)
		return ret;

	devm_mfd_add_devices(max96751->dev, PLATFORM_DEVID_AUTO, max96751_mfd_cells,
			     ARRAY_SIZE(max96751_mfd_cells),
			     NULL, 0, NULL);
	return 0;
}
EXPORT_SYMBOL_GPL(max96751_dev_init);

MODULE_DESCRIPTION("MAX96751 core MFD driver");
MODULE_AUTHOR("Ray Chang <ray.chang@technexion.com>");
MODULE_LICENSE("GPL v2");
