// SPDX-License-Identifier: GPL-2.0-only
/*
 * TechNexion panel MCU PWM driver
 *
 * Copyright 2022 NXP
 * Copyright 2024 Ideas on Board Oy
 *
 * Limitations:
 * - The .apply() operation executes atomically, but may not wait for the
 *   period to complete (this is not documented and would need to be tested).
 * - Disabling the PWM drives the output pin to a low level immediately.
 * - The hardware can only generate normal polarity output.
 */

#include <asm/byteorder.h>

#include <linux/device.h>
#include <linux/err.h>
#include <linux/math64.h>
#include <linux/mfd/tn-panel-mcu.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/regmap.h>
#include <linux/time.h>
#include <linux/delay.h>
#include <linux/types.h>

#define TN_PANEL_MCU_PWM_CHAN_NUM		1

#define TN_PANEL_MCU_PWM_OSC_FREQ_HZ		1000000U
#define TN_PANEL_MCU_PWM_MIN_PERIOD_NS	(2ULL * NSEC_PER_SEC / TN_PANEL_MCU_PWM_OSC_FREQ_HZ)
#define TN_PANEL_MCU_PWM_MAX_PERIOD_NS	(2ULL * 0xffff * NSEC_PER_SEC / TN_PANEL_MCU_PWM_OSC_FREQ_HZ)

struct tn_panel_mcu_pwm_chip {
	unsigned int pwm_cfg;
	unsigned int pwm_offt_low;
	unsigned int pwm_ont_low;
};

struct tn_panel_mcu_pwm {
	const struct tn_panel_mcu_pwm_chip *info;
	struct regmap *regmap;
	unsigned int ext_cfg;
};

static int pwm_tn_panel_mcu_request(struct pwm_chip *chip, struct pwm_device *pwm)
{
	struct tn_panel_mcu_pwm *tn_panel_mcu_pwm = pwmchip_get_drvdata(chip);

	/* Configure the R3 pin as PWM output. */
	return regmap_update_bits(tn_panel_mcu_pwm->regmap, tn_panel_mcu_pwm->ext_cfg,
				  TN_PANEL_MCU_R3_EXTEND_CFG_MASK,
				  TN_PANEL_MCU_R3_EXTEND_CFG_PWM_OUT);
}

static void pwm_tn_panel_mcu_free(struct pwm_chip *chip, struct pwm_device *pwm)
{
	struct tn_panel_mcu_pwm *tn_panel_mcu_pwm = pwmchip_get_drvdata(chip);

	regmap_update_bits(tn_panel_mcu_pwm->regmap, tn_panel_mcu_pwm->ext_cfg,
			   TN_PANEL_MCU_R3_EXTEND_CFG_MASK,
			   TN_PANEL_MCU_R3_EXTEND_CFG_GPIO4);
}

static int pwm_tn_panel_mcu_apply(struct pwm_chip *chip,
			     struct pwm_device *pwm,
			     const struct pwm_state *state)
{
	struct tn_panel_mcu_pwm *tn_panel_mcu_pwm = pwmchip_get_drvdata(chip);
	const struct tn_panel_mcu_pwm_chip *info = tn_panel_mcu_pwm->info;
	struct regmap *regmap = tn_panel_mcu_pwm->regmap;
	u64 period, duty_cycle;
	u32 on, off;
	__le16 val;
	int ret;

	if (!state->enabled)
		return regmap_clear_bits(regmap, info->pwm_cfg, TN_PANEL_MCU_PWM_EN);

	if (state->polarity != PWM_POLARITY_NORMAL)
		return -EINVAL;

	if (state->period < TN_PANEL_MCU_PWM_MIN_PERIOD_NS)
		return -EINVAL;

	period = min(state->period, TN_PANEL_MCU_PWM_MAX_PERIOD_NS);
	duty_cycle = min(state->duty_cycle, period);
	msleep(100);

	/*
	 * Compute the on and off time. As the internal oscillator frequency is
	 * 1MHz, the calculation can be simplified without loss of precision.
	 */
	on = div_u64(duty_cycle, NSEC_PER_SEC / TN_PANEL_MCU_PWM_OSC_FREQ_HZ);
	off = div_u64(period, NSEC_PER_SEC / TN_PANEL_MCU_PWM_OSC_FREQ_HZ) - on;

	if (on > 0xffff || off > 0xffff)
		return -EINVAL;

	val = cpu_to_le16(off);
	ret = regmap_bulk_write(regmap, info->pwm_offt_low, &val, 2);
	if (ret)
		return ret;

	val = cpu_to_le16(on);
	ret = regmap_bulk_write(regmap, info->pwm_ont_low, &val, 2);
	if (ret)
		return ret;

	/* Enable PWM in continuous mode and no external AND'ing. */
	ret = regmap_update_bits(regmap, info->pwm_cfg,
				 TN_PANEL_MCU_PWM_IN_AND | TN_PANEL_MCU_PWM_MODE |
				 TN_PANEL_MCU_PWM_EN, TN_PANEL_MCU_PWM_EN);
	if (ret)
		return ret;

	return regmap_set_bits(regmap, info->pwm_cfg, TN_PANEL_MCU_PWM_EN);
}

static int pwm_tn_panel_mcu_get_state(struct pwm_chip *chip,
				 struct pwm_device *pwm,
				 struct pwm_state *state)
{
	struct tn_panel_mcu_pwm *tn_panel_mcu_pwm = pwmchip_get_drvdata(chip);
	const struct tn_panel_mcu_pwm_chip *info = tn_panel_mcu_pwm->info;
	struct regmap *regmap = tn_panel_mcu_pwm->regmap;
	unsigned int on, off;
	unsigned int val;
	__le16 on_off;
	int ret;

	ret = regmap_bulk_read(regmap, info->pwm_offt_low, &on_off, 2);
	if (ret)
		return ret;
	off = le16_to_cpu(on_off);

	ret = regmap_bulk_read(regmap, info->pwm_ont_low, &on_off, 2);
	if (ret)
		return ret;
	on = le16_to_cpu(on_off);

	state->duty_cycle = on * (NSEC_PER_SEC / TN_PANEL_MCU_PWM_OSC_FREQ_HZ);
	state->period = (on + off) * (NSEC_PER_SEC / TN_PANEL_MCU_PWM_OSC_FREQ_HZ);

	state->polarity = PWM_POLARITY_NORMAL;

	ret = regmap_read(regmap, info->pwm_cfg, &val);
	if (ret)
		return ret;
	state->enabled = !!(val & TN_PANEL_MCU_PWM_EN);

	return 0;
}

static const struct pwm_ops tn_panel_mcu_pwm_ops = {
	.request = pwm_tn_panel_mcu_request,
	.free = pwm_tn_panel_mcu_free,
	.apply = pwm_tn_panel_mcu_apply,
	.get_state = pwm_tn_panel_mcu_get_state,
};

static int tn_panel_mcu_pwm_probe(struct platform_device *pdev)
{
	const struct platform_device_id *id = platform_get_device_id(pdev);
	struct device *dev = &pdev->dev;
	struct tn_panel_mcu_dev *tn_panel_mcu = dev_get_drvdata(dev->parent);
	struct tn_panel_mcu_pwm *tn_panel_mcu_pwm;
	struct pwm_chip *chip;
	int ret;

	chip = devm_pwmchip_alloc(dev, TN_PANEL_MCU_PWM_CHAN_NUM,
				  sizeof(*tn_panel_mcu_pwm));
	if (IS_ERR(chip))
		return PTR_ERR(chip);

	tn_panel_mcu_pwm = pwmchip_get_drvdata(chip);
	tn_panel_mcu_pwm->regmap = tn_panel_mcu->regmap;
	tn_panel_mcu_pwm->ext_cfg = TN_PANEL_MCU_PIN_CONFIG_C;

	tn_panel_mcu_pwm->info = (const struct tn_panel_mcu_pwm_chip *)id->driver_data;
	if (!tn_panel_mcu_pwm->info)
		return -ENODEV;

	device_set_of_node_from_dev(dev, dev->parent);

	chip->ops = &tn_panel_mcu_pwm_ops;

	ret = devm_pwmchip_add(dev, chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add PWM chip\n");

	return 0;
}

static const struct tn_panel_mcu_pwm_chip tn_panel_mcu_pwm_chip_info = {
	.pwm_cfg = TN_PANEL_MCU_PWM_CFG,
	.pwm_offt_low = TN_PANEL_MCU_PWM_OFFT_LOW,
	.pwm_ont_low = TN_PANEL_MCU_PWM_ONT_LOW,
};

static const struct platform_device_id tn_panel_mcu_pwm_id_table[] = {
	{ "tn-panel-mcu-pwm", (kernel_ulong_t)&tn_panel_mcu_pwm_chip_info },
	{ /* Sentinel */ }
};
MODULE_DEVICE_TABLE(platform, tn_panel_mcu_pwm_id_table);

static struct platform_driver tn_panel_mcu_pwm_driver = {
	.driver	= {
		.name = "tn-panel-mcu-pwm",
	},
	.probe = tn_panel_mcu_pwm_probe,
	.id_table = tn_panel_mcu_pwm_id_table,
};
module_platform_driver(tn_panel_mcu_pwm_driver);

MODULE_AUTHOR("Xiaoning Wang <xiaoning.wang@nxp.com>");
MODULE_DESCRIPTION("TN_PANEL_MCU PWM Driver");
MODULE_LICENSE("GPL");
