/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * TechNexion panel MCU register interface
 * Copyright 2022 NXP
 * Copyright 2024 Ideas on Board Oy
 */
#ifndef __MFD_TN_PANEL_MCU_H_
#define __MFD_TN_PANEL_MCU_H_

#include <linux/bits.h>
#include <linux/notifier.h>
#include <linux/mutex.h>

#define TN_PANEL_MCU_ID			0x00
#define TN_PANEL_MCU_INT_STATUS		0x01
#define		TN_PANEL_MCU_OVRFLOW_INT		BIT(2)
#define		TN_PANEL_MCU_EVENT_INT		BIT(0)
#define TN_PANEL_MCU_STATUS			0x02
#define		TN_PANEL_MCU_EC_MASK			GENMASK(4, 0)
#define TN_PANEL_MCU_FIFO_1			0x03
#define		TN_PANEL_MCU_EVENT_ACTIVE_MASK	BIT(7)
#define		TN_PANEL_MCU_EVENT_CODE_MASK		GENMASK(6, 0)
#define TN_PANEL_MCU_FIFO_16			0x12
#define		TN_PANEL_MCU_EV_MAX			(TN_PANEL_MCU_FIFO_16 - TN_PANEL_MCU_FIFO_1 + 1)
#define TN_PANEL_MCU_GPI_STATUS_A		0x15
#define TN_PANEL_MCU_GPI_STATUS_B		0x16
#define TN_PANEL_MCU_GPI_INT_LEVEL_A		0x1b
#define TN_PANEL_MCU_GPI_EVENT_EN_A		0x1d
#define TN_PANEL_MCU_GPO_DATA_OUT_A		0x23
#define TN_PANEL_MCU_GPIO_DIRECTION_A	0x27
#define TN_PANEL_MCU_PWM_OFFT_LOW		0x2f
#define TN_PANEL_MCU_PWM_ONT_LOW		0x31
#define TN_PANEL_MCU_PWM_CFG			0x33
#define		TN_PANEL_MCU_PWM_IN_AND		BIT(2)
#define		TN_PANEL_MCU_PWM_MODE		BIT(1)
#define		TN_PANEL_MCU_PWM_EN			BIT(0)
#define TN_PANEL_MCU_POLL_PTIME_CFG		0x37
#define TN_PANEL_MCU_PIN_CONFIG_A		0x38
#define TN_PANEL_MCU_PIN_CONFIG_C		0x3a
#define		TN_PANEL_MCU_R3_EXTEND_CFG_GPIO4	(0U << 2)
#define		TN_PANEL_MCU_R3_EXTEND_CFG_PWM_OUT	(2U << 2)
#define		TN_PANEL_MCU_R3_EXTEND_CFG_MASK	GENMASK(3, 2)
#define TN_PANEL_MCU_GENERAL_CFG		0x3b
#define		TN_PANEL_MCU_OSC_EN			BIT(7)
#define		TN_PANEL_MCU_OSC_FREQ_500KHZ		(3U << 5)
#define		TN_PANEL_MCU_INT_CFG			BIT(1)
#define TN_PANEL_MCU_INT_EN			0x3c
#define		TN_PANEL_MCU_OVRFLOW_IEN		BIT(2)
#define		TN_PANEL_MCU_EVENT_IEN		BIT(0)
#define TN_PANEL_MCU_MAX_REG			TN_PANEL_MCU_INT_EN
#define TN_PANEL_MCU_PIN_MAX			4
#define TN_PANEL_MCU_GPI_EVENT_START		37
#define TN_PANEL_MCU_GPI_EVENT_END		(TN_PANEL_MCU_GPI_EVENT_START + \
					 TN_PANEL_MCU_PIN_MAX - 1)
#define TN_PANEL_MCU_PWM_OUT			3

struct device;
struct regmap;
struct gpio_desc;

struct tn_panel_mcu_dev {
	struct device *dev;
	struct regmap *regmap;
	struct blocking_notifier_head event_notifier;
	unsigned long *pin_usage;
	int irq;
	struct gpio_desc *nmi_gpio;
	struct gpio_desc *reset_gpio;
	struct mutex mode_lock;
	u32 reset_assert_us;
	u32 reset_post_assert_us;
	bool bsl_mode;
	bool suspended;
};

#endif
