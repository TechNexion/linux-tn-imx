// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright 2026 TechNexion Ltd.
 */

#ifndef _MAX96751_H_
#define _MAX96751_H_

/* DEV */
#define MAX96751_DEV_ADDR					  0x0000
#define   CFG_BLOCK						  BIT(0)
#define   DEV_ADDR_MASK						  GENMASK(7, 1)
#define   DEV_ADDR_SHIFT					  1
#define MAX96751_DEV_CH_CTRL					  0x0001
#define   RX_RATE_MASK						  GENMASK(1, 0)
#define   RX_RATE_SHIFT						  0
#define   TX_RATE_MASK						  GENMASK(3, 2)
#define   TX_RATE_SHIFT						  2
#define   IIC_1_EN						  BIT(4)
#define   IIC_2_EN						  BIT(5)
#define   HDMI_AUTOS						  BIT(7)
#define MAX96751_DEV_PIPE_EN					  0x0002
#define   AUD_TX_EN_X						  BIT(2)
#define   AUD_TX_EN_Y						  BIT(3)
#define   DIS_REM_CC						  BIT(4)
#define   DIS_LOCAL_CC						  BIT(5)
#define   AUD_RX_SRC						  BIT(7)
#define MAX96751_DEV_UART_CFG					  0x0003
#define   RCLKSEL_MASK						  GENMASK(1, 0)
#define   RCLKSEL_SHIFT						  0
#define   UART_1_EN						  BIT(2)
#define   UART_2_EN						  BIT(3)
#define   I2CSEL						  BIT(4)
#define   RCLKEN						  BIT(5)
#define MAX96751_DEV_LF_STATUS1					  0x0004
#define   LF_0_MASK						  GENMASK(1, 0)
#define   LF_0_SHIFT						  0
#define   LF_1_MASK						  GENMASK(3, 2)
#define   LF_1_SHIFT						  2
#define   PU_LF0						  BIT(4)
#define   PU_LF1						  BIT(5)
#define   LF_0_M						  BIT(6)
#define   LF_1_M						  BIT(7)
#define MAX96751_DEV_LF_STATUS2					  0x0005
#define   LF_2_MASK						  GENMASK(1, 0)
#define   LF_2_SHIFT						  0
#define   LF_3_MASK						  GENMASK(3, 2)
#define   LF_3_SHIFT						  2
#define   PU_LF2						  BIT(4)
#define   PU_LF3						  BIT(5)
#define   LF_2_M						  BIT(6)
#define   LF_3_M						  BIT(7)
#define MAX96751_DEV_ID						  0x000d
#define MAX96751_DEV_REV					  0x000e
#define   DEV_REV_MASK						  GENMASK(3, 0)
#define MAX96751_DEV_VIDEO_CAP					  0x000f
#define   SPLTR_CPBL_N						  BIT(1)
#define   DUAL_CPBL_N						  BIT(2)
#define   DV_CPBL_N						  BIT(3)
#define   SPEED_CPBL_MASK					  GENMASK(5, 4)
#define   SPEED_CPBL_SHIFT					  4
#define MAX96751_IO_CHK1					  0x0039
#define MAX96751_IO_CHK2					  0x003a
#define   PIN_DRV_EN_2_MASK					  GENMASK(5, 0)
#define   PIN_DRV_SEL						  BIT(7)
#define MAX96751_IO_CHK4					  0x003c
#define MAX96751_IO_CHK5					  0x003d
#define   PIN_IN_2_MASK						  GENMASK(5, 0)
#define MAX96751_EDID_BLOCK(i)				  	  (0x2e00 + (i))

/* TCTRL */
#define MAX96751_TCTRL_PWR0					  0x0008
#define   CMP_STATUS_MASK					  GENMASK(4, 0)
#define   CMP_STATUS_SHIFT					  0
#define   VDDBAD_STATUS_MASK					  GENMASK(7, 5)
#define   VDDBAD_STATUS_SHIFT					  5
#define MAX96751_TCTRL_PWR4					  0x000c
#define   WAKE_EN_A						  BIT(4)
#define   DIS_LOCAL_WAKE					  BIT(6)
#define MAX96751_TCTRL_CTRL0					  0x0010
#define   LINK_CFG_MASK						  GENMASK(1, 0)
#define   LINK_CFG_SHIFT					  0
#define   LINK_CFG_DUAL_LINK					  FIELD_PREP(LINK_CFG_MASK, 0)
#define   LINK_CFG_GMSL_A					  FIELD_PREP(LINK_CFG_MASK, 1)
#define   LINK_CFG_GMSL_B					  FIELD_PREP(LINK_CFG_MASK, 2)
#define   LINK_CFG_SPLITTER					  FIELD_PREP(LINK_CFG_MASK, 3)
#define   SLEEP							  BIT(3)
#define   AUTO_LINK						  BIT(4)
#define   RESET_ONESHOT						  BIT(5)
#define   RESET_LINK						  BIT(6)
#define   RESET_ALL						  BIT(7)
#define MAX96751_TCTRL_CTRL1					  0x0011
#define   CXTP_A						  BIT(0)
#define   CXTP_B						  BIT(4)
#define MAX96751_TCTRL_CTRL3					  0x0013
#define   CMU_LOCKED						  BIT(1)
#define   ERROR							  BIT(2)
#define   LOCKED						  BIT(3)
#define   LINK_MODE_MASK					  GENMASK(5, 4)
#define   LINK_MODE_SHIFT					  4
#define   GMSL2_DUAL						  FIELD_PREP(LINK_MODE_MASK, 0)
#define   GMSL2_A						  FIELD_PREP(LINK_MODE_MASK, 1)
#define   GMSL2_B						  FIELD_PREP(LINK_MODE_MASK, 2)
#define   GMSL2_SPLITTER					  FIELD_PREP(LINK_MODE_MASK, 3)
#define MAX96751_TCTRL_INTR0					  0x0018
#define   DEC_ERR_THR_MASK					  GENMASK(2, 0)
#define   DEC_ERR_THR_SHIFT					  0
#define   AUTO_ERR_RST_EN					  BIT(4)
#define MAX96751_TCTRL_INTR1					  0x0019
#define   PKT_CNT_THR_MASK					  GENMASK(2, 0)
#define   PKT_CNT_THR_SHIFT					  0
#define   AUTO_CNT_RST_EN					  BIT(4)
#define   PKT_CNT_EXP_MASK					  GENMASK(7, 4)
#define   PKT_CNT_EXP_SHIFT					  4
#define MAX96751_TCTRL_INTR2					  0x001a
#define   DEC_ERR_OEN_A						  BIT(0)
#define   DEC_ERR_OEN_B						  BIT(1)
#define   IDLE_ERR_OEN						  BIT(2)
#define   LFLT_INT_OEN						  BIT(3)
#define   HDMI_INT_OEN						  BIT(4)
#define   REM_ERR_OEN						  BIT(5)
#define MAX96751_TCTRL_INTR3					  0x001b
#define   DEC_ERR_FLAG_A					  BIT(0)
#define   DEC_ERR_FLAG_B					  BIT(1)
#define   IDLE_ERR_FLAG						  BIT(2)
#define   LFLT_INT_FLAG						  BIT(3)
#define   HDMI_INT_T						  BIT(4)
#define   REM_ERR_FLAG						  BIT(5)
#define MAX96751_TCTRL_INTR4					  0x001c
#define   WM_ERR_OEN						  BIT(0)
#define   PKT_CNT_OEN						  BIT(1)
#define   RT_CNT_OEN						  BIT(2)
#define   MAX_RT_OEN						  BIT(3)
#define   MEM_INT_ERR_OEN					  BIT(5)
#define MAX96751_TCTRL_INTR5					  0x001d
#define   WM_ERR_FLAG						  BIT(0)
#define   PKT_CNT_FLAG						  BIT(1)
#define   RT_CNT_FLAG						  BIT(2)
#define   MAX_RT_FLAG						  BIT(3)
#define   MEM_INT_ERR_FLAG					  BIT(5)
#define MAX96751_TCTRL_INTR6					  0x001e
#define   VDDBAD_INT_OEN					  BIT(0)
#define   APRBS_ERR_OEN						  BIT(1)
#define   VDDCMP_INT_OEN					  BIT(4)
#define MAX96751_TCTRL_INTR7					  0x001f
#define   VDDBAD_INT_FLAG					  BIT(0)
#define   APRBS_ERR_FLAG					  BIT(1)
#define   VDDCMP_INT_FLAG					  BIT(4)
#define MAX96751_TCTRL_INTR8					  0x0020
#define   ERR_TX_ID_MASK					  GENMASK(4, 0)
#define   ERR_TX_ID_SHIFT					  0
#define   ERR_TX_EN						  BIT(7)
#define MAX96751_TCTRL_INTR9					  0x0021
#define   ERR_RX_ID_MASK					  GENMASK(4, 0)
#define   ERR_RX_ID_SHIFT					  0
#define   ERR_RX_EN						  BIT(7)
#define MAX96751_TCTRL_CNT0					  0x0022
#define MAX96751_TCTRL_CNT1					  0x0023
#define MAX96751_TCTRL_CNT2					  0x0024
#define MAX96751_TCTRL_CNT3					  0x0025

/* GMSL */
#define MAX96751_GMSL_TX1					  0x0029
#define   ERRG_EN_A						  BIT(4)
#define   ERRG_EN_B						  BIT(5)
#define   LINK_PRBS_GEN						  BIT(7)
#define MAX96751_GMSL_TX2					  0x002a
#define   ERRG_PER						  BIT(0)
#define   ERRG_BURST_MASK					  GENMASK(3, 1)
#define   ERRG_BURST_SHIFT					  1
#define   ERRG_RATE_MASK					  GENMASK(5, 4)
#define   ERRG_RATE_SHIFT					  4
#define   ERRG_CNT_MASK						  GENMASK(7, 6)
#define   ERRG_CNT_SHIFT					  6
#define MAX96751_GMSL_TX3					  0x002b
#define   TIMEOUT_MASK						  GENMASK(2, 0)
#define   TIMEOUT_SHIFT						  0
#define MAX96751_GMSL_RX0					  0x002c
#define   PKT_CNT_SEL_MASK					  GENMASK(3, 0)
#define   PKT_CNT_SEL_SHIFT					  0
#define   PKT_CNT_LBW_MASK					  GENMASK(7, 6)
#define   PKT_CNT_LBW_SHIFT					  6
#define MAX96751_GMSL_GPIOA					  0x0030
#define   GPIO_FWD_CDLY_MASK					  GENMASK(5, 0)
#define   GPIO_FWD_CDLY_SHIFT					  0
#define   GPIO_RX_FAST_BIDIR_EN					  BIT(7)
#define MAX96751_GMSL_GPIOB					  0x0031
#define   GPIO_REV_CDLY_MASK					  GENMASK(5, 0)
#define   GPIO_REV_CDLY_SHIFT					  0
#define   GPIO_TX_WNDW_MASK					  GENMASK(7, 6)
#define   GPIO_TX_WNDW_SHIFT					  6

/* CC */
#define MAX96751_CC_I2C_0					  0x0040
#define   SLV_TO_MASK						  GENMASK(2, 0)
#define   SLV_TO_SHIFT						  0
#define   SLV_SH_MASK						  GENMASK(5, 4)
#define   SLV_SH_SHIFT						  4
#define MAX96751_CC_I2C_1					  0x0041
#define   MST_TO_MASK						  GENMASK(2, 0)
#define   MST_TO_SHIFT						  0
#define   MST_BT_MASK						  GENMASK(6, 4)
#define   MST_BT_SHIFT						  4
#define MAX96751_CC_I2C_2					  0x0042
#define   SRC_A_MASK						  GENMASK(7, 1)
#define   SRC_A_SHIFT						  1
#define MAX96751_CC_I2C_3					  0x0043
#define   DST_A_MASK						  GENMASK(7, 1)
#define   DST_A_SHIFT						  1
#define MAX96751_CC_I2C_4					  0x0044
#define   SRC_B_MASK						  GENMASK(7, 1)
#define   SRC_B_SHIFT						  1
#define MAX96751_CC_I2C_5					  0x0045
#define   DST_B_MASK						  GENMASK(7, 1)
#define   DST_B_SHIFT						  1
#define MAX96751_CC_I2C_6					  0x0046
#define   I2C_SRC_CNT_MASK					  GENMASK(2, 0)
#define   I2C_SRC_CNT_SHIFT					  0
#define   I2C_AUTO_CFG						  BIT(3)
#define MAX96751_CC_I2C_7					  0x0047
#define   REM_ACK_RECVED					  BIT(0)
#define   REM_ACK_ACKED						  BIT(1)
#define   I2C_TIMED_OUT						  BIT(2)
#define   UART_TX_OVERFLOW					  BIT(6)
#define   UART_RX_OVERFLOW					  BIT(7)
#define MAX96751_CC_UART_0					  0x0048
#define   BYPASS_EN						  BIT(0)
#define   BYPASS_TO_MASK					  GENMASK(2, 1)
#define   BYPASS_TO_SHIFT					  1
#define   BYPASS_DIS_PAR					  BIT(3)
#define   LOC_MS_EN						  BIT(4)
#define   REM_MS_EN						  BIT(5)
#define   ARB_TO_LEN_MASK					  GENMASK(7, 6)
#define   ARB_TO_LEN_SHIFT					  6
#define MAX96751_CC_BITLEN_LSB					  0x0049
#define MAX96751_CC_UART_2					  0x004a
#define   BITLEN_MSB_MASK					  GENMASK(5, 0)
#define   BITLEN_MSB_SHIFT					  0
#define   OUT_DELAY_MASK					  GENMASK(7, 6)
#define   OUT_DELAY_SHIFT					  6
#define MAX96751_CC_I2C_PT_0					  0x004c
#define   SLV_TO_PT_MASK					  GENMASK(2, 0)
#define   SLV_TO_PT_SHIFT					  0
#define   SLV_SH_PT_MASK					  GENMASK(5, 4)
#define   SLV_SH_PT_SHIFT					  4
#define MAX96751_CC_I2C_PT_2					  0x004e
#define   REM_ACK_RECVED_1					  BIT(0)
#define   REM_ACK_ACKED_1					  BIT(1)
#define   I2C_TIMED_OUT_1					  BIT(2)
#define   XOVER_EN_1						  BIT(3)
#define   REM_ACK_RECVED_2					  BIT(4)
#define   REM_ACK_ACKED_2					  BIT(5)
#define   I2C_TIMED_OUT_2					  BIT(6)
#define   XOVER_EN_2						  BIT(7)
#define MAX96751_CC_UART_PT_0					  0x004f
#define   UART_TX_OVERFLOW_1					  BIT(0)
#define   UART_RX_OVERFLOW_1					  BIT(1)
#define   DIS_PAR_1						  BIT(2)
#define   BITLEN_MAN_CFG_1					  BIT(3)
#define   UART_TX_OVERFLOW_2					  BIT(4)
#define   UART_RX_OVERFLOW_2					  BIT(5)
#define   DIS_PAR_2						  BIT(6)
#define   BITLEN_MAN_CFG_2					  BIT(7)

/* CFGV_VIDEO: pipelines X -> 0, Y -> 1 */
#define MAX96751_CFGV_VIDEO_TX0(p)				  (0x0050 + (p) * 4)
#define   VID_PRIO_CFG_MASK					  GENMASK(1, 0)
#define   VID_PRIO_CFG_SHIFT					  0
#define   VID_PRIO_VAL_MASK					  GENMASK(3, 2)
#define   VID_PRIO_VAL_SHIFT					  2
#define   VID_TX_CRC_EN						  BIT(7)
#define MAX96751_CFGV_VIDEO_TX1(p)				  (0x0051 + (p) * 4)
#define   VID_BW_VAL_MASK					  GENMASK(5, 0)
#define   VID_BW_VAL_SHIFT					  0
#define   VID_BW_MULT_MASK					  GENMASK(7, 6)
#define   VID_BW_MULT_SHIFT					  6
#define MAX96751_CFGV_VIDEO_TX3(p)				  (0x0053 + (p) * 4)
#define   VID_TX_STR_SEL_MASK					  GENMASK(1, 0)
#define   VID_TX_STR_SEL_SHIFT					  0
#define   VID_TX_SPLT_MASK_A					  BIT(4)
#define   VID_TX_SPLT_MASK_B					  BIT(5)

/* CFGA_AUDIO: channels X -> 0, Y -> 1 */
#define MAX96751_CFGA_AUDIO_TR0(ch)				  (0x0060 + (ch) * 8)
#define   AUD_PRIO_CFG_MASK					  GENMASK(1, 0)
#define   AUD_PRIO_CFG_SHIFT					  0
#define   AUD_PRIO_VAL_MASK					  GENMASK(3, 2)
#define   AUD_PRIO_VAL_SHIFT					  2
#define   AUD_RX_CRC_EN						  BIT(6)
#define   AUD_TX_CRC_EN						  BIT(7)
#define MAX96751_CFGA_AUDIO_TR1(ch)				  (0x0061 + (ch) * 8)
#define   AUD_BW_VAL_MASK					  GENMASK(5, 0)
#define   AUD_BW_VAL_SHIFT					  0
#define   AUD_BW_MULT_MASK					  GENMASK(7, 6)
#define   AUD_BW_MULT_SHIFT					  6
#define MAX96751_CFGA_AUDIO_TR3(ch)				  (0x0063 + (ch) * 8)
#define   AUD_TX_SRC_ID_MASK					  GENMASK(2, 0)
#define   AUD_TX_SRC_ID_SHIFT					  0
#define   AUD_TX_SPLT_MASK_A					  BIT(4)
#define   AUD_TX_SPLT_MASK_B					  BIT(5)
#define MAX96751_CFGA_AUDIO_RX_SRC_SEL(ch)			  (0x0064 + (ch) * 8)
#define MAX96751_CFGA_AUDIO_ARQ0(ch)				  (0x0065 + (ch) * 8)
#define   AUD_DIS_DBL_ACK_RETX					  BIT(2)
#define   AUD_ARQ_EN						  BIT(3)
#define   AUD_ACK_SRC_ID					  BIT(4)
#define   AUD_MATCH_SRC_ID					  BIT(5)
#define   AUD_ACK_CNT						  BIT(6)
#define   AUD_ARQ_AUTO_CFG					  BIT(7)
#define MAX96751_CFGA_AUDIO_ARQ1(ch)				  (0x0066 + (ch) * 8)
#define   AUD_RT_CNT_OEN					  BIT(0)
#define   AUD_MAX_RT_ERR_OEN					  BIT(1)
#define   AUD_MAX_RT_MASK					  GENMASK(6, 4)
#define   AUD_MAX_RT_SHIFT					  4
#define MAX96751_CFGA_AUDIO_ARQ2(ch)				  (0x0067 + (ch) * 8)
#define   AUD_RT_CNT_MASK					  GENMASK(6, 0)
#define   AUD_RT_CNT_SHIFT					  0
#define   AUD_MAX_RT_ERR					  BIT(7)

/* CFGI_INFOFR */
#define MAX96751_CFGI_INFOFR_TR0				  0x0070
#define   INFOFR_PRIO_CFG_MASK					  GENMASK(1, 0)
#define   INFOFR_PRIO_CFG_SHIFT					  0
#define   INFOFR_PRIO_VAL_MASK					  GENMASK(3, 2)
#define   INFOFR_PRIO_VAL_SHIFT					  2
#define   INFOFR_RX_CRC_EN					  BIT(6)
#define   INFOFR_TX_CRC_EN					  BIT(7)
#define MAX96751_CFGI_INFOFR_TR1				  0x0071
#define   INFOFR_BW_VAL_MASK					  GENMASK(5, 0)
#define   INFOFR_BW_VAL_SHIFT					  0
#define   INFOFR_BW_MULT_MASK					  GENMASK(7, 6)
#define   INFOFR_BW_MULT_SHIFT					  6
#define MAX96751_CFGI_INFOFR_TR3				  0x0073
#define   INFOFR_TX_SRC_ID_MASK					  GENMASK(2, 0)
#define   INFOFR_TX_SRC_ID_SHIFT				  0
#define   INFOFR_TX_SPLT_MASK_A					  BIT(4)
#define   INFOFR_TX_SPLT_MASK_B					  BIT(5)
#define MAX96751_CFGI_INFOFR_RX_SRC_SEL				  0x0074

/* CFGL_SPI */
#define MAX96751_CFGL_SPI_TR0					  0x0078
#define   SPI_PRIO_CFG_MASK					  GENMASK(1, 0)
#define   SPI_PRIO_CFG_SHIFT					  0
#define   SPI_PRIO_VAL_MASK					  GENMASK(3, 2)
#define   SPI_PRIO_VAL_SHIFT					  2
#define   SPI_RX_CRC_EN						  BIT(6)
#define   SPI_TX_CRC_EN						  BIT(7)
#define MAX96751_CFGL_SPI_TR1					  0x0079
#define   SPI_BW_VAL_MASK					  GENMASK(5, 0)
#define   SPI_BW_VAL_SHIFT					  0
#define   SPI_BW_MULT_MASK					  GENMASK(7, 6)
#define   SPI_BW_MULT_SHIFT					  6
#define MAX96751_CFGL_SPI_TR3					  0x007b
#define   SPI_TX_SRC_ID_MASK					  GENMASK(2, 0)
#define   SPI_TX_SRC_ID_SHIFT					  0
#define   SPI_TX_SPLT_MASK_A					  BIT(4)
#define   SPI_TX_SPLT_MASK_B					  BIT(5)
#define MAX96751_CFGL_SPI_RX_SRC_SEL				  0x007c
#define MAX96751_CFGL_SPI_ARQ0					  0x007d
#define   SPI_ARQ_EN						  BIT(3)
#define   SPI_ACK_SRC_ID					  BIT(4)
#define   SPI_MATCH_SRC_ID					  BIT(5)
#define   SPI_ACK_CNT						  BIT(6)
#define   SPI_ARQ_AUTO_CFG					  BIT(7)
#define MAX96751_CFGL_SPI_ARQ1					  0x007e
#define   SPI_RT_CNT_OEN					  BIT(0)
#define   SPI_MAX_RT_ERR_OEN					  BIT(1)
#define   SPI_MAX_RT_MASK					  GENMASK(6, 4)
#define   SPI_MAX_RT_SHIFT					  4
#define MAX96751_CFGL_SPI_ARQ2					  0x007f
#define   SPI_RT_CNT_MASK					  GENMASK(6, 0)
#define   SPI_RT_CNT_SHIFT					  0
#define   SPI_MAX_RT_ERR					  BIT(7)

/* CFGC_CC */
#define MAX96751_CFGC_CC_TR0					  0x0080
#define   CC_PRIO_CFG_MASK					  GENMASK(1, 0)
#define   CC_PRIO_CFG_SHIFT					  0
#define   CC_PRIO_VAL_MASK					  GENMASK(3, 2)
#define   CC_PRIO_VAL_SHIFT					  2
#define   CC_RX_CRC_EN						  BIT(6)
#define   CC_TX_CRC_EN						  BIT(7)
#define MAX96751_CFGC_CC_TR1					  0x0081
#define   CC_BW_VAL_MASK					  GENMASK(5, 0)
#define   CC_BW_VAL_SHIFT					  0
#define   CC_BW_MULT_MASK					  GENMASK(7, 6)
#define   CC_BW_MULT_SHIFT					  6
#define MAX96751_CFGC_CC_TR3					  0x0083
#define   CC_TX_SRC_ID_MASK					  GENMASK(2, 0)
#define   CC_TX_SRC_ID_SHIFT					  0
#define   CC_TX_SPLT_MASK_A					  BIT(4)
#define   CC_TX_SPLT_MASK_B					  BIT(5)
#define MAX96751_CFGC_CC_RX_SRC_SEL				  0x0084
#define MAX96751_CFGC_CC_ARQ0					  0x0085
#define   CC_ARQ_EN						  BIT(3)
#define   CC_ACK_SRC_ID						  BIT(4)
#define   CC_MATCH_SRC_ID					  BIT(5)
#define   CC_ACK_CNT						  BIT(6)
#define   CC_ARQ_AUTO_CFG					  BIT(7)
#define MAX96751_CFGC_CC_ARQ1					  0x0086
#define   CC_RT_CNT_OEN						  BIT(0)
#define   CC_MAX_RT_ERR_OEN					  BIT(1)
#define   CC_MAX_RT_MASK					  GENMASK(6, 4)
#define   CC_MAX_RT_SHIFT					  4
#define MAX96751_CFGC_CC_ARQ2					  0x0087
#define   CC_RT_CNT_MASK					  GENMASK(6, 0)
#define   CC_RT_CNT_SHIFT					  0
#define   CC_MAX_RT_ERR						  BIT(7)

/* CFGL_GPIO */
#define MAX96751_CFGL_GPIO_TR0					  0x0088
#define   GPIO_PRIO_CFG_MASK					  GENMASK(1, 0)
#define   GPIO_PRIO_CFG_SHIFT					  0
#define   GPIO_PRIO_VAL_MASK					  GENMASK(3, 2)
#define   GPIO_PRIO_VAL_SHIFT					  2
#define   GPIO_RX_CRC_EN					  BIT(6)
#define   GPIO_TX_CRC_EN					  BIT(7)
#define MAX96751_CFGL_GPIO_TR1					  0x0089
#define   GPIO_BW_VAL_MASK					  GENMASK(5, 0)
#define   GPIO_BW_VAL_SHIFT					  0
#define   GPIO_BW_MULT_MASK					  GENMASK(7, 6)
#define   GPIO_BW_MULT_SHIFT					  6
#define MAX96751_CFGL_GPIO_TR3					  0x008b
#define   GPIO_TX_SRC_ID_MASK					  GENMASK(2, 0)
#define   GPIO_TX_SRC_ID_SHIFT					  0
#define   GPIO_TX_SPLT_MASK_A					  BIT(4)
#define   GPIO_TX_SPLT_MASK_B					  BIT(5)
#define MAX96751_CFGL_GPIO_RX_SRC_SEL				  0x008c
#define MAX96751_CFGL_GPIO_ARQ0					  0x008d
#define   GPIO_ARQ_EN						  BIT(3)
#define   GPIO_ACK_SRC_ID					  BIT(4)
#define   GPIO_MATCH_SRC_ID					  BIT(5)
#define   GPIO_ACK_CNT						  BIT(6)
#define   GPIO_ARQ_AUTO_CFG					  BIT(7)
#define MAX96751_CFGL_GPIO_ARQ1					  0x008e
#define   GPIO_RT_CNT_OEN					  BIT(0)
#define   GPIO_MAX_RT_ERR_OEN					  BIT(1)
#define   GPIO_MAX_RT_MASK					  GENMASK(6, 4)
#define   GPIO_MAX_RT_SHIFT					  4
#define MAX96751_CFGL_GPIO_ARQ2					  0x008f
#define   GPIO_RT_CNT_MASK					  GENMASK(6, 0)
#define   GPIO_RT_CNT_SHIFT					  0
#define   GPIO_MAX_RT_ERR					  BIT(7)

/* CFGL_IIC: pass-through I2C: X -> 0, Y -> 1 */
#define MAX96751_CFGL_IIC_TR0(ch)				  (0x00a0 + (ch) * 8)
#define   PT_PRIO_CFG_MASK					  GENMASK(1, 0)
#define   PT_PRIO_CFG_SHIFT					  0
#define   PT_PRIO_VAL_MASK					  GENMASK(3, 2)
#define   PT_PRIO_VAL_SHIFT					  2
#define   PT_RX_CRC_EN						  BIT(6)
#define   PT_TX_CRC_EN						  BIT(7)
#define MAX96751_CFGL_IIC_TR1(ch)				  (0x00a1 + (ch) * 8)
#define   PT_BW_VAL_MASK					  GENMASK(5, 0)
#define   PT_BW_VAL_SHIFT					  0
#define   PT_BW_MULT_MASK					  GENMASK(7, 6)
#define   PT_BW_MULT_SHIFT					  6
#define MAX96751_CFGL_IIC_TR3(ch)				  (0x00a3 + (ch) * 8)
#define   PT_TX_SRC_ID_MASK					  GENMASK(2, 0)
#define   PT_TX_SRC_ID_SHIFT					  0
#define   PT_TX_SPLT_MASK_A					  BIT(4)
#define   PT_TX_SPLT_MASK_B					  BIT(5)
#define MAX96751_CFGL_IIC_RX_SRC_SEL(ch)			  (0x00a4 + (ch) * 8)
#define MAX96751_CFGL_IIC_ARQ0(ch)				  (0x00a5 + (ch) * 8)
#define   PT_DIS_DBL_ACK_RETX					  BIT(2)
#define   PT_ARQ_EN						  BIT(3)
#define   PT_ACK_SRC_ID						  BIT(4)
#define   PT_MATCH_SRC_ID					  BIT(5)
#define   PT_ACK_CNT						  BIT(6)
#define   PT_ARQ_AUTO_CFG					  BIT(7)
#define MAX96751_CFGL_IIC_ARQ1(ch)				  (0x00a6 + (ch) * 8)
#define   PT_RT_CNT_OEN						  BIT(0)
#define   PT_MAX_RT_ERR_OEN					  BIT(1)
#define   PT_MAX_RT_MASK					  GENMASK(6, 4)
#define   PT_MAX_RT_SHIFT					  4
#define MAX96751_CFGL_IIC_ARQ2(ch)				  (0x00a7 + (ch) * 8)
#define   PT_RT_CNT_MASK					  GENMASK(6, 0)
#define   PT_RT_CNT_SHIFT					  0
#define   PT_MAX_RT_ERR						  BIT(7)

/* VID_TX: pipelines X -> 0, Y -> 1 */
#define MAX96751_VID_TX_VIDEO_TX0(p)				  (0x0100 + (p) * 0x10)
#define   ENC_MODE_MASK						  GENMASK(5, 4)
#define   ENC_MODE_SHIFT					  4
#define   LINE_CRC_EN						  BIT(6)
#define   LINE_CRC_SEL						  BIT(7)
#define MAX96751_VID_TX_VIDEO_TX1(p)				  (0x0101 + (p) * 0x10)
#define   BPP_MASK						  GENMASK(5, 0)
#define   BPP_SHIFT						  0
#define MAX96751_VID_TX_VIDEO_TX2(p)				  (0x0102 + (p) * 0x10)
#define   VID_LIM_HEART						  BIT(2)
#define   VID_FIFO_WARN						  BIT(4)
#define   VID_OVERFLOW						  BIT(5)
#define   VID_DRIFT_ERR						  BIT(6)
#define   VID_PCLKDET						  BIT(7)
#define MAX96751_VID_TX_X_VIDEO_TX4(p)				  (0x0104 + (p) * 0x10)
#define   DAMP_EN						  BIT(6)
#define   DAMP_MODE						  BIT(7)
#define MAX96751_VID_TX_X_VIDEO_TX5(p)				  (0x0105 + (p) * 0x10)
#define   HEART_TYPE						  BIT(6)
#define MAX96751_VID_TX_VIDEO_TX6(p)				  (0x0106 + (p) * 0x10)
#define   MASK_VIDEO_DE						  BIT(6)

/* AUD_TX: A -> 0, B -> 1 */
#define MAX96751_AUD_TX_AUDIO_TX0(ch)				  (0x0120 + (ch) * 0x10)
#define   AUD_SINK_SRC						  BIT(0)
#define   FORCE_AUD						  BIT(1)
#define   INV_WS						  BIT(2)
#define   INV_SCK						  BIT(3)
#define   I2S_CFG_MASK						  GENMASK(5, 4)
#define   I2S_CFG_SHIFT						  4
#define MAX96751_AUD_TX_AUDIO_TX1(ch)				  (0x0121 + (ch) * 0x10)
#define   AUD_INF_PER						  BIT(2)
#define   AUD_DRIFT_DET_EN					  BIT(3)
#define   AUD_STR_TX_MASK					  GENMASK(5, 4)
#define   AUD_STR_TX_SHIFT					  4
#define   AUD_PRIO_MASK						  GENMASK(7, 6)
#define   AUD_PRIO_SHIFT					  6
#define MAX96751_AUD_TX_AUDIO_TX5(ch)				  (0x0125 + (ch) * 0x10)
#define   ACLKDET						  BIT(4)
#define   AUD_OVERFLOW						  BIT(5)
#define   AUD_FIFO_WARN						  BIT(6)
#define   AUD_DRIFT_ERR						  BIT(7)
#define MAX96751_AUD_TX_AUDIO_TX7(ch)				  0x0127
#define   PRBSEN_AUD						  BIT(6)
#define   PRBS_SEL						  BIT(7)
#define MAX96751_AUD_TX_AUDIO_TX8(ch)				  (0x0128 + (ch) * 0x10)
#define   PRBS_WS_GEN						  BIT(6)
#define   PRBS_WS_LEN						  BIT(7)

/* AUD_RX: */
#define MAX96751_AUD_RX_AUDIO_RX1				  0x0140
#define   AUD_EN_RX						  BIT(0)
#define   INV_WS_RX						  BIT(2)
#define   INV_SCK_RX						  BIT(3)
#define   AUD_RX_SINK_SRC					  BIT(7)
#define MAX96751_AUD_RX_APRBS_ERR				  0x0143
#define MAX96751_AUD_RX_AUDIO_RX7				  0x0146
#define   AUD_STRM_MASK						  GENMASK(3, 2)
#define   AUD_STRM_SHIFT					  2
#define   APRBS_CHK_EN						  BIT(4)
#define MAX96751_AUD_RX_AUDIO_RX9				  0x0148
#define   APRBS_VALID						  BIT(4)
#define   AUD_PKT_DET						  BIT(5)
#define   AUD_LOCK						  BIT(6)
#define   AUD_BLK_LEN_ERR					  BIT(7)
#define MAX96751_AUD_RX_INFO_RX4				  0x014d
#define   INFO_AUD_DEPTH_MASK					  GENMASK(6, 0)
#define   INFO_AUD_DEPTH_SHIFT					  0

/* SPI */
#define MAX96751_SPI_0						  0x0160
#define   SPI_EN						  BIT(0)
#define   MST_SLVN						  BIT(1)
#define   SPI_CC_EN						  BIT(2)
#define   SPI_IGNR_ID						  BIT(3)
#define   SPI_CC_TRG_ID_MASK					  GENMASK(5, 4)
#define   SPI_CC_TRG_ID_SHIFT					  4
#define   SPI_LOC_ID_MASK					  GENMASK(7, 6)
#define   SPI_LOC_ID_SHIFT					  6
#define MAX96751_SPI_1						  0x0161
#define   SPI_BASE_PRIO_MASK					  GENMASK(1, 0)
#define   SPI_BASE_PRIO_SHIFT					  0
#define   SPI_LOC_N_MASK					  GENMASK(7, 2)
#define   SPI_LOC_N_SHIFT					  2
#define MAX96751_SPI_2						  0x0162
#define   SPIM_SS1_ACT_H					  BIT(0)
#define   SPIM_SS2_ACT_H					  BIT(1)
#define   SPI_MOD3						  BIT(2)
#define   SPI_MOD3_F						  BIT(3)
#define   FULL_SCK_SETUP					  BIT(4)
#define   REQ_HOLD_OFF_MASK					  GENMASK(7, 5)
#define   REQ_HOLD_OFF_SHIFT					  5
#define MAX96751_SPI_SPIM_SS_DLY_CLKS				  0x0163
#define MAX96751_SPI_SPIM_SCK_LO_CLKS				  0x0164
#define MAX96751_SPI_SPIM_SCK_HI_CLKS				  0x0165
#define MAX96751_SPI_6						  0x0166
#define   RWN_IO_EN						  BIT(0)
#define   BNE_IO_EN						  BIT(1)
#define   SS_IO_EN_1						  BIT(2)
#define   SS_IO_EN_2						  BIT(3)
#define   SPIS_RWN						  BIT(4)
#define   BNE							  BIT(5)
#define MAX96751_SPI_7						  0x0167
#define   SPIS_BYTE_CNT_MASK					  GENMASK(4, 0)
#define   SPIS_BYTE_CNT_SHIFT					  0
#define   SPI_TX_OVRFLW						  BIT(6)
#define   SPI_RX_OVRFLW						  BIT(7)
#define MAX96751_SPI_REQ_HOLD_OFF_TO				  0x0168

/* WM */
#define MAX96751_WM_0						  0x0188
#define   WM_EN							  BIT(0)
#define   WM_DET_MASK						  GENMASK(3, 2)
#define   WM_DET_SHIFT						  2
#define   WM_MODE_MASK						  GENMASK(6, 4)
#define   WM_MODE_SHIFT						  4
#define   WM_LEN						  BIT(7)
#define MAX96751_WM_2						  0x018a
#define   WM_NPFILT_MASK					  GENMASK(1, 0)
#define   WM_NPFILT_SHIFT					  0
#define   VSYNCPOL						  BIT(2)
#define   HSYNCPOL						  BIT(3)
#define MAX96751_WM_3						  0x018b
#define   WM_TH_MASK						  GENMASK(6, 0)
#define   WM_TH_SHIFT						  0
#define MAX96751_WM_4						  0x018c
#define   WM_MASKMODE_MASK					  GENMASK(1, 0)
#define   WM_MASKMODE_SHIFT					  0
#define   WM_COLORADJ						  BIT(3)
#define MAX96751_WM_5						  0x018d
#define   WM_ERROR						  BIT(0)
#define   WM_DETOUT						  BIT(1)
#define MAX96751_WM_TIMER					  0x018e

/* DUALVIEW */
#define MAX96751_DUALVIEW_DV0					  0x01a0
#define   DV_EN							  BIT(0)
#define   DV_SPL						  BIT(1)
#define   DV_CONV						  BIT(2)
#define   LINE_ALT						  BIT(4)
#define   DV_SWP_AB						  BIT(5)
#define   DV_LOCK						  BIT(7)
#define MAX96751_DUALVIEW_DV1					  0x01a1
#define MAX96751_DUALVIEW_DV2					  0x01a2
#define   VID_EN_X						  BIT(5)
#define   VID_EN_Y						  BIT(6)
#define   DV_MEM_CRC_ERR					  BIT(7)

/* DUALVIEW_EXT_RNG */
#define MAX96751_DV_WM_WREN_0					  0x01ae
#define MAX96751_DV_WM_WREN_1					  0x01af

/* VTX */
#define MAX96751_VTX_CROSS_0					  0x01b0
#define   CROSS0_MASK						  GENMASK(4, 0)
#define   CROSS0_SHIFT						  0
#define   CROSS0_F						  BIT(5)
#define   CROSS0_I						  BIT(6)
#define MAX96751_VTX_CROSS_1					  0x01b1
#define MAX96751_VTX_CROSS_2					  0x01b2
#define MAX96751_VTX_CROSS_3					  0x01b3
#define MAX96751_VTX_CROSS_4					  0x01b4
#define MAX96751_VTX_CROSS_5					  0x01b5
#define MAX96751_VTX_CROSS_6					  0x01b6
#define MAX96751_VTX_CROSS_7					  0x01b7
#define MAX96751_VTX_CROSS_8					  0x01b8
#define MAX96751_VTX_CROSS_9					  0x01b9
#define MAX96751_VTX_CROSS_10					  0x01ba
#define MAX96751_VTX_CROSS_11					  0x01bb
#define MAX96751_VTX_CROSS_12					  0x01bc
#define MAX96751_VTX_CROSS_13					  0x01bd
#define MAX96751_VTX_CROSS_14					  0x01be
#define MAX96751_VTX_CROSS_15					  0x01bf
#define MAX96751_VTX_CROSS_16					  0x01c0
#define MAX96751_VTX_CROSS_17					  0x01c1
#define MAX96751_VTX_CROSS_18					  0x01c2
#define MAX96751_VTX_CROSS_19					  0x01c3
#define MAX96751_VTX_CROSS_20					  0x01c4
#define MAX96751_VTX_CROSS_21					  0x01c5
#define MAX96751_VTX_CROSS_22					  0x01c6
#define MAX96751_VTX_CROSS_23					  0x01c7
#define MAX96751_VTX_VTX0					  0x01c8
#define   VTG_MODE_MASK						  GENMASK(1, 0)
#define   VTG_MODE_SHIFT					  0
#define   GEN_DE						  BIT(2)
#define   GEN_HS						  BIT(3)
#define   GEN_VS						  BIT(4)
#define   DE_INV						  BIT(5)
#define   HS_INV						  BIT(6)
#define   VS_INV						  BIT(7)
#define MAX96751_VTX_VTX1					  0x01c9
#define   VS_TRIG						  BIT(0)
#define   HS_OUT_EN						  BIT(1)
#define   VS_OUT_EN						  BIT(2)
#define   SEL_EXT_PCLK						  BIT(4)
#define   PCLKDET						  BIT(5)
#define   HDMI_CKDT						  BIT(6)
#define   HDMI_SCDT						  BIT(7)
#define MAX96751_VTX_VTX2					  0x01ca
#define MAX96751_VTX_VTX3					  0x01cb
#define MAX96751_VTX_VTX4					  0x01cc
#define MAX96751_VTX_VTX5					  0x01cd
#define MAX96751_VTX_VTX6					  0x01ce
#define MAX96751_VTX_VTX7					  0x01cf
#define MAX96751_VTX_VTX8					  0x01d0
#define MAX96751_VTX_VTX9					  0x01d1
#define MAX96751_VTX_VTX10					  0x01d2
#define MAX96751_VTX_VTX11					  0x01d3
#define MAX96751_VTX_VTX12					  0x01d4
#define MAX96751_VTX_VTX13					  0x01d5
#define MAX96751_VTX_VTX14					  0x01d6
#define MAX96751_VTX_VTX15					  0x01d7
#define MAX96751_VTX_VTX16					  0x01d8
#define MAX96751_VTX_VTX17					  0x01d9
#define MAX96751_VTX_VTX18					  0x01da
#define MAX96751_VTX_VTX19					  0x01db
#define MAX96751_VTX_VTX20					  0x01dc
#define MAX96751_VTX_VTX21					  0x01dd
#define MAX96751_VTX_VTX22					  0x01de
#define MAX96751_VTX_VTX23					  0x01df
#define MAX96751_VTX_VTX24					  0x01e0
#define MAX96751_VTX_VTX25					  0x01e1
#define MAX96751_VTX_VTX26					  0x01e2
#define MAX96751_VTX_VTX27					  0x01e3
#define MAX96751_VTX_VTX28					  0x01e4
#define MAX96751_VTX_VTX29					  0x01e5
#define   PATGEN_MODE_MASK					  GENMASK(1, 0)
#define   PATGEN_MODE_SHIFT					  0
#define   GRAD_MODE						  BIT(2)
#define   VID_PRBS_EN						  BIT(7)
#define MAX96751_VTX_VTX30					  0x01e6
#define MAX96751_VTX_VTX31					  0x01e7
#define MAX96751_VTX_VTX32					  0x01e8
#define MAX96751_VTX_VTX33					  0x01e9
#define MAX96751_VTX_VTX34					  0x01ea
#define MAX96751_VTX_VTX35					  0x01eb
#define MAX96751_VTX_VTX36					  0x01ec
#define MAX96751_VTX_VTX37					  0x01ed
#define MAX96751_VTX_VTX38					  0x01ee
#define MAX96751_VTX_VTX39					  0x01ef
#define MAX96751_VTX_VTX40					  0x01f0
#define   CROSSHS_MASK						  GENMASK(4, 0)
#define   CROSSHS_SHIFT						  0
#define   CROSSHS_F						  BIT(5)
#define   CROSSHS_I						  BIT(6)
#define MAX96751_VTX_VTX41					  0x01f1
#define   CROSSVS_MASK						  GENMASK(4, 0)
#define   CROSSVS_SHIFT						  0
#define   CROSSVS_F						  BIT(5)
#define   CROSSVS_I						  BIT(6)
#define MAX96751_VTX_VTX42					  0x01f2
#define   CROSSDE_MASK						  GENMASK(4, 0)
#define   CROSSDE_SHIFT						  0
#define   CROSSDE_F						  BIT(5)
#define   CROSSDE_I						  BIT(6)

/* GPIO: 0 <= n < 20 */
#define MAX96751_GPIO_A(n)					  (0x0200 + (n) * 3)
#define   GPIO_OUT_DIS						  BIT(0)
#define   GPIO_TX_EN						  BIT(1)
#define   GPIO_RX_EN						  BIT(2)
#define   GPIO_IN						  BIT(3)
#define   GPIO_OUT						  BIT(4)
#define   TX_COMP_EN						  BIT(5)
#define   RES_CFG						  BIT(7)
#define MAX96751_GPIO_B(n)					  (0x0201 + (n) * 3)
#define   GPIO_TX_ID_MASK					  GENMASK(4, 0)
#define   GPIO_TX_ID_SHIFT					  0
#define   OUT_TYPE						  BIT(5)
#define   PULL_UPDN_SEL_MASK					  GENMASK(7, 6)
#define   PULL_UPDN_SEL_SHIFT					  6
#define MAX96751_GPIO_C(n)					  (0x0202 + (n) * 3)
#define   GPIO_RX_ID_MASK					  GENMASK(4, 0)
#define   GPIO_RX_ID_SHIFT					  0
#define   GPIO_IO_RX_EN						  BIT(5)
#define   OVR_RES_CFG						  BIT(7)

/* CMU */
#define MAX96751_CMU_CMU4					  0x0245
#define   A_SPEED_MASK						  GENMASK(1, 0)
#define   A_SPEED_SHIFT						  0
#define   B_SPEED_MASK						  GENMASK(3, 2)
#define   B_SPEED_SHIFT						  2

/* MISC */
#define MAX96751_MISC_UART_PT_0					  0x024a
#define MAX96751_MISC_UART_PT_1					  0x024b
#define MAX96751_MISC_UART_PT_2					  0x024c

/* RLMS A */
#define MAX96751_RLMS_A_RLMS3					  0x0403
#define   ADAPT_EN						  BIT(7)
#define MAX96751_RLMS_A_RLMS4					  0x0404
#define   EOM_EN						  BIT(0)
#define   EOM_PER_MODE						  BIT(1)
#define   EOM_CHK_THR_MASK					  GENMASK(3, 2)
#define   EOM_CHK_THR_SHIFT					  2
#define   EOM_CHK_AMOUNT_MASK					  GENMASK(7, 4)
#define   EOM_CHK_AMOUNT_SHIFT					  4
#define MAX96751_RLMS_A_RLMS5					  0x0405
#define   EOM_MIN_THR_MASK					  GENMASK(6, 0)
#define   EOM_MIN_THR_SHIFT					  0
#define   EOM_MAN_TRG_REQ					  BIT(7)
#define MAX96751_RLMS_A_RLMS6					  0x0406
#define   EOM_RST_THR_MASK					  GENMASK(6, 0)
#define   EOM_RST_THR_SHIFT					  0
#define   EOM_PV_MODE						  BIT(7)
#define MAX96751_RLMS_A_RLMS7					  0x0407
#define   EOM_MASK						  GENMASK(6, 0)
#define   EOM_DONE						  BIT(7)
#define MAX96751_RLMS_A_RLMS34					  0x0434
#define MAX96751_RLMS_A_RLMS35					  0x0435
#define MAX96751_RLMS_A_RLMS37					  0x0437
#define   EYE_MON_DPOL						  BIT(0)
#define   EYE_MON_PH						  BIT(1)
#define   EYE_MON_START						  BIT(2)
#define   EYE_MON_CNT_CLR					  BIT(3)
#define   EYE_MON_DONE						  BIT(4)
#define MAX96751_RLMS_A_RLMS38					  0x0438
#define MAX96751_RLMS_A_RLMS39					  0x0439
#define MAX96751_RLMS_A_RLMS3A					  0x043a
#define MAX96751_RLMS_A_RLMS3B					  0x043b
#define MAX96751_RLMS_A_RLMS3D					  0x043d
#define   ERR_CH_PH_MASK					  GENMASK(6, 0)
#define   ERR_CH_PH_SHIFT					  0
#define   ERR_CH_PH_TOG_EN					  BIT(7)
#define MAX96751_RLMS_A_RLMS3E					  0x043e
#define   ERR_CH_PH_SEC_MASK					  GENMASK(6, 0)
#define   ERR_CH_PH_SEC_SHIFT					  0
#define   ERR_CH_PH_SEC_TA					  BIT(7)
#define MAX96751_RLMS_A_RLMS3F					  0x043f
#define   ERR_CH_PH_PRI_MASK					  GENMASK(6, 0)
#define   ERR_CH_PH_PRI_SHIFT					  0
#define   ERR_CH_PH_PRI_TA					  BIT(7)
#define MAX96751_RLMS_A_RLMS49					  0x0449
#define   ERR_CH_PWR_UP						  BIT(3)
#define MAX96751_RLMS_A_RLMS58					  0x0458
#define   ERR_CH_VTH1_MASK					  GENMASK(6, 0)
#define MAX96751_RLMS_A_RLMS59					  0x0459
#define   ERR_CH_VTH0_MASK					  GENMASK(6, 0)
#define MAX96751_RLMS_A_RLMS64					  0x0464
#define   TX_SSC_MODE_MASK					  GENMASK(1, 0)
#define   TX_SSC_MODE_SHIFT					  0
#define MAX96751_RLMS_A_RLMS70					  0x0470
#define   TX_SSC_FRQ_CTRL_MASK					  GENMASK(6, 0)
#define MAX96751_RLMS_A_RLMS71					  0x0471
#define   TX_SSC_EN						  BIT(0)
#define   TX_SSC_CEN_SPR_ST_MASK				  GENMASK(6, 1)
#define   TX_SSC_CEN_SPR_ST_SHIFT				  1
#define MAX96751_RLMS_A_RLMS72					  0x0472
#define MAX96751_RLMS_A_RLMS73					  0x0473
#define   TX_SSC_PRE_SCL_H_MASK					  GENMASK(2, 0)
#define MAX96751_RLMS_A_RLMS74					  0x0474
#define MAX96751_RLMS_A_RLMS75					  0x0475
#define   TX_SSC_PH_H_MASK					  GENMASK(6, 0)
#define MAX96751_RLMS_A_RLMS76					  0x0476
#define   TX_SSC_PH_QUAD_MASK					  GENMASK(1, 0)
#define   TX_SSC_PH_QUAD_SHIFT					  0
#define MAX96751_RLMS_A_RLMS95					  0x0495
#define   TX_AMPL_MAN_MASK					  GENMASK(5, 0)
#define   TX_AMPL_MAN_SHIFT					  0
#define   TX_AMPL_MAN_EN					  BIT(7)
#define MAX96751_RLMS_A_RLMSA4					  0x04a4
#define   AEQ_PER_MASK						  GENMASK(5, 0)
#define   AEQ_PER_SHIFT						  0
#define   AEQ_PER_MULT_MASK					  GENMASK(7, 6)
#define   AEQ_PER_MULT_SHIFT					  6
#define MAX96751_RLMS_A_RLMSA8					  0x04a8
#define   FW_PHY_RSTB						  BIT(5)
#define   FW_PHY_PU_TX						  BIT(6)
#define   FW_PHY_CTRL						  BIT(7)
#define MAX96751_RLMS_A_RLMSA9					  0x04a9
#define   FW_RXD_EN						  BIT(3)
#define   FW_TXD_SQUELCH					  BIT(5)
#define   FW_REP_CAL_RSTB					  BIT(7)
#define MAX96751_RLMS_A_RLMSB6					  0x04b6
#define   ERR_CH_PH_SEC_SRG1875_MASK				  GENMASK(6, 0)
#define   ERR_CH_PH_SEC_TA_SRG1875				  BIT(7)
#define MAX96751_RLMS_A_RLMSB7					  0x04b7
#define   ERR_CH_PH_PRI_SRG1875_MASK				  GENMASK(6, 0)
#define   ERR_CH_PH_PRI_TA_SRG1875				  BIT(7)

/* RLMS B */
#define MAX96751_RLMS_B_RLMS3					  0x0503
#define MAX96751_RLMS_B_RLMS4					  0x0504
#define MAX96751_RLMS_B_RLMS5					  0x0505
#define MAX96751_RLMS_B_RLMS6					  0x0506
#define MAX96751_RLMS_B_RLMS7					  0x0507
#define MAX96751_RLMS_B_RLMS34					  0x0534
#define MAX96751_RLMS_B_RLMS35					  0x0535
#define MAX96751_RLMS_B_RLMS37					  0x0537
#define MAX96751_RLMS_B_RLMS38					  0x0538
#define MAX96751_RLMS_B_RLMS39					  0x0539
#define MAX96751_RLMS_B_RLMS3A					  0x053a
#define MAX96751_RLMS_B_RLMS3B					  0x053b
#define MAX96751_RLMS_B_RLMS3D					  0x053d
#define MAX96751_RLMS_B_RLMS3E					  0x053e
#define MAX96751_RLMS_B_RLMS3F					  0x053f
#define MAX96751_RLMS_B_RLMS49					  0x0549
#define MAX96751_RLMS_B_RLMS58					  0x0558
#define MAX96751_RLMS_B_RLMS59					  0x0559
#define MAX96751_RLMS_B_RLMS64					  0x0564
#define MAX96751_RLMS_B_RLMS70					  0x0570
#define MAX96751_RLMS_B_RLMS71					  0x0571
#define MAX96751_RLMS_B_RLMS72					  0x0572
#define MAX96751_RLMS_B_RLMS73					  0x0573
#define MAX96751_RLMS_B_RLMS74					  0x0574
#define MAX96751_RLMS_B_RLMS75					  0x0575
#define MAX96751_RLMS_B_RLMS76					  0x0576
#define MAX96751_RLMS_B_RLMS95					  0x0595
#define MAX96751_RLMS_B_RLMSA4					  0x05a4
#define MAX96751_RLMS_B_RLMSA8					  0x05a8
#define MAX96751_RLMS_B_RLMSA9					  0x05a9
#define MAX96751_RLMS_B_RLMSB6					  0x05b6
#define MAX96751_RLMS_B_RLMSB7					  0x05b7

/* AONREG */
#define MAX96751_AONREG_RX_AON_SRST				  0x2005
#define   REG_SW_RST						  BIT(0)
#define   REG_SW_RST_AUTO					  BIT(4)
#define MAX96751_AONREG_RX_SYS_SWTCHC				  0x2009
#define   REG_DDC_EDID_EN					  BIT(0)
#define   REG_DDC_SCDC_EN					  BIT(2)
#define   DDC_FILTER_SEL_MASK					  GENMASK(5, 4)
#define   DDC_FILTER_SEL_SHIFT					  4
#define   REG_DDC_SDA_OUT_DEL_EN				  BIT(6)
#define   REG_DDC_SDA_IN_DEL_EN					  BIT(7)
#define MAX96751_AONREG_RX_STATE_AON				  0x200c
#define   SCDT							  BIT(0)
#define   CKDT							  BIT(1)
#define   HDMI_TX_CONNECTED					  BIT(3)
#define MAX96751_AONREG_HDMI2_MODE_CTRL				  0x2040
#define   REG_HDMI2_ON_VAL					  BIT(0)
#define   REG_SCRAMBLE_ON_VAL					  BIT(1)
#define   REG_HDMI_ON_OVR					  BIT(4)
#define   REG_SCRAMBLE_ON_OVR					  BIT(5)
#define MAX96751_AONREG_RX_INTR_STATE				  0x2070
#define   REG_INTR						  BIT(0)
#define MAX96751_AONREG_RX_INT_CTRL				  0x2079
#define   REG_INTR_POLARITY					  BIT(1)
#define   REG_SOFT_INTR_EN					  BIT(5)
#define MAX96751_AONREG_RX_INTR2_AON				  0x2080
#define   REG_INTR2_STAT2_AON					  BIT(2)
#define   REG_INTR2_STAT4_AON					  BIT(4)
#define   REG_INTR2_STAT5_AON					  BIT(5)
#define MAX96751_AONREG_RX_INTR6_AON				  0x2081
#define   REG_INTR6_STAT0_AON					  BIT(0)
#define MAX96751_AONREG_RX_INTR7_AON				  0x2082
#define   REG_INTR7_STAT3_AON					  BIT(3)
#define   REG_INTR7_STAT4_AON					  BIT(4)
#define   REG_INTR7_STAT6_AON					  BIT(6)
#define   REG_INTR7_STAT7_AON					  BIT(7)
#define MAX96751_AONREG_RX_INTR8_AON				  0x2083
#define   REG_INTR8_STAT1_AON					  BIT(1)
#define MAX96751_AONREG_RX_INTR9_AON				  0x2084
#define   REG_INTR9_STAT0_AON					  BIT(0)
#define   REG_INTR9_STAT1_AON					  BIT(1)
#define   REG_INTR9_STAT2_AON					  BIT(2)
#define   REG_INTR9_STAT3_AON					  BIT(3)
#define   REG_INTR9_STAT6_AON					  BIT(6)
#define   REG_INTR9_STAT7_AON					  BIT(7)
#define MAX96751_AONREG_RX_INTR2_MASK_AON			  0x2090
#define MAX96751_AONREG_RX_INTR6_MASK_AON			  0x2091
#define MAX96751_AONREG_RX_INTR7_MASK_AON			  0x2092
#define MAX96751_AONREG_RX_INTR8_MASK_AON			  0x2093
#define MAX96751_AONREG_RX_INTR9_MASK_AON			  0x2094
#define MAX96751_AONREG_SCDCS_CNTL				  0x20a9
#define   REG_SCDCS_ENABLED					  BIT(0)
#define   REG_SW_RD_REQ_SET					  BIT(5)
#define MAX96751_AONREG_SINK_VERSION				  0x20ab
#define MAX96751_AONREG_SOURCE_VERSION				  0x20ac
#define MAX96751_AONREG_SCDCS_STATUS1				  0x20ad
#define   SCDCS_STS_UPD						  BIT(0)
#define   SCDCS_CED_UPD						  BIT(1)
#define   SCDCS_RR_TEST						  BIT(2)
#define   SCDCS_SRBL_STATUS					  BIT(3)
#define   SCDCS_CLK_DETECTED					  BIT(4)
#define   SCDCS_CH0_LOCKED					  BIT(5)
#define   SCDCS_CH1_LOCKED					  BIT(6)
#define   SCDCS_CH2_LOCKED					  BIT(7)
#define MAX96751_AONREG_SCDCS_CONFIG_STATUS			  0x20ae
#define   SCDCS_RR_ENABLE					  BIT(0)
#define   SCDCS_SRBL_ENABLE					  BIT(3)
#define   SCDCS_TMDS_BIT_CLK_RATIO				  BIT(4)
#define MAX96751_AONREG_SCDCS_CED0_L				  0x20b0
#define MAX96751_AONREG_SCDCS_CED0_H				  0x20b1
#define MAX96751_AONREG_SCDCS_CED1_L				  0x20b2
#define MAX96751_AONREG_SCDCS_CED1_H				  0x20b3
#define MAX96751_AONREG_SCDCS_CED2_L				  0x20b4
#define MAX96751_AONREG_SCDCS_CED2_H				  0x20b5
#define MAX96751_AONREG_SCDCS_CED_CHECKSUM			  0x20b6
#define MAX96751_AONREG_RX_HPD_C_CTRL				  0x20f5
#define   REG_HPD_C_CTRL					  BIT(0)
#define MAX96751_AONREG_RX_HPD_OEN_CTRL				  0x20f6
#define   REG_HPD_OEN_CTRL					  BIT(0)
#define MAX96751_AONREG_RX_HPD_OVRT_CTRL			  0x20f9
#define   REG_HPD_OVRT_CTRL					  BIT(0)

/* AUDREG */
#define MAX96751_AUDREG_RX_ACR_CTRL1				  0x2100
#define   REG_ACR_INIT						  BIT(0)
#define   REG_FS_HW_SW_SEL					  BIT(1)
#define   REG_N_HW_SW_SEL					  BIT(2)
#define   REG_CTS_HW_SW_SEL					  BIT(3)
#define   REG_UPLL_HW_SW_SEL					  BIT(4)
#define   REG_POST_HW_SW_SEL					  BIT(5)
#define   REG_CTS_REUSED_AUTO_EN				  BIT(6)
#define   REG_CTS_DROPPED_AUTO_EN				  BIT(7)
#define MAX96751_AUDREG_AAC_MCLK_SEL				  0x2101
#define   REG_MCLK4DSD_MASK					  GENMASK(1, 0)
#define   REG_MCLK4DSD_SHIFT					  0
#define   REG_MCLK4HBRA_MASK					  GENMASK(3, 2)
#define   REG_MCLK4HBRA_SHIFT					  2
#define   REG_MCLK4DAC_MASK					  GENMASK(5, 4)
#define   REG_MCLK4DAC_SHIFT					  4
#define   REG_VCNT_MAX_MASK					  GENMASK(7, 6)
#define   REG_VCNT_MAX_SHIFT					  6
#define MAX96751_AUDREG_RX_FREQ_SVAL				  0x2102
#define   REG_FS_VAL_SW_MASK					  GENMASK(5, 0)
#define   REG_FS_VAL_SW_SHIFT					  0
#define   REG_FM_VAL_SW_MASK					  GENMASK(7, 6)
#define   REG_FM_VAL_SW_SHIFT					  6
#define MAX96751_AUDREG_RX_N_SVAL1				  0x2103
#define MAX96751_AUDREG_RX_N_SVAL2				  0x2104
#define MAX96751_AUDREG_RX_N_SVAL3				  0x2105
#define MAX96751_AUDREG_RX_N_HVAL1				  0x2106
#define MAX96751_AUDREG_RX_N_HVAL2				  0x2107
#define MAX96751_AUDREG_RX_N_HVAL3				  0x2108
#define MAX96751_AUDREG_RX_CTS_SVAL1				  0x2109
#define MAX96751_AUDREG_RX_CTS_SVAL2				  0x210a
#define MAX96751_AUDREG_RX_CTS_SVAL3				  0x210b
#define MAX96751_AUDREG_RX_CTS_HVAL1				  0x210c
#define MAX96751_AUDREG_RX_CTS_HVAL2				  0x210d
#define MAX96751_AUDREG_RX_CTS_HVAL3				  0x210e
#define MAX96751_AUDREG_RX_UPLL_SVAL				  0x210f
#define   REG_UPLL_VAL_SW_MASK					  GENMASK(6, 0)
#define MAX96751_AUDREG_RX_UPLL_HVAL				  0x2110
#define   UPLL_VAL_HW_MASK					  GENMASK(6, 0)
#define MAX96751_AUDREG_RX_POST_SVAL				  0x2111
#define   REG_POST_VAL_SW_MASK					  GENMASK(5, 0)
#define MAX96751_AUDREG_RX_POST_HVAL				  0x2112
#define   POST_VAL_HW_MASK					  GENMASK(5, 0)
#define MAX96751_AUDREG_RX_LK_WIN_SVAL				  0x2113
#define   REG_LK_WIN_SW_0					  BIT(0)
#define   REG_LK_WIN_SW_4_1_MASK				  GENMASK(4, 1)
#define   REG_LK_WIN_SW_4_1_SHIFT				  1
#define MAX96751_AUDREG_RX_LK_THRS_SVAL1			  0x2114
#define MAX96751_AUDREG_RX_LK_THRS_SVAL2			  0x2115
#define MAX96751_AUDREG_RX_LK_THRS_SVAL3			  0x2116
#define MAX96751_AUDREG_RX_TCLK_FS				  0x2117
#define   RHDMI_AUD_SAMPLE_F_MASK				  GENMASK(3, 0)
#define   RHDMI_AUD_SAMPLE_F_SHIFT				  0
#define   REG_FS_FILTER_EN					  BIT(4)
#define   RHDMI_AUD_SAMPLE_F_EXTN_MASK				  GENMASK(7, 6)
#define   RHDMI_AUD_SAMPLE_F_EXTN_SHIFT				  6
#define MAX96751_AUDREG_RX_ACR_CTRL3				  0x2118
#define   REG_POST_DIV2_ENA					  BIT(0)
#define   REG_LOG_WIN_ENA					  BIT(1)
#define   REG_MCLK_LOOPBACK					  BIT(2)
#define   REG_CTS_THRESH_MASK					  GENMASK(6, 3)
#define   REG_CTS_THRESH_SHIFT					  3
#define MAX96751_AUDREG_RX_CHST6				  0x2119
#define MAX96751_AUDREG_RX_CHST7				  0x211a
#define MAX96751_AUDREG_RX_I2S_CTRL1				  0x2126
#define   REG_1ST_BIT						  BIT(0)
#define   REG_DATA_DIR						  BIT(1)
#define   REG_JUSTIFY						  BIT(2)
#define   REG_WS						  BIT(3)
#define   REG_MSB						  BIT(4)
#define   REG_SIZE						  BIT(5)
#define   REG_CLK_EDGE						  BIT(6)
#define   REG_INVALID_ID_EN					  BIT(7)
#define MAX96751_AUDREG_RX_I2S_CTRL2				  0x2127
#define   REG_PCM						  BIT(0)
#define   REG_VUCP						  BIT(1)
#define   REG_MUTE_FLAT						  BIT(2)
#define   REG_MCLK_EN						  BIT(3)
#define   REG_SD0_EN						  BIT(4)
#define   REG_SD1_EN						  BIT(5)
#define   REG_SD2_EN						  BIT(6)
#define   REG_SD3_EN						  BIT(7)
#define MAX96751_AUDREG_RX_I2S_MAP				  0x2128
#define   REG_SD0_MAP_MASK					  GENMASK(1, 0)
#define   REG_SD0_MAP_SHIFT					  0
#define   REG_SD1_MAP_MASK					  GENMASK(3, 2)
#define   REG_SD1_MAP_SHIFT					  2
#define   REG_SD2_MAP_MASK					  GENMASK(5, 4)
#define   REG_SD2_MAP_SHIFT					  4
#define   REG_SD3_MAP_MASK					  GENMASK(7, 6)
#define   REG_SD3_MAP_SHIFT					  6
#define MAX96751_AUDREG_RX_AUDRX_CTRL				  0x2129
#define   REG_SPDIF_EN						  BIT(0)
#define   REG_SPDIF_MODE					  BIT(1)
#define   REG_I2S_MODE						  BIT(2)
#define   REG_PASS_AUD_ERR					  BIT(3)
#define   REG_PASS_SPDIF_ERR					  BIT(4)
#define   REG_HW_MUTE_EN					  BIT(5)
#define   REG_INV_COR_EN					  BIT(6)
#define   REG_I2S_LENGTH_EN					  BIT(7)
#define MAX96751_AUDREG_RX_CHST1				  0x212a
#define MAX96751_AUDREG_RX_CHST3A				  0x212c
#define MAX96751_AUDREG_RX_MUTE_DIV				  0x212d
#define MAX96751_AUDREG_RX_SW_OW				  0x212e
#define MAX96751_AUDREG_RX_OW_15_8				  0x212f
#define MAX96751_AUDREG_RX_CHST4				  0x2130
#define MAX96751_AUDREG_RX_CHST5				  0x2131
#define MAX96751_AUDREG_RX_AUDO_MUTE				  0x2132
#define MAX96751_AUDREG_RX_AUDP_MUTE				  0x2137
#define MAX96751_AUDREG_RX_PD_SYS3				  0x213d
#define MAX96751_AUDREG_RX_TDM_CTRL1				  0x2140
#define MAX96751_AUDREG_RX_TDM_CTRL2				  0x2141
#define MAX96751_AUDREG_VID_XPCLK_MULT				  0x2166
#define   REG_VID_PCLK_CNT_MULT_MASK				  GENMASK(3, 0)
#define MAX96751_AUDREG_VID_XPCLK_BASE				  0x2167
#define MAX96751_AUDREG_VID_XPCLK_EN				  0x2168
#define MAX96751_AUDREG_VID_XPBASE0				  0x2169
#define MAX96751_AUDREG_VID_XPBASE1				  0x216a
#define MAX96751_AUDREG_VID_XPBASE2				  0x216b
#define MAX96751_AUDREG_VID_XPTHRSH				  0x216c
#define MAX96751_AUDREG_RX_VID_XPCNT1				  0x216d
#define MAX96751_AUDREG_RX_VID_XPCNT2				  0x216e
#define MAX96751_AUDREG_RX_VID_XPCNT3				  0x216f
#define MAX96751_AUDREG_RX_APLL_STAT				  0x218d
#define   ACR_DPLL_LOCK						  BIT(0)
#define MAX96751_AUDREG_RX_SM_NAPLL_STAT			  0x219d
#define   NAPLL_LOCK						  BIT(0)
#define MAX96751_AUDREG_RX_AVG_WINDOW				  0x21a0
#define MAX96751_AUDREG_DACR_MCLK_CTRL				  0x21a1
#define   REG_DACR_MCLK_OUT_EN					  BIT(0)
#define MAX96751_AUDREG_DACR_REF_CLK_SEL			  0x21a2
#define   REG_DACR_REF_CLK_SEL_MASK				  GENMASK(1, 0)
#define MAX96751_AUDREG_AEC4_CTRL				  0x21b1
#define MAX96751_AUDREG_AEC3_CTRL				  0x21b2
#define MAX96751_AUDREG_AEC2_CTRL				  0x21b3
#define MAX96751_AUDREG_AEC1_CTRL				  0x21b4
#define MAX96751_AUDREG_AEC0_CTRL				  0x21b5
#define MAX96751_AUDREG_RX_AEC_EN1				  0x21b6
#define MAX96751_AUDREG_RX_AEC_EN2				  0x21b7
#define MAX96751_AUDREG_RX_AEC_EN3				  0x21b8
#define MAX96751_AUDREG_RX_SYS_PSTOP				  0x21ba
#define   REG_PSTOP_EN						  BIT(0)
#define   REG_PCLK_MAX_MASK					  GENMASK(7, 1)
#define   REG_PCLK_MAX_SHIFT					  1
#define MAX96751_AUDREG_AAC_CSC_ERR				  0x21f3
#define MAX96751_AUDREG_AAC_VSC_ERR				  0x21f4
#define MAX96751_AUDREG_AAC_ASC_ERR				  0x21f5
#define MAX96751_AUDREG_AAC_EXP_CAPT_L				  0x21fb
#define MAX96751_AUDREG_AAC_EXP_CAPT_M				  0x21fc
#define MAX96751_AUDREG_AAC_EXP_CAPT_H				  0x21fd
#define MAX96751_AUDREG_ACRGCTRL0				  0x21fe

/* PWDREG */
#define MAX96751_PWDREG_RX_PWD_CTRL				  0x2301
#define   REG_TMDS_MODE_INV					  BIT(4)
#define MAX96751_PWDREG_RX_PWD_SRST3				  0x2304
#define   REG_TDM_SRST						  BIT(4)
#define MAX96751_PWDREG_RX_PWD_SRST				  0x2305
#define   REG_AUD_FIFO_RST_AUTO					  BIT(0)
#define   REG_FIFO_RST						  BIT(1)
#define   REG_ACR_RST						  BIT(2)
#define   REG_DC_FIFO_RST					  BIT(3)
#define   REG_AAC_RST						  BIT(4)
#define   REG_ACR_RST_AUTO					  BIT(5)
#define MAX96751_PWDREG_RX_STATE_PWD				  0x2306
#define   VSYNC_CAP						  BIT(2)
#define MAX96751_PWDREG_RX_SYS_CTRL1				  0x2307
#define   REG_SYNC_POL						  BIT(1)
#define MAX96751_PWDREG_SYS_TMDS_CH_MAP				  0x230e
#define   REG_DI_CH0_SEL_MASK					  GENMASK(1, 0)
#define   REG_DI_CH0_SEL_SHIFT					  0
#define   REG_DI_CH1_SEL_MASK					  GENMASK(3, 2)
#define   REG_DI_CH1_SEL_SHIFT					  2
#define   REG_DI_CH2_SEL_MASK					  GENMASK(5, 4)
#define   REG_DI_CH2_SEL_SHIFT					  4
#define MAX96751_PWDREG_SYS_TMDS_D_IR				  0x230f
#define   REG_DI_CH0_BSI					  BIT(0)
#define   REG_DI_CH1_BSI					  BIT(1)
#define   REG_DI_CH2_BSI					  BIT(2)
#define   REG_DI_CH0_INVT					  BIT(3)
#define   REG_DI_CH1_INVT					  BIT(4)
#define   REG_DI_CH2_INVT					  BIT(5)
#define   REG_PHY_DI_DFF_EN					  BIT(6)
#define MAX96751_PWDREG_RX_RPT_RDY_CTRL				  0x2310
#define   REG_FIFORDY_CLR_EN_MASK				  GENMASK(2, 0)
#define   REG_FIFORDY_CLR_EN_SHIFT				  0
#define   REG_HDMI_MODE_CLR_EN					  BIT(3)
#define MAX96751_PWDREG_RX_PWD_SRST2				  0x2311
#define   REG_DACR_RST						  BIT(4)
#define MAX96751_PWDREG_RX_SW_HDMI_MODE				  0x2322
#define   REG_HDMI_MODE_OVERWRITE				  BIT(0)
#define   REG_HDMI_MODE_SW_VALUE				  BIT(1)
#define MAX96751_PWDREG_RX_PREAMBLE_CRIT			  0x2323
#define   REG_PREAMBLE_CRI_MASK					  GENMASK(4, 0)
#define MAX96751_PWDREG_RX_AUDP_FILT				  0x2325
#define   REG_BYP_DALIGN					  BIT(0)
#define   REG_BYP_SYNC						  BIT(1)
#define   REG_BYP_DVIFILT					  BIT(2)
#define MAX96751_PWDREG_RX_AUDP_FIFO				  0x2326
#define   HDMI_FIFO_DIFF_MASK					  GENMASK(6, 0)
#define MAX96751_PWDREG_VID_BLANK_DATA0				  0x2328
#define MAX96751_PWDREG_VID_BLANK_DATA1				  0x2329
#define MAX96751_PWDREG_VID_BLANK_DATA2				  0x232a
#define MAX96751_PWDREG_VID_BLANK_DATA3				  0x232b
#define MAX96751_PWDREG_VID_BLANK_DATA4				  0x232c

/* PWDREG INTR */
#define MAX96751_PWDREG_RX_INTR1				  0x2340
#define MAX96751_PWDREG_RX_INTR2				  0x2341
#define MAX96751_PWDREG_RX_INTR3				  0x2342
#define MAX96751_PWDREG_RX_INTR4				  0x2343
#define MAX96751_PWDREG_RX_INTR5				  0x2344
#define MAX96751_PWDREG_RX_INTR6				  0x2345
#define MAX96751_PWDREG_RX_INTR7				  0x2346
#define MAX96751_PWDREG_RX_INTR8				  0x2347
#define MAX96751_PWDREG_RX_INTR10				  0x2349
#define MAX96751_PWDREG_RX_INTR13				  0x234c
#define MAX96751_PWDREG_RX_INTR14				  0x234d
#define MAX96751_PWDREG_RX_INTR1_MASK				  0x2350
#define MAX96751_PWDREG_RX_INTR2_MASK				  0x2351
#define MAX96751_PWDREG_RX_INTR3_MASK				  0x2352
#define MAX96751_PWDREG_RX_INTR4_MASK				  0x2353
#define MAX96751_PWDREG_RX_INTR5_MASK				  0x2354
#define MAX96751_PWDREG_RX_INTR6_MASK				  0x2355
#define MAX96751_PWDREG_RX_INTR7_MASK				  0x2356
#define MAX96751_PWDREG_RX_INTR8_MASK				  0x2357
#define MAX96751_PWDREG_RX_INTR10_MASK				  0x2359
#define MAX96751_PWDREG_RX_INTR12_MASK				  0x235b
#define MAX96751_PWDREG_RX_INTR13_MASK				  0x235c

extern const struct regmap_config max96751_regmap_cfg;

enum max96751_dev_id {
	ID_MAX96751 = 0x83,
};

enum max96751_gmsl_link_id {
	GMSL_LINK_A,
	GMSL_LINK_B,
	GMSL_MAX_LINKS,
};

enum max96751_gmsl_link_type {
	LINK_TYPE_GMSL1,
	LINK_TYPE_GMSL2,
};

enum max96751_gmsl2_link_speed {
	GMSL2_SPEED_3G = 1,
	GMSL2_SPEED_6G = 2,
};

struct max96751 {
	struct regmap *regmap;
	struct device *dev;

	unsigned int id;
	unsigned int rev;

	struct gpio_desc *reset;

	unsigned int gmsl_link_mask;
	unsigned int gmsl_links_used;
	enum max96751_gmsl_link_type gmsl_links_types[GMSL_MAX_LINKS];
	enum max96751_gmsl2_link_speed gmsl2_link_speed;
	bool gmsl2_dual_link;
	bool link_setup_finished;
};

int max96751_dev_init(struct max96751 *max96751, ulong expected_dev_id);

#endif /* _MAX96751_H_ */
