// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright 2026 TechNexion
 *
 * ITE IT6264 LVDS to HDMI bridge driver
 *
 * This driver implements the minimal requirements from the IT6264 Programming
 * Guide, including basic initialization, video setup, and HDCP support.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/hdmi.h>
#include <linux/i2c.h>
#include <linux/media-bus-format.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <drm/display/drm_hdmi_helper.h>
#include <drm/display/drm_hdmi_state_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_edid.h>
#include <drm/drm_of.h>
#include <drm/drm_probe_helper.h>

#include <sound/hdmi-codec.h>

#define IT6264_VENDOR_ID		0x4954
#define IT6264_DEVICE_ID		0x6264

/* -----------------------------------------------------------------------------
 * LVDS registers
 */

 /* LVDS software reset registers */
#define LVDS_REG_SYS_RST		0x05
#define  SOFT_RCLK_RST			BIT(0)
#define  SOFT_SSC_RST			BIT(1)
#define  SOFT_SDM_RST			BIT(2)
#define LVDS_REG_MODE			0x08
#define  REG_CH_NUM			GENMASK(1, 0)
#define  SISO				FIELD_PREP(REG_CH_NUM, 0)
#define  DISO				FIELD_PREP(REG_CH_NUM, 1)
#define  QISO				FIELD_PREP(REG_CH_NUM, 2)
#define  REG_COL_DEP			GENMASK(5, 4)
#define  LVDS_COLOR_DEPTH_18		FIELD_PREP(REG_COL_DEP, 0)
#define  LVDS_COLOR_DEPTH_24		FIELD_PREP(REG_COL_DEP, 1)
#define  LVDS_COLOR_DEPTH_30		FIELD_PREP(REG_COL_DEP, 2)
#define  OUT_MAP			BIT(6)
#define  VESA				BIT(6)
#define  JEIDA				0
#define LVDS_REG_SWAP_CTRL		0x09
#define  REG_LVDS_CH01_IN_SWAP		BIT(4)
#define  REG_LVDS_CH23_IN_SWAP		BIT(5)
#define LVDS_REG_CLK_CTRL1		0x20
#define LVDS_REG_CLK_CTRL2		0x21
#define  LVRX_PWD_ALL			BIT(1)
#define LVDS_REG_PLLRX_CH01		0x70
#define  L01_XP_RSTB			BIT(0)
#define  L01_XP_PWDB			BIT(1)

/*
 * HDMI registers
 *
 * Registers are separated into three banks:
 * 1) bank0: 0x00  ~ 0xFF
 * 2) bank1: 0x110 ~ 0x1FF	(HDMI packet registers)
 * 3) bank2: 0x210 ~ 0x2FF	(HDMI packet registers)
 *
 * Use register HDMI_REG_BANK_SEL @ 0x0F[1:0] to select bank0/1/2:
 * 2b'00 - bank0
 * 2b'01 - bank1
 * 2b'10 - bank2
 */

/***********************/
/* HDMI register bank0 */
/***********************/
#define HDMI_REG_VENDOR_ID		0x00
#define HDMI_REG_DEVICE_ID		0x02
#define HDMI_REG_SW_RST			0x05
#define  SOFTREF_RST			BIT(0)
#define  SOFTA_RST			BIT(1)
#define  SOFTV_RST			BIT(2)
#define  SOFTOCLK_RST			BIT(3)
#define  STOREKM_RST			BIT(4)
#define  AUD_RST			BIT(5)
#define  HDCP_RST			BIT(6)
#define  SPDIF_RST			BIT(7)
#define  AUD_RST_MASK			(SPDIF_RST | SOFTA_RST | AUD_RST )
#define HDMI_REG_SYS_STATUS		0x07
#define  HPDETECT			BIT(1)
#define  RXSENDETECT			BIT(2)
#define  TXVIDSTABLE			BIT(3)
#define  VTMDSSTABLE			BIT(4)
#define HDMI_REG_BANK_CTRL		0x0F
#define  REG_BANK_SEL			GENMASK(1, 0)
#define HDMI_REG_PACKET_EVENT_SEL	0x10
#define  PKT_EVENT_SEL_MASK		GENMASK(3, 0)
#define  AUD_CTS_PACKET			FIELD_PREP(PKT_EVENT_SEL_MASK, 0x8)
#define HDMI_REG_EXT_INT_STS		0x16
#define HDMI_REG_INT_EN_CTRL1		0x19
#define  INT_DDC_CMD_FAIL		BIT(2)
#define  INT_AUD_FIFO_OVER		BIT(5)
#define HDMI_REG_INT_EN_CTRL2		0x1A
#define  EN_PKT_EVENT_INT		BIT(6)
#define HDMI_REG_INT_EN_CTRL3		0x1B
#define HDMI_REG_EXT_INT_EN_CTRL1	0x1D
#define  INT_AUD_MASK			GENMASK(1, 0)
#define  INT_AUD_DECODE_ERR		BIT(0)
#define  INT_NO_AUD_INT			BIT(1)
#define  INT_DDC_BUS_HANG		BIT(3)
#define HDMI_REG_EXT_INT_EN_CTRL2	0x1E
#define HDMI_REG_INPUT_FORMAT		0x90
#define  VIDEO_INPUT_MODE		BIT(0)
#define  DUAL_IN_MODE			BIT(0)
#define HDMI_REG_INPUT_MODE		0x91
#define  IN_COL_MOD			GENMASK(1, 0)
#define  IN_RGB				FIELD_PREP(IN_COL_MOD, 0x0)
#define  IN_YUV422			FIELD_PREP(IN_COL_MOD, 0x1)
#define  IN_YUV444			FIELD_PREP(IN_COL_MOD, 0x2)
#define  IN_YUV420			FIELD_PREP(IN_COL_MOD, 0x3)
#define HDMI_CEC_CTRL_I2C_ADDR		0x9C
#define HDMI_REG_HDMI_MODE		0xC0
#define  TX_HDMI_MODE			1
#define  TX_DVI_MODE			0
#define HDMI_REG_GCP			0xC1
#define  AVMUTE				BIT(0)
#define  HDMI_COL_DEP			GENMASK(6, 4)
#define  HDMI_COLOR_DEPTH_DEF		FIELD_PREP(HDMI_COL_DEP, 0x0)
#define  HDMI_COLOR_DEPTH_24		FIELD_PREP(HDMI_COL_DEP, 0x4)
#define  HDMI_COLOR_DEPTH_30		FIELD_PREP(HDMI_COL_DEP, 0x5)
#define  HDMI_COLOR_DEPTH_36		FIELD_PREP(HDMI_COL_DEP, 0x6)
#define HDMI_REG_PKT_NULL_GENERAL_CTRL	0xC8
#define  ENABLE_PKT			BIT(0)
#define  REPEAT_PKT			BIT(1)
#define  ENABLE_PKTGEN			BIT(4)
#define  REPEAT_PKTGEN			BIT(5)
#define HDMI_REG_LVDS_PORT		0xFB
#define  LVDS_INPUT_CTRL_I2C_ADDR	(0x14 << 1)
#define  LVDS_PORT_EN			BIT(0)

/* HDMI AFE registers */
#define HDMI_REG_AFE_IP_CTRL1		0x80
#define  AFE_IP_RESETB			BIT(7)
#define HDMI_REG_AFE_IP_CTRL2		0x81
#define  AFE_IP_MASK			GENMASK(2, 0)
#define  AFE_IP_EC1			BIT(0)
#define  AFE_IP_ER0			BIT(1)
#define  AFE_IP_GAINBIT			BIT(2)
#define HDMI_REG_AFE_XP_CTRL		0x84
#define  AFE_XP_ER0			BIT(1)
#define  AFE_XP_GAINBIT			BIT(2)
#define  AFE_XP_RESETB			BIT(7)
#define HDMI_REG_AFE_ISW_CTRL		0x87
#define HDMI_REG_AFE_DRV_CTRL		0x88
#define  AFE_DRV_RST			BIT(0)
#define  AFE_DRV_PWD			BIT(1)

/* HDMI System DDC control registers */
#define HDMI_REG_DDC_MASTER_CTRL	0x28
#define  MASTER_SEL_HOST		BIT(0)
#define  MASTER_SEL_HDCP		0
#define HDMI_REG_DDC_HEADER		0x29
#define DDC_HDCP_ADDRESS		0x74
#define HDMI_REG_DDC_REQOFF		0x2A
#define HDMI_REG_DDC_REQCOUNT_LOW	0x2B
#define HDMI_REG_DDC_REQCOUNT_HIGH	0x2C
#define HDMI_REG_DDC_EDIDSEG		0x2D
#define HDMI_REG_DDC_CMD		0x2E
#define DDC_CMD_SEQ_BURSTREAD		0x00
#define DDC_CMD_SEQ_BURSTWRITE		0x01
#define DDC_CMD_LINK_CHKREAD		0x02
#define DDC_CMD_EDID_READ		0x03
#define DDC_CMD_FIFO_CLR		0x09
#define DDC_CMD_GEN_SCLCLK		0x0A
#define DDC_CMD_ABORT			0x0F
#define HDMI_REG_DDC_STATUS		0x2F
#define  DDC_DONE			BIT(7)
#define  DDC_ACT			BIT(6)
#define  DDC_NOACK			BIT(5)
#define  DDC_WAITBUS			BIT(4)
#define  DDC_ARBILOSE			BIT(3)
#define  DDC_ERROR			(DDC_NOACK | DDC_WAITBUS | DDC_ARBILOSE)
#define  DDC_FIFOFULL			BIT(2)
#define  DDC_FIFOEMPTY			BIT(1)
#define HDMI_DDC_FIFO_SIZE		32	/* bytes */
#define HDMI_REG_DDC_READFIFO		0x30

/* HDMI Audio control registers */
#define HDMI_REG_AUD_NCTS_SEL		0xC4
#define  AUD_NCTS_MASK			0x3A
#define HDMI_REG_AVI_INFOFRM_CTRL	0xC7
#define  AUD_INFOFRM_MASK		GENMASK(5, 2)
#define HDMI_REG_AUD_CTRL		0xD8
#define  AUDIO_SEL_MASK			BIT(0)
#define  AUD_SEL_I2S			0
#define  AUD_SEL_SPDIF			BIT(0)
#define  AUDIO_MODE_MASK		BIT(1)
#define  AUD_MODE_I2S			0
#define  AUD_MODE_TDM			BIT(1)
#define HDMI_REG_AUD_FORMAT		0xDA
#define  AUDIO_FMT_MASK			BIT(1)
#define  AUD_LEFT_JUST			0
#define  AUD_RIGHT_JUST			BIT(1)
#define  AUDIO_SWL_MASK			GENMASK(6, 5)
#define  AUD_SAMPLE_LEN_16		FIELD_PREP(AUDIO_SWL_MASK, 0x0)
#define  AUD_SAMPLE_LEN_18		FIELD_PREP(AUDIO_SWL_MASK, 0x1)
#define  AUD_SAMPLE_LEN_20		FIELD_PREP(AUDIO_SWL_MASK, 0x2)
#define  AUD_SAMPLE_LEN_24		FIELD_PREP(AUDIO_SWL_MASK, 0x3)
#define HDMI_REG_AUD_SOURCE		0xDB

/***********************/
/* HDMI register bank1 */
/***********************/

/* NULL packet registers */
/* Header Byte(HB): n = 0 ~ 2 */
#define HDMI_REG_PKT_HB(n)		(0x138 + (n))
/* Packet Byte(PB): n = 0 ~ 27(HDMI_MAX_INFOFRAME_SIZE), n = 0 for checksum */
#define HDMI_REG_PKT_PB(n)		(0x13b + (n))

/* AVI packet registers */
#define HDMI_REG_AVI_DB1		0x158
#define HDMI_REG_AVI_DB2		0x159
#define HDMI_REG_AVI_DB3		0x15a
#define HDMI_REG_AVI_DB4		0x15b
#define HDMI_REG_AVI_DB5		0x15c
#define HDMI_REG_AVI_CSUM		0x15d
#define HDMI_REG_AVI_DB6		0x15e
#define HDMI_REG_AVI_DB7		0x15f
#define HDMI_REG_AVI_DB8		0x160
#define HDMI_REG_AVI_DB9		0x161
#define HDMI_REG_AVI_DB10		0x162
#define HDMI_REG_AVI_DB11		0x163
#define HDMI_REG_AVI_DB12		0x164
#define HDMI_REG_AVI_DB13		0x165
#define HDMI_AVI_DB_CHUNK1_SIZE		(HDMI_REG_AVI_DB5 - HDMI_REG_AVI_DB1 + 1)
#define HDMI_AVI_DB_CHUNK2_SIZE		(HDMI_REG_AVI_DB13 - HDMI_REG_AVI_DB6 + 1)


/* HDMI Audio control registers */
#define HDMI_REG_AUD_CLK_REGEN_PACKET0	0x133
#define HDMI_REG_AUD_CLK_REGEN_PACKET1	0x134
#define HDMI_REG_AUD_CLK_REGEN_PACKET2	0x135
#define AUD_SAMPLE_FREQ_32000		0x1000	/* 4096 */
#define AUD_SAMPLE_FREQ_44100		0x1880	/* 6272 */
#define AUD_SAMPLE_FREQ_48000		0x1800	/* 6144 */
#define AUD_SAMPLE_FREQ_64000		0x2000	/* 8192 */
#define AUD_SAMPLE_FREQ_88200		0x3100	/* 12544 */
#define AUD_SAMPLE_FREQ_96000		0x3000	/* 12288 */
#define AUD_SAMPLE_FREQ_128000		0x4000	/* 16384 */
#define AUD_SAMPLE_FREQ_176400		0x6200	/* 25088 */
#define AUD_SAMPLE_FREQ_192000		0x6000	/* 24576 */
#define HDMI_REG_AUD_CH_ST_CAT		0x1F1
#define HDMI_REG_AUD_CH_ST_SRC		0x1F2
#define HDMI_REG_AUD_CH_ST_FS		0x1F3
#define HDMI_REG_AUD_CH_ST_WL		0x1F4

#define MAX_PIXEL_CLOCK_KHZ		297000
#define HIGH_PIXEL_CLOCK_KHZ		80000

struct it6264 {
	struct device *dev;
	struct i2c_client *hdmi_i2c;
	struct i2c_client *lvds_i2c;
	struct regmap *hdmi_regmap;
	struct regmap *lvds_regmap;
	struct drm_bridge bridge;
	struct drm_bridge *next_bridge;

	int lvds_data_mapping;
	bool lvds_dual_link;
	bool lvds_link12_swap;

	bool bypass_connector;
	bool downstream_panel;
};

static const uint8_t rawEdidData[256] = {
	0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x1E, 0x6D, 0xB8, 0x5A,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x18, 0x01, 0x03, 0x80, 0x30, 0x1B, 0x78,
	0xEA, 0x31, 0x35, 0xA5, 0x55, 0x4E, 0xA1, 0x26, 0x0C, 0x50, 0x54, 0xA5,
	0x4B, 0x00, 0x71, 0x4F, 0x81, 0x80, 0x95, 0x00, 0xB3, 0x00, 0xA9, 0xC0,
	0x81, 0x00, 0x81, 0xC0, 0x90, 0x40, 0x02, 0x3A, 0x80, 0x18, 0x71, 0x38,
	0x2D, 0x40, 0x58, 0x2C, 0x45, 0x00, 0xE0, 0x0E, 0x11, 0x00, 0x00, 0x1E,
	0x00, 0x00, 0x00, 0xFD, 0x00, 0x38, 0x4B, 0x1E, 0x53, 0x0F, 0x00, 0x0A,
	0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0xFC, 0x00, 0x4C,
	0x47, 0x20, 0x49, 0x50, 0x53, 0x20, 0x46, 0x55, 0x4C, 0x4C, 0x48, 0x44,
	0x00, 0x00, 0x00, 0xFF, 0x00, 0x0A, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20,
	0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x01, 0x64, 0x02, 0x03, 0x1D, 0xF1,
	0x4A, 0x90, 0x04, 0x03, 0x01, 0x14, 0x12, 0x05, 0x1F, 0x10, 0x13, 0x23,
	0x09, 0x07, 0x07, 0x83, 0x01, 0x00, 0x00, 0x65, 0x03, 0x0C, 0x00, 0x10,
	0x00, 0x02, 0x3A, 0x80, 0x18, 0x71, 0x38, 0x2D, 0x40, 0x58, 0x2C, 0x45,
	0x00, 0xE0, 0x0E, 0x11, 0x00, 0x00, 0x1E, 0x01, 0x1D, 0x80, 0x18, 0x71,
	0x1C, 0x16, 0x20, 0x58, 0x2C, 0x25, 0x00, 0xE0, 0x0E, 0x11, 0x00, 0x00,
	0x9E, 0x01, 0x1D, 0x00, 0x72, 0x51, 0xD0, 0x1E, 0x20, 0x6E, 0x28, 0x55,
	0x00, 0xE0, 0x0E, 0x11, 0x00, 0x00, 0x1E, 0x8C, 0x0A, 0xD0, 0x8A, 0x20,
	0xE0, 0x2D, 0x10, 0x10, 0x3E, 0x96, 0x00, 0xE0, 0x0E, 0x11, 0x00, 0x00,
	0x18, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0xAE
};

static inline void it6264_lvds_reset(struct it6264 *it)
{
	regmap_write_bits(it->lvds_regmap, LVDS_REG_CLK_CTRL2, LVRX_PWD_ALL, 0x00);
	regmap_write_bits(it->lvds_regmap, LVDS_REG_SYS_RST, SOFT_SSC_RST, SOFT_SSC_RST);

	//lvrx pll on
	regmap_write_bits(it->lvds_regmap, LVDS_REG_PLLRX_CH01, L01_XP_RSTB, L01_XP_RSTB);
	regmap_write_bits(it->lvds_regmap, LVDS_REG_SYS_RST, SOFT_SSC_RST, 0x00);
	regmap_write_bits(it->lvds_regmap, LVDS_REG_PLLRX_CH01, L01_XP_RSTB | L01_XP_PWDB, L01_XP_RSTB | L01_XP_PWDB);

	// Clock Delay & Invert
	regmap_write_bits(it->lvds_regmap, LVDS_REG_CLK_CTRL1, 0x3F, BIT(5) + BIT(4) + BIT(2) + 2);
}

static inline void it6264_lvds_set_interface(struct it6264 *it)
{
	u8 fmt;

	/* color depth */
	regmap_write_bits(it->lvds_regmap, LVDS_REG_MODE, REG_COL_DEP,
						LVDS_COLOR_DEPTH_24);

	if (it->lvds_data_mapping == MEDIA_BUS_FMT_RGB888_1X7X4_SPWG)
		fmt = VESA;
	else
		fmt = JEIDA;

	/* output mapping */
	regmap_write_bits(it->lvds_regmap, LVDS_REG_MODE, OUT_MAP, fmt);

	if (it->lvds_dual_link)
		regmap_write_bits(it->lvds_regmap, LVDS_REG_MODE, REG_CH_NUM, DISO);
	else
		regmap_write_bits(it->lvds_regmap, LVDS_REG_MODE, REG_CH_NUM, SISO);
}

static inline void it6264_lvds_sys_cfg(struct it6264 *it)
{
	regmap_write_bits(it->lvds_regmap, LVDS_REG_SWAP_CTRL, REG_LVDS_CH01_IN_SWAP,
			  it->lvds_link12_swap ? REG_LVDS_CH01_IN_SWAP : 0);
}

static void it6264_lvds_config(struct it6264 *it)
{
	it6264_lvds_reset(it);
	it6264_lvds_set_interface(it);
	it6264_lvds_sys_cfg(it);
}

static inline void it6264_hdmi_config(struct it6264 *it)
{
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_INPUT_FORMAT, VIDEO_INPUT_MODE, DUAL_IN_MODE);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_INPUT_MODE, IN_COL_MOD, IN_RGB);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_GCP, HDMI_COL_DEP, HDMI_COLOR_DEPTH_24);
}

static inline struct it6264 *bridge_to_it6264(struct drm_bridge *bridge)
{
	return container_of(bridge, struct it6264, bridge);
}

static bool it6264_hdmi_writeable_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case HDMI_REG_SW_RST:
	case HDMI_REG_BANK_CTRL:
	case HDMI_REG_DDC_MASTER_CTRL:
	case HDMI_REG_DDC_HEADER:
	case HDMI_REG_DDC_REQOFF:
	case HDMI_REG_DDC_REQCOUNT_LOW:
	case HDMI_REG_DDC_REQCOUNT_HIGH:
	case HDMI_REG_DDC_EDIDSEG:
	case HDMI_REG_DDC_CMD:
	case HDMI_REG_LVDS_PORT:
	case HDMI_REG_AFE_DRV_CTRL:
	case HDMI_REG_AFE_XP_CTRL:
	case HDMI_REG_AFE_ISW_CTRL:
	case HDMI_REG_AFE_IP_CTRL1:
	case HDMI_REG_AFE_IP_CTRL2:
	case HDMI_REG_INPUT_MODE:
	case HDMI_REG_HDMI_MODE:
	case HDMI_REG_GCP:
	case HDMI_REG_PKT_NULL_GENERAL_CTRL:
	case HDMI_REG_AVI_INFOFRM_CTRL:
	case HDMI_REG_PKT_HB(0) ... HDMI_REG_PKT_PB(HDMI_MAX_INFOFRAME_SIZE):
	case HDMI_REG_AVI_DB1:
	case HDMI_REG_AVI_DB2:
	case HDMI_REG_AVI_DB3:
	case HDMI_REG_AVI_DB4:
	case HDMI_REG_AVI_DB5:
	case HDMI_REG_AVI_CSUM:
	case HDMI_REG_AVI_DB6:
	case HDMI_REG_AVI_DB7:
	case HDMI_REG_AVI_DB8:
	case HDMI_REG_AVI_DB9:
	case HDMI_REG_AVI_DB10:
	case HDMI_REG_AVI_DB11:
	case HDMI_REG_AVI_DB12:
	case HDMI_REG_AVI_DB13:
	case HDMI_REG_AUD_CLK_REGEN_PACKET0:
	case HDMI_REG_AUD_CLK_REGEN_PACKET1:
	case HDMI_REG_AUD_CLK_REGEN_PACKET2:
	case HDMI_REG_AUD_CH_ST_CAT:
	case HDMI_REG_AUD_CH_ST_SRC:
	case HDMI_REG_AUD_CH_ST_FS:
	case HDMI_REG_AUD_CH_ST_WL:
		return true;
	default:
		return false;
	}
}

static bool it6264_hdmi_readable_reg(struct device *dev, unsigned int reg)
{
	if (it6264_hdmi_writeable_reg(dev, reg))
		return true;

	switch (reg) {
	case HDMI_REG_VENDOR_ID:
	case HDMI_REG_VENDOR_ID + 1:
	case HDMI_REG_DEVICE_ID:
	case HDMI_REG_DEVICE_ID + 1:
	case HDMI_REG_SYS_STATUS:
	case HDMI_REG_DDC_STATUS:
	case HDMI_REG_DDC_READFIFO:
		return true;
	default:
		return false;
	}
}

static bool it6264_hdmi_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case HDMI_REG_SW_RST:
	case HDMI_REG_SYS_STATUS:
	case HDMI_REG_DDC_STATUS:
	case HDMI_REG_DDC_READFIFO:
		return true;
	default:
		return false;
	}
}

static const struct regmap_range_cfg it6264_hdmi_range_cfg = {
	.range_min = 0x00,
	.range_max = HDMI_REG_AUD_CH_ST_WL,
	.selector_reg = HDMI_REG_BANK_CTRL,
	.selector_mask = REG_BANK_SEL,
	.selector_shift = 1,
	.window_start = 0x00,
	.window_len = 0x100,
};

static const struct regmap_config it6264_hdmi_regmap_config = {
	.name = "it6264-hdmi",
	.reg_bits = 8,
	.val_bits = 8,
	.writeable_reg = it6264_hdmi_writeable_reg,
	.readable_reg = it6264_hdmi_readable_reg,
	.volatile_reg = it6264_hdmi_volatile_reg,
	.max_register = HDMI_REG_AUD_CH_ST_WL,
	.ranges = &it6264_hdmi_range_cfg,
	.num_ranges = 1,
	.cache_type = REGCACHE_MAPLE,
};

static bool it6264_lvds_writeable_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case LVDS_REG_SYS_RST:
	case LVDS_REG_MODE:
	case LVDS_REG_SWAP_CTRL:
	case LVDS_REG_PLLRX_CH01:
		return true;
	default:
		return false;
	}
}

static bool it6264_lvds_readable_reg(struct device *dev, unsigned int reg)
{
	return it6264_lvds_writeable_reg(dev, reg);
}

static bool it6264_lvds_volatile_reg(struct device *dev, unsigned int reg)
{
	return reg == LVDS_REG_SYS_RST;
}

static const struct regmap_config it6264_lvds_regmap_config = {
	.name = "it6264-lvds",
	.reg_bits = 8,
	.val_bits = 8,
	.writeable_reg = it6264_lvds_writeable_reg,
	.readable_reg = it6264_lvds_readable_reg,
	.volatile_reg = it6264_lvds_volatile_reg,
	.max_register = 0x9C,
	.cache_type = REGCACHE_MAPLE,
};

static const char * const it6264_supplies[] = {
	"ivdd10", "ovdd1833", "ovdd33", "tpvcc10", "tpvcc33", "tdvdd10",
	"tavcc10", "avcc10", "avcc33", "apvcc10", "apvcc33"
};

static int it6264_parse_dt(struct it6264 *it)
{
	struct device *dev = it->dev;
	struct device_node *port0, *port1;
	int ret = 0;

	it->lvds_data_mapping = drm_of_lvds_get_data_mapping(dev->of_node);
	if (it->lvds_data_mapping < 0) {
		dev_err(dev, "%pOF: invalid or missing %s DT property: %d\n",
			dev->of_node, "data-mapping", it->lvds_data_mapping);
		return it->lvds_data_mapping;
	}

	it->next_bridge = devm_drm_of_get_bridge(dev, dev->of_node, 2, 0);
	if (IS_ERR(it->next_bridge))
		return dev_err_probe(dev, PTR_ERR(it->next_bridge),
				     "failed to get next bridge\n");

	port0 = of_graph_get_port_by_id(dev->of_node, 0);
	port1 = of_graph_get_port_by_id(dev->of_node, 1);
	if (port0 && port1) {
		int order;

		it->lvds_dual_link = true;
		order = drm_of_lvds_get_dual_link_pixel_order_sink(port0, port1);
		if (order < 0) {
			dev_err(dev,
				"failed to get dual link pixel order: %d\n",
				order);
			ret = order;
		} else if (order == DRM_LVDS_DUAL_LINK_EVEN_ODD_PIXELS) {
			it->lvds_link12_swap = true;
		}
	} else if (port1) {
		ret = -EINVAL;
		dev_err(dev, "single input LVDS port1 is not supported\n");
	} else if (!port0) {
		ret = -EINVAL;
		dev_err(dev, "no input LVDS port\n");
	}

	of_node_put(port0);
	of_node_put(port1);

	return ret;
}

static inline void it6264_hw_reset(struct gpio_desc *reset_gpio)
{
	if (!reset_gpio)
		return;

	gpiod_set_value_cansleep(reset_gpio, 0);
	fsleep(1000);
	gpiod_set_value_cansleep(reset_gpio, 1);
	/* The chip maker says the low pulse should be at least 40ms. */
	fsleep(40000);
	gpiod_set_value_cansleep(reset_gpio, 0);
	/* addtional time to wait the high voltage to be stable */
	fsleep(5000);
}

static inline int it6264_lvds_set_i2c_addr(struct it6264 *it)
{
	int ret;

	ret = regmap_write(it->hdmi_regmap, HDMI_REG_LVDS_PORT,
			   LVDS_INPUT_CTRL_I2C_ADDR);
	if (ret)
		return ret;

	return regmap_write_bits(it->hdmi_regmap, HDMI_REG_LVDS_PORT, LVDS_PORT_EN, LVDS_PORT_EN);
}

static int it6264_check_chipid(struct it6264 *it)
{
	struct device *dev = &it->hdmi_i2c->dev;
	uint16_t vendor_id, device_id;
	int ret;

	ret = regmap_bulk_read(it->hdmi_regmap, HDMI_REG_VENDOR_ID,
				&vendor_id, 2);
	if (ret) {
		dev_err(dev, "read vendor id failed %d\n", ret);
		return ret;
	}
	if (vendor_id != IT6264_VENDOR_ID) {
		dev_err(dev,
			"Invalid hdmi vendor id %04x(expect 0x4954)\n",
			vendor_id);
		return -EINVAL;
	}

	ret = regmap_bulk_read(it->hdmi_regmap, HDMI_REG_DEVICE_ID,
				(uint16_t *)&device_id, 2);
	if (ret) {
		dev_err(dev, "read device id failed %d\n", ret);
		return ret;
	}
	if (device_id != IT6264_DEVICE_ID) {
		dev_err(dev,
			"Invalid hdmi device id %04x(expect 0x6462)\n",
			device_id);
		return -EINVAL;
	}
	return 0;
}

static inline bool it6264_is_input_bus_fmt_valid(int input_fmt)
{
	switch (input_fmt) {
	case MEDIA_BUS_FMT_RGB888_1X7X4_JEIDA:
	case MEDIA_BUS_FMT_RGB888_1X7X4_SPWG:
		return true;
	}
	return false;
}

static enum drm_connector_status it6264_detect(struct it6264 *it)
{
	unsigned int val;

	regmap_read(it->hdmi_regmap, HDMI_REG_SYS_STATUS, &val);
	if (val & HPDETECT || it->bypass_connector)
		return connector_status_connected;
	else
		return connector_status_disconnected;
}

static int it6264_read_edid(void *data, u8 *buf, unsigned int block, size_t len)
{
	struct it6264 *it = data;
	struct regmap *regmap = it->hdmi_regmap;
	unsigned long timeout;
	unsigned int status, count, val;
	unsigned int segment = block >> 1;
	unsigned int start = (block % 2) * EDID_LENGTH;

	regmap_read(regmap, HDMI_REG_SYS_STATUS, &status);
	if (!(status & HPDETECT)) {
		memcpy(buf, rawEdidData, len);
		return 0;
	}

	regmap_write(regmap, HDMI_REG_DDC_MASTER_CTRL, MASTER_SEL_HOST);
	regmap_write_bits(regmap, HDMI_REG_INT_EN_CTRL1, INT_DDC_CMD_FAIL, INT_DDC_CMD_FAIL);
	regmap_write_bits(regmap, HDMI_REG_EXT_INT_EN_CTRL1, INT_DDC_BUS_HANG, INT_DDC_BUS_HANG);
	regmap_write(regmap, HDMI_REG_DDC_HEADER, DDC_ADDR << 1);
	regmap_write(regmap, HDMI_REG_DDC_EDIDSEG, segment);

	while (len) {
		/* clear DDC FIFO */
		regmap_write(regmap, HDMI_REG_DDC_CMD, DDC_CMD_FIFO_CLR);

		timeout = jiffies + msecs_to_jiffies(10);
		do {
			regmap_read(regmap, HDMI_REG_DDC_STATUS, &status);
		} while (!(status & DDC_DONE) && time_before(jiffies, timeout));

		if (!(status & DDC_DONE)) {
			dev_err(&it->hdmi_i2c->dev,
					"failed to clear DDC FIFO\n");
			return -ETIMEDOUT;
		}

		count = len > HDMI_DDC_FIFO_SIZE ? HDMI_DDC_FIFO_SIZE : len;

		/* fire the read command */
		regmap_write(regmap, HDMI_REG_DDC_REQOFF, start);
		regmap_write(regmap, HDMI_REG_DDC_REQCOUNT_LOW, count);
		regmap_write(regmap, HDMI_REG_DDC_CMD, DDC_CMD_EDID_READ);

		start += count;
		len -= count;

		/* wait for reading done */
		timeout = jiffies + msecs_to_jiffies(250);
		do {
			regmap_read(regmap, HDMI_REG_DDC_STATUS, &status);
			if (status & DDC_ERROR) {
				dev_err(&it->hdmi_i2c->dev, "DDC error\n");
				return -EIO;
			}
		} while (!(status & DDC_DONE) && time_before(jiffies, timeout));

		if (!(status & DDC_DONE)) {
			dev_err(&it->hdmi_i2c->dev,
					"failed to read EDID\n");
			return -ETIMEDOUT;
		}

		/* cache to buffer */
		for (; count > 0; count--) {
			regmap_read(regmap, HDMI_REG_DDC_READFIFO, &val);
			*(buf++) = val;
		}
	}

	return 0;
}

static void it6264_bridge_atomic_disable(struct drm_bridge *bridge,
					 struct drm_atomic_state *state)
{
	struct it6264 *it = bridge_to_it6264(bridge);

	regmap_write_bits(it->hdmi_regmap, HDMI_REG_GCP, AVMUTE, AVMUTE);
	regmap_write(it->hdmi_regmap, HDMI_REG_PKT_NULL_GENERAL_CTRL, 0);
	regmap_write(it->hdmi_regmap, HDMI_REG_AFE_DRV_CTRL,
		     AFE_DRV_RST | AFE_DRV_PWD);
}

static int it6264_hdmi_write_infoframe(struct drm_bridge *bridge,
				       enum hdmi_infoframe_type type,
				       const u8 *buffer, size_t len);

static int it6264_panel_write_avi_infoframe(struct drm_bridge *bridge,
					 struct drm_connector *connector,
					 const struct drm_display_mode *mode)
{
	struct hdmi_avi_infoframe frame;
	u8 buffer[HDMI_INFOFRAME_HEADER_SIZE + HDMI_AVI_INFOFRAME_SIZE];
	int ret;

	ret = drm_hdmi_avi_infoframe_from_display_mode(&frame, connector, mode);
	if (ret)
		return ret;

	frame.colorspace = HDMI_COLORSPACE_RGB;
	frame.quantization_range = HDMI_QUANTIZATION_RANGE_FULL;
	ret = hdmi_avi_infoframe_pack(&frame, buffer, sizeof(buffer));
	if (ret < 0)
		return ret;

	return it6264_hdmi_write_infoframe(bridge, HDMI_INFOFRAME_TYPE_AVI,
					 buffer, ret);
}

static void it6264_bridge_atomic_enable(struct drm_bridge *bridge,
					struct drm_atomic_state *state)
{
	struct it6264 *it = bridge_to_it6264(bridge);
	const struct drm_crtc_state *crtc_state;
	struct regmap *regmap = it->hdmi_regmap;
	const struct drm_display_mode *mode;
	struct drm_connector *connector;
	bool is_stable = false;
	struct drm_crtc *crtc;
	unsigned int val;
	bool pclk_high;
	int i, ret;

	connector = drm_atomic_get_new_connector_for_encoder(state,
							     bridge->encoder);
	crtc = drm_atomic_get_new_connector_state(state, connector)->crtc;
	crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	mode = &crtc_state->adjusted_mode;

	regmap_write(regmap, HDMI_REG_HDMI_MODE, TX_HDMI_MODE);

	if (it->downstream_panel)
		ret = it6264_panel_write_avi_infoframe(bridge, connector, mode);
	else
		ret = drm_atomic_helper_connector_hdmi_update_infoframes(connector, state);
	if (ret)
		dev_err(it->dev, "failed to update HDMI infoframes: %d\n", ret);

	/* HDMI AFE setup */
	pclk_high = mode->clock > HIGH_PIXEL_CLOCK_KHZ;
	regmap_write(regmap, HDMI_REG_AFE_DRV_CTRL, AFE_DRV_RST);
	if (pclk_high)
		regmap_write(regmap, HDMI_REG_AFE_XP_CTRL,
			     AFE_XP_GAINBIT | AFE_XP_RESETB);
	else
		regmap_write(regmap, HDMI_REG_AFE_XP_CTRL,
			     AFE_XP_ER0 | AFE_IP_EC1 | AFE_XP_RESETB);
	regmap_write(regmap, HDMI_REG_AFE_ISW_CTRL, 0x05);
	if (pclk_high) {
		regmap_write(regmap, HDMI_REG_AFE_IP_CTRL1, AFE_IP_RESETB);
		regmap_write_bits(regmap, HDMI_REG_AFE_IP_CTRL2, AFE_IP_MASK, AFE_IP_GAINBIT);
	} else {
		regmap_write(regmap, HDMI_REG_AFE_IP_CTRL1, AFE_IP_RESETB);
		regmap_write_bits(regmap, HDMI_REG_AFE_IP_CTRL2, AFE_IP_MASK, AFE_IP_ER0 | AFE_IP_EC1);
	}

	/* HDMI software video reset */
	regmap_write_bits(regmap, HDMI_REG_SW_RST, SOFTV_RST, SOFTV_RST);
	fsleep(1000);
	regmap_write_bits(regmap, HDMI_REG_SW_RST, SOFTV_RST, 0);

	/* reconfigure LVDS and retry several times in case video is instable */
	for (i = 0; i < 3; i++) {
		ret = regmap_read_poll_timeout(regmap, HDMI_REG_SYS_STATUS, val,
					       val & TXVIDSTABLE,
					       20000, 500000);
		if (!ret) {
			is_stable = true;
			break;
		}

		it6264_lvds_config(it);
	}

	if (!is_stable)
		dev_warn(it->dev, "failed to wait for video stable\n");

	/* HDMI AFE reset release and power up */
	regmap_write(regmap, HDMI_REG_AFE_DRV_CTRL, 0);

	regmap_write_bits(regmap, HDMI_REG_GCP, AVMUTE, 0);

	regmap_write(regmap, HDMI_REG_PKT_NULL_GENERAL_CTRL, ENABLE_PKTGEN | REPEAT_PKTGEN);
}

static enum drm_mode_status
it6264_bridge_mode_valid(struct drm_bridge *bridge,
			 const struct drm_display_info *info,
			 const struct drm_display_mode *mode)
{
	unsigned long long rate;

	rate = drm_hdmi_compute_mode_clock(mode, 8, HDMI_COLORSPACE_RGB);
	if (rate == 0)
		return MODE_NOCLOCK;

	return bridge->funcs->hdmi_tmds_char_rate_valid(bridge, mode, rate);
}

static int it6264_bridge_attach(struct drm_bridge *bridge,
				struct drm_encoder *encoder,
				enum drm_bridge_attach_flags flags)
{
	struct it6264 *it = bridge_to_it6264(bridge);
	struct drm_connector *connector;
	struct drm_bridge *next;
	int ret;

	ret = drm_bridge_attach(encoder, it->next_bridge, bridge,
				flags | DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret < 0)
		return ret;

	/* An internal HDMI link must use the terminal panel's modes and type. */
	next = it->next_bridge;
	while (drm_bridge_get_next_bridge(next))
		next = drm_bridge_get_next_bridge(next);
	it->downstream_panel = drm_bridge_is_panel(next);
	if (it->downstream_panel)
		bridge->ops &= ~(DRM_BRIDGE_OP_DETECT | DRM_BRIDGE_OP_EDID |
				 DRM_BRIDGE_OP_HDMI | DRM_BRIDGE_OP_HDMI_AUDIO);
	else
		bridge->ops |= DRM_BRIDGE_OP_DETECT | DRM_BRIDGE_OP_EDID |
			       DRM_BRIDGE_OP_HDMI | DRM_BRIDGE_OP_HDMI_AUDIO;

	if (flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR)
		return 0;

	connector = drm_bridge_connector_init(bridge->dev, encoder);
	if (IS_ERR(connector)) {
		ret = PTR_ERR(connector);
		dev_err(it->dev, "failed to initialize bridge connector: %d\n",
			ret);
		return ret;
	}

	drm_connector_attach_encoder(connector, encoder);

	return 0;
}

static enum drm_connector_status
it6264_bridge_detect(struct drm_bridge *bridge, struct drm_connector *connector)
{
	struct it6264 *it = bridge_to_it6264(bridge);

	return it6264_detect(it);
}

static const struct drm_edid *
it6264_bridge_edid_read(struct drm_bridge *bridge,
			struct drm_connector *connector)
{
	struct it6264 *it = bridge_to_it6264(bridge);

	return drm_edid_read_custom(connector, it6264_read_edid, it);
}

static u32 *
it6264_bridge_atomic_get_input_bus_fmts(struct drm_bridge *bridge,
					struct drm_bridge_state *bridge_state,
					struct drm_crtc_state *crtc_state,
					struct drm_connector_state *conn_state,
					u32 output_fmt,
					unsigned int *num_input_fmts)
{
	struct it6264 *it = bridge_to_it6264(bridge);
	u32 *input_fmts;

	*num_input_fmts = 0;

	if (!it6264_is_input_bus_fmt_valid(it->lvds_data_mapping))
		return NULL;

	input_fmts = kmalloc(sizeof(*input_fmts), GFP_KERNEL);
	if (!input_fmts)
		return NULL;

	input_fmts[0] = it->lvds_data_mapping;
	*num_input_fmts = 1;

	return input_fmts;
}

static enum drm_mode_status
it6264_hdmi_tmds_char_rate_valid(const struct drm_bridge *bridge,
				 const struct drm_display_mode *mode,
				 unsigned long long tmds_rate)
{
	if (mode->clock > MAX_PIXEL_CLOCK_KHZ)
		return MODE_CLOCK_HIGH;
	if (mode->clock < 25000)
		return MODE_CLOCK_LOW;
	if (mode->hdisplay > 1920)
		return MODE_BAD_HVALUE;
	if (mode->vdisplay > 1200)
		return MODE_BAD_VVALUE;
	return MODE_OK;
}

static int it6264_hdmi_clear_infoframe(struct drm_bridge *bridge,
				       enum hdmi_infoframe_type type)
{
	struct it6264 *it = bridge_to_it6264(bridge);

	switch (type) {
	case HDMI_INFOFRAME_TYPE_AVI:
		regmap_write(it->hdmi_regmap, HDMI_REG_AVI_INFOFRM_CTRL, 0);
		break;
	case HDMI_INFOFRAME_TYPE_VENDOR:
		regmap_write(it->hdmi_regmap, HDMI_REG_PKT_NULL_GENERAL_CTRL, 0);
		break;
	default:
		dev_dbg(it->dev, "unsupported HDMI infoframe 0x%x\n", type);
	}

	return 0;
}

static int it6264_hdmi_write_infoframe(struct drm_bridge *bridge,
				       enum hdmi_infoframe_type type,
				       const u8 *buffer, size_t len)
{
	struct it6264 *it = bridge_to_it6264(bridge);
	struct regmap *regmap = it->hdmi_regmap;

	switch (type) {
	case HDMI_INFOFRAME_TYPE_AVI:
		/* write the first AVI infoframe data byte chunk(DB1-DB5) */
		regmap_bulk_write(regmap, HDMI_REG_AVI_DB1,
				  &buffer[HDMI_INFOFRAME_HEADER_SIZE],
				  HDMI_AVI_DB_CHUNK1_SIZE);

		/* write the second AVI infoframe data byte chunk(DB6-DB13) */
		regmap_bulk_write(regmap, HDMI_REG_AVI_DB6,
				  &buffer[HDMI_INFOFRAME_HEADER_SIZE +
					  HDMI_AVI_DB_CHUNK1_SIZE],
				  HDMI_AVI_DB_CHUNK2_SIZE);

		/* write checksum */
		regmap_write(regmap, HDMI_REG_AVI_CSUM, buffer[3]);

		regmap_write(regmap, HDMI_REG_AVI_INFOFRM_CTRL,
			     ENABLE_PKT | REPEAT_PKT);
		break;
	case HDMI_INFOFRAME_TYPE_VENDOR:
		/* write header and payload */
		regmap_bulk_write(regmap, HDMI_REG_PKT_HB(0), buffer, len);

		regmap_write(regmap, HDMI_REG_PKT_NULL_GENERAL_CTRL,
			     ENABLE_PKT | REPEAT_PKT);
		break;
	default:
		dev_dbg(it->dev, "unsupported HDMI infoframe 0x%x\n", type);
	}

	return 0;
}

static int it6264_hdmi_audio_prepare(struct drm_bridge *bridge,
				     struct drm_connector *connector,
				     struct hdmi_codec_daifmt *fmt,
				     struct hdmi_codec_params *hparms)
{
	struct it6264 *it = bridge_to_it6264(bridge);
	unsigned int audio_source, i2s_format = 0;
	unsigned int rate, freq = 0;

	switch (hparms->sample_rate) {
	case 32000:
		rate = AUD_SAMPLE_FREQ_32000;
		freq = 0x03;
		break;
	case 44100:
		rate = AUD_SAMPLE_FREQ_44100;
		freq = 0x00;
		break;
	case 48000:
		rate = AUD_SAMPLE_FREQ_48000;
		freq = 0x02;
		break;
	case 64000:
		rate = AUD_SAMPLE_FREQ_64000;
		freq = 0x0B;
		break;
	case 88200:
		rate = AUD_SAMPLE_FREQ_88200;
		freq = 0x08;
		break;
	case 96000:
		rate = AUD_SAMPLE_FREQ_96000;
		freq = 0x0A;
		break;
	case 128000:
		rate = AUD_SAMPLE_FREQ_128000;
		freq = 0x2B;
		break;
	case 176400:
		rate = AUD_SAMPLE_FREQ_176400;
		freq = 0x0C;
		break;
	case 192000:
		rate = AUD_SAMPLE_FREQ_192000;
		freq = 0x0E;
		break;
	default:
		return -EINVAL;
	}

	switch (hparms->sample_width) {
	case 16:
		i2s_format = AUD_SAMPLE_LEN_16;
		break;
	case 18:
		i2s_format = AUD_SAMPLE_LEN_18;
		break;
	case 20:
		i2s_format = AUD_SAMPLE_LEN_20;
		break;
	case 24:
		i2s_format = AUD_SAMPLE_LEN_24;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt->fmt) {
	case HDMI_I2S:
		audio_source = AUD_SEL_I2S | AUD_MODE_I2S;
		break;
	case HDMI_RIGHT_J:
		audio_source = AUD_SEL_I2S | AUD_MODE_I2S;
		i2s_format += AUD_RIGHT_JUST;
		break;
	case HDMI_LEFT_J:
		audio_source = AUD_SEL_I2S | AUD_MODE_I2S;
		i2s_format += AUD_LEFT_JUST;
		break;
	case HDMI_SPDIF:
		audio_source = AUD_SEL_SPDIF;
		break;
	default:
		return -EINVAL;
	}

	regmap_write(it->hdmi_regmap, HDMI_REG_AUD_CLK_REGEN_PACKET0, rate & 0xFF);
	regmap_write(it->hdmi_regmap, HDMI_REG_AUD_CLK_REGEN_PACKET1, rate >> 8);
	regmap_write(it->hdmi_regmap, HDMI_REG_AUD_CLK_REGEN_PACKET2, 0x00);
	regmap_write(it->hdmi_regmap, HDMI_REG_AUD_CH_ST_CAT, 0x00);
	regmap_write(it->hdmi_regmap, HDMI_REG_AUD_CH_ST_SRC, 0x00);
	regmap_write(it->hdmi_regmap, HDMI_REG_AUD_CH_ST_FS, ((freq & 0x30) << 2) + (freq & 0x0F));
	regmap_write(it->hdmi_regmap, HDMI_REG_AUD_CH_ST_WL, ((~(freq << 4)) & 0xF0) + 0x0B);

	regmap_write_bits(it->hdmi_regmap, HDMI_REG_AUD_FORMAT,
			   AUDIO_FMT_MASK | AUDIO_SWL_MASK, i2s_format);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_AUD_CTRL,
			   AUDIO_SEL_MASK | AUDIO_MODE_MASK, audio_source);

	return drm_atomic_helper_connector_hdmi_update_audio_infoframe(connector,
								       &hparms->cea);
}

static int it6264_hdmi_audio_startup(struct drm_bridge *bridge,
				     struct drm_connector *connector)
{
	struct it6264 *it = bridge_to_it6264(bridge);

	regmap_write_bits(it->hdmi_regmap, HDMI_REG_SW_RST, AUD_RST | SOFTA_RST, 0x00);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_AVI_INFOFRM_CTRL, AUD_INFOFRM_MASK, 0x3C);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_INT_EN_CTRL1, INT_AUD_FIFO_OVER, INT_AUD_FIFO_OVER);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_PACKET_EVENT_SEL, PKT_EVENT_SEL_MASK, AUD_CTS_PACKET);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_INT_EN_CTRL2, EN_PKT_EVENT_INT, EN_PKT_EVENT_INT);
	regmap_write(it->hdmi_regmap, HDMI_REG_EXT_INT_STS, BIT(1) | BIT(0));
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_EXT_INT_EN_CTRL1, INT_AUD_MASK, INT_NO_AUD_INT | INT_AUD_DECODE_ERR);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_AUD_NCTS_SEL, AUD_NCTS_MASK, BIT(1) | BIT(3));
	regmap_write(it->hdmi_regmap, HDMI_REG_AUD_SOURCE, 0x01);
	return 0;
}

static void it6264_hdmi_audio_shutdown(struct drm_bridge *bridge,
				       struct drm_connector *connector)
{
	struct it6264 *it = bridge_to_it6264(bridge);

	regmap_write_bits(it->hdmi_regmap, HDMI_REG_SW_RST, AUD_RST_MASK, SPDIF_RST | AUD_RST | SOFTA_RST);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_AVI_INFOFRM_CTRL, AUD_INFOFRM_MASK, 0x00);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_INT_EN_CTRL1, INT_AUD_FIFO_OVER, 0x00);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_INT_EN_CTRL2, EN_PKT_EVENT_INT, 0x00);
	regmap_write_bits(it->hdmi_regmap, HDMI_REG_EXT_INT_EN_CTRL1, INT_AUD_MASK, 0x00);

	drm_atomic_helper_connector_hdmi_clear_audio_infoframe(connector);
}

static const struct drm_bridge_funcs it6264_bridge_funcs = {
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_reset = drm_atomic_helper_bridge_reset,
	.attach = it6264_bridge_attach,
	.mode_valid = it6264_bridge_mode_valid,
	.atomic_disable = it6264_bridge_atomic_disable,
	.atomic_enable = it6264_bridge_atomic_enable,
	.detect = it6264_bridge_detect,
	.edid_read = it6264_bridge_edid_read,
	.atomic_get_input_bus_fmts = it6264_bridge_atomic_get_input_bus_fmts,
	.hdmi_tmds_char_rate_valid = it6264_hdmi_tmds_char_rate_valid,
	.hdmi_clear_infoframe = it6264_hdmi_clear_infoframe,
	.hdmi_write_infoframe = it6264_hdmi_write_infoframe,
	.hdmi_audio_startup = it6264_hdmi_audio_startup,
	.hdmi_audio_prepare = it6264_hdmi_audio_prepare,
	.hdmi_audio_shutdown = it6264_hdmi_audio_shutdown,
};

static int it6264_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *reset_gpio;
	struct it6264 *it;
	int ret;

	it = devm_drm_bridge_alloc(dev, struct it6264, bridge,
				   &it6264_bridge_funcs);
	if (IS_ERR(it))
		return PTR_ERR(it);

	it->dev = dev;
	it->hdmi_i2c = client;

	ret = it6264_parse_dt(it);
	if (ret)
		return ret;

	it->hdmi_regmap = devm_regmap_init_i2c(client,
					       &it6264_hdmi_regmap_config);
	if (IS_ERR(it->hdmi_regmap))
		return dev_err_probe(dev, PTR_ERR(it->hdmi_regmap),
				     "failed to init I2C regmap for HDMI\n");

	reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset_gpio))
		return dev_err_probe(dev, PTR_ERR(reset_gpio),
				     "failed to get reset gpio\n");

	it->bypass_connector = of_property_read_bool(dev->of_node, "bypass-connector");

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(it6264_supplies),
					     it6264_supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get power supplies\n");

	it6264_hw_reset(reset_gpio);

	ret = it6264_lvds_set_i2c_addr(it);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set I2C addr\n");

	it->lvds_i2c = devm_i2c_new_dummy_device(dev, client->adapter,
						 LVDS_INPUT_CTRL_I2C_ADDR >> 1);
	if (IS_ERR(it->lvds_i2c))
		return dev_err_probe(it->dev, PTR_ERR(it->lvds_i2c),
				     "failed to allocate I2C device for LVDS\n");

	it->lvds_regmap = devm_regmap_init_i2c(it->lvds_i2c,
					       &it6264_lvds_regmap_config);
	if (IS_ERR(it->lvds_regmap))
		return dev_err_probe(dev, PTR_ERR(it->lvds_regmap),
				     "failed to init I2C regmap for LVDS\n");

	ret = it6264_check_chipid(it);
	if (ret)
		return ret;

	it6264_lvds_config(it);
	it6264_hdmi_config(it);

	i2c_set_clientdata(client, it);

	it->bridge.of_node = dev->of_node;
	it->bridge.ops = DRM_BRIDGE_OP_DETECT | DRM_BRIDGE_OP_EDID |
			 DRM_BRIDGE_OP_HDMI;
	it->bridge.type = DRM_MODE_CONNECTOR_HDMIA;
	it->bridge.vendor = "ITE";
	it->bridge.product = "it6264";

	it->bridge.ops |= DRM_BRIDGE_OP_HDMI_AUDIO;
	it->bridge.hdmi_audio_dev = dev;
	it->bridge.hdmi_audio_max_i2s_playback_channels = 2;
	it->bridge.hdmi_audio_i2s_formats = (SNDRV_PCM_FMTBIT_S16_LE |
						  SNDRV_PCM_FMTBIT_S20_3LE |
						  SNDRV_PCM_FMTBIT_S24_3LE |
						  SNDRV_PCM_FMTBIT_S24_LE),
	it->bridge.hdmi_audio_spdif_playback = 1;
	it->bridge.hdmi_audio_dai_port = 2;

	return devm_drm_bridge_add(dev, &it->bridge);
}

static const struct of_device_id it6264_of_match[] = {
	{ .compatible = "ite,it6264", },
	{ }
};
MODULE_DEVICE_TABLE(of, it6264_of_match);

static const struct i2c_device_id it6264_i2c_ids[] = {
	{ "it6264", 0 },
	{ },
};
MODULE_DEVICE_TABLE(i2c, it6264_i2c_ids);

static struct i2c_driver it6264_driver = {
	.probe = it6264_probe,
	.driver = {
		.name = "it6264",
		.of_match_table = it6264_of_match,
	},
	.id_table = it6264_i2c_ids,
};
module_i2c_driver(it6264_driver);

MODULE_AUTHOR("TechNexion");
MODULE_DESCRIPTION("ITE Tech. Inc. it6264 LVDS->HDMI bridge");
MODULE_LICENSE("GPL");
