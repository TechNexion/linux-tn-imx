// SPDX-License-Identifier: GPL-2.0
/*
 * TechNexion TEVR and TEVT camera driver
 *
 * Copyright (C) 2026 TechNexion Inc.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/nvmem-provider.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>
#include <media/mipi-csi2.h>

#include "tevr_tbls.h"

/* Define host command register of TEVR information page */
#define TEVR_REG_INFO_VERSION_MSB					CCI_REG16(0x3000)
#define TEVR_REG_INFO_VERSION_LSB					CCI_REG16(0x3002)
#define TEVR_REG_BOOT_STATE							CCI_REG16(0x3004)
#define TEVR_REG_SENSOR_CHIP_ID						CCI_REG16(0x3008)
#define TEVR_REG_MODEL_NUMBER_0						CCI_REG16(0x300C)
#define TEVR_REG_MODEL_NUMBER_1						CCI_REG16(0x300E)
#define TEVR_REG_MODEL_NUMBER_2						CCI_REG16(0x3010)

/* Define host command register of header page */
#define TEVR_REG_HEADER_1							CCI_REG16(0x4000)
#define TEVR_REG_HEADER_2							CCI_REG16(0x4002)
#define TEVR_REG_HEADER_3							CCI_REG16(0x4004)
#define TEVR_REG_HEADER_4							CCI_REG16(0x4006)
#define TEVR_REG_HEADER_5							CCI_REG16(0x4008)
#define TEVR_REG_HEADER_6							CCI_REG16(0x400A)
#define TEVR_REG_HEADER_7							CCI_REG16(0x400C)
#define TEVR_REG_HEADER_8							CCI_REG16(0x400E)
#define TEVR_REG_HEADER_9							CCI_REG16(0x4010)
#define TEVR_REG_HEADER_10							CCI_REG16(0x4012)
#define TEVR_REG_HEADER_11							CCI_REG16(0x4014)
#define TEVR_REG_HEADER_12							CCI_REG16(0x4016)
#define TEVR_REG_HEADER_13							CCI_REG16(0x4018)
#define TEVR_REG_HEADER_14							CCI_REG16(0x401A)
#define TEVR_REG_HEADER_15							CCI_REG16(0x401C)
#define TEVR_REG_HEADER_16							CCI_REG16(0x401E)
#define TEVR_REG_HEADER_17							CCI_REG16(0x4020)
#define TEVR_REG_HEADER_18							CCI_REG16(0x4022)
#define TEVR_REG_HEADER_19							CCI_REG16(0x4024)
#define TEVR_REG_HEADER_20							CCI_REG16(0x4026)
#define TEVR_REG_HEADER_21							CCI_REG16(0x4028)
#define TEVR_REG_HEADER_22							CCI_REG16(0x402A)
#define TEVR_REG_HEADER_23							CCI_REG16(0x402C)
#define TEVR_REG_HEADER_24							CCI_REG16(0x402E)
#define TEVR_REG_HEADER_25							CCI_REG16(0x4030)
#define TEVR_REG_HEADER_26							CCI_REG16(0x4032)
#define TEVR_REG_HEADER_27							CCI_REG16(0x4034)
#define TEVR_REG_HEADER_28							CCI_REG16(0x4036)
#define TEVR_REG_HEADER_29							CCI_REG16(0x4038)
#define TEVR_REG_HEADER_30							CCI_REG16(0x403A)
#define TEVR_REG_HEADER_31							CCI_REG16(0x403C)
#define TEVR_REG_HEADER_32							CCI_REG16(0x403E)
#define TEVR_REG_HEADER_33							CCI_REG16(0x4040)
#define TEVR_REG_HEADER_34							CCI_REG16(0x4042)
#define TEVR_REG_HEADER_35							CCI_REG16(0x4044)
#define TEVR_REG_HEADER_36							CCI_REG16(0x4046)
#define TEVR_REG_HEADER_37							CCI_REG16(0x4048)
#define TEVR_REG_HEADER_38							CCI_REG16(0x404A)
#define TEVR_REG_HEADER_39							CCI_REG16(0x404C)
#define TEVR_REG_HEADER_40							CCI_REG16(0x404E)
#define TEVR_REG_HEADER_41							CCI_REG16(0x4050)
#define TEVR_REG_HEADER_42							CCI_REG16(0x4052)
#define TEVR_REG_HEADER_43							CCI_REG16(0x4054)
#define TEVR_REG_HEADER_44							CCI_REG16(0x4056)
#define TEVR_REG_HEADER_45							CCI_REG16(0x4058)
#define TEVR_REG_HEADER_46							CCI_REG16(0x405A)
#define TEVR_REG_HEADER_47							CCI_REG16(0x405C)
#define TEVR_REG_HEADER_48							CCI_REG16(0x405E)
#define TEVR_REG_HEADER_49							CCI_REG16(0x4060)
#define TEVR_REG_HEADER_50							CCI_REG16(0x4062)
#define TEVR_REG_HEADER_51							CCI_REG16(0x4064)
#define TEVR_REG_HEADER_52							CCI_REG16(0x4066)
#define TEVR_REG_HEADER_53							CCI_REG16(0x4068)
#define TEVR_REG_HEADER_54							CCI_REG16(0x406A)
#define TEVR_REG_HEADER_55							CCI_REG16(0x406C)
#define TEVR_REG_HEADER_56							CCI_REG16(0x406E)
#define TEVR_REG_HEADER_57							CCI_REG16(0x4070)
#define TEVR_REG_HEADER_58							CCI_REG16(0x4072)
#define TEVR_REG_HEADER_59							CCI_REG16(0x4074)
#define TEVR_REG_HEADER_60							CCI_REG16(0x4076)
#define TEVR_REG_HEADER_61							CCI_REG16(0x4078)
#define TEVR_REG_HEADER_62							CCI_REG16(0x407A)
#define TEVR_REG_HEADER_63							CCI_REG16(0x407C)

/* DTP reads use the command address with an explicit transfer length. */
#define TEVR_CMD_DTP_READ							CCI_REG16(0x4100)

/* DTP request: command (BE16), file offset (BE32), length (BE16). */
#define TEVR_DTP_REQ_COMMAND						0U
#define TEVR_DTP_REQ_OFFSET							2U
#define TEVR_DTP_REQ_LEN_OFFSET						6U
#define TEVR_DTP_REQ_SIZE							8U

#define TEVR_DTP_PAYLOAD_SIZE_OFFSET				17U
#define TEVR_DTP_HEADER_SIZE						25U

/* DTP transfer limits. */
#define TEVR_DTP_MAX_SIZE							65536U
#define TEVR_DTP_CHUNK_SIZE							256U

/* Define host command register of sensor control page. */
#define TEVR_REG_SENSOR_MODE_SELECT					CCI_REG16(0x6000)
#define TEVR_SENSOR_MODE_STANDBY					0U
#define TEVR_SENSOR_MODE_STREAMING					1U
#define TEVR_REG_SENSOR_X_OUTPUT_SIZE				CCI_REG16(0x6002)
#define TEVR_REG_SENSOR_Y_OUTPUT_SIZE				CCI_REG16(0x6004)
#define TEVR_REG_SENSOR_X_OUTPUT_OFFSET				CCI_REG16(0x6006)
#define TEVR_REG_SENSOR_Y_OUTPUT_OFFSET				CCI_REG16(0x6008)
#define TEVR_REG_SENSOR_BINNING_CONFIGURATION		CCI_REG16(0x600A)
#define TEVR_SENSOR_BINNING_NORMAL					0x11U
#define TEVR_REG_SENSOR_EXPOSURE_T1					CCI_REG32(0x600C)
#define TEVR_REG_SENSOR_EXPOSURE_T1_MAX				CCI_REG32(0x6010)
#define TEVR_REG_SENSOR_EXPOSURE_T1_MIN				CCI_REG32(0x6014)
#define TEVR_REG_SENSOR_EXPOSURE_T2					CCI_REG32(0x6018)
#define TEVR_REG_SENSOR_EXPOSURE_T2_MAX				CCI_REG32(0x601C)
#define TEVR_REG_SENSOR_EXPOSURE_T2_MIN				CCI_REG32(0x6020)
#define TEVR_REG_SENSOR_T1_TO_T2_DIST_CTRL			CCI_REG16(0x6024)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T1				CCI_REG16(0x6026)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T1_MAX			CCI_REG16(0x6028)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T1_MIN			CCI_REG16(0x602A)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T2				CCI_REG16(0x602C)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T2_MAX			CCI_REG16(0x602E)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T2_MIN			CCI_REG16(0x6030)
#define TEVR_REG_SENSOR_TEST_PATTERN_MODES			CCI_REG16(0x6032)
#define TEVR_TEST_PATTERN_DISABLE					0U
#define TEVR_TEST_PATTERN_SOLID_COLOR				1U
#define TEVR_TEST_PATTERN_COLOR_BARS				2U
#define TEVR_TEST_PATTERN_GREY_COLOR				3U
#define TEVR_TEST_PATTERN_PN9						4U
#define TEVR_TEST_PATTERN_COLOR_TILE				5U
#define TEVR_REG_TEST_DATA_RED						CCI_REG16(0x6034)
#define TEVR_REG_TEST_DATA_GREENR					CCI_REG16(0x6036)
#define TEVR_REG_TEST_DATA_BLUE						CCI_REG16(0x6038)
#define TEVR_REG_TEST_DATA_GREENB					CCI_REG16(0x603A)
#define TEVR_REG_TEST_DATA_COLOR_MAX				CCI_REG16(0x603C)
#define TEVR_REG_TEST_DATA_COLOR_MIN				CCI_REG16(0x603E)
#define TEVR_REG_IMAGE_MODES						CCI_REG16(0x6040)
#define TEVR_IMAGE_MODE_NORMAL						0U
#define TEVR_IMAGE_MODE_LI_HDR						1U
#define TEVR_REG_TRIGGER_MODES						CCI_REG16(0x6042)
#define TEVR_REG_MIPI_DATA_RATE						CCI_REG16(0x6044)
#define TEVR_REG_DIGITAL_GAIN_GREENR				CCI_REG16(0x6046)
#define TEVR_REG_DIGITAL_GAIN_BLUE					CCI_REG16(0x6048)
#define TEVR_REG_DIGITAL_GAIN_RED					CCI_REG16(0x604A)
#define TEVR_REG_DIGITAL_GAIN_GREENB				CCI_REG16(0x604C)
#define TEVR_REG_DIGITAL_GAIN_COLOR_MAX				CCI_REG16(0x604E)
#define TEVR_REG_DIGITAL_GAIN_COLOR_MIN				CCI_REG16(0x6050)
#define TEVR_REG_SHORT_DIGITAL_GAIN_GREENR			CCI_REG16(0x6052)
#define TEVR_REG_SHORT_DIGITAL_GAIN_BLUE			CCI_REG16(0x6054)
#define TEVR_REG_SHORT_DIGITAL_GAIN_RED				CCI_REG16(0x6056)
#define TEVR_REG_SHORT_DIGITAL_GAIN_GREENB			CCI_REG16(0x6058)
#define TEVR_REG_SHORT_DIGITAL_GAIN_COLOR_MAX		CCI_REG16(0x605A)
#define TEVR_REG_SHORT_DIGITAL_GAIN_COLOR_MIN		CCI_REG16(0x605C)
#define TEVR_REG_IMAGE_ORIENTATION					CCI_REG16(0x605E)
#define TEVR_REG_SENSOR_FRAME_LENGTH_LINES			CCI_REG16(0x6060)
#define TEVR_REG_SENSOR_FRAME_LENGTH_LINES_MAX		CCI_REG16(0x6062)
#define TEVR_REG_SENSOR_FRAME_LENGTH_LINES_MIN		CCI_REG16(0x6064)
#define TEVR_REG_SENSOR_LINE_LENGTH_PCK				CCI_REG16(0x6066)
#define TEVR_REG_SENSOR_LINE_LENGTH_PCK_MAX			CCI_REG16(0x6068)
#define TEVR_REG_SENSOR_LINE_LENGTH_PCK_MIN			CCI_REG16(0x606A)
#define TEVR_REG_SENSOR_CSI_LANE_MODE				CCI_REG16(0x606C)
#define TEVR_CSI_1_LANE_MODE						0U
#define TEVR_CSI_2_LANE_MODE						1U
#define TEVR_CSI_4_LANE_MODE						3U

#define TEVR_REG_SENSOR_FRAME_COUNT					CCI_REG16(0x606E)
#define TEVR_REG_SENSOR_STANDBY_CONTROLLED_BY_GPI	CCI_REG16(0x6070)
#define TEVR_REG_SENSOR_VT_PIX_CLK_DIV				CCI_REG16(0x6072)
#define TEVR_REG_SENSOR_VT_SYS_CLK_DIV				CCI_REG16(0x6074)
#define TEVR_REG_SENSOR_VT_PRE_PLL_CLK_DIV			CCI_REG16(0x6076)
#define TEVR_REG_SENSOR_VT_PLL_MULTIPLIER			CCI_REG16(0x6078)
#define TEVR_REG_SENSOR_OP_PIX_CLK_DIV				CCI_REG16(0x607A)
#define TEVR_REG_SENSOR_OP_SYS_CLK_DIV				CCI_REG16(0x607C)
#define TEVR_REG_SENSOR_OP_PRE_PLL_CLK_DIV			CCI_REG16(0x607E)
#define TEVR_REG_SENSOR_OP_PLL_MULTIPLIER			CCI_REG16(0x6080)
#define TEVR_REG_SENSOR_FRAMES_PER_SECOND			CCI_REG16(0x6082)
#define TEVR_REG_SENSOR_VT_PIXEL_CLOCK				CCI_REG32(0x6084)
#define TEVR_REG_SENSOR_OP_PIXEL_CLOCK				CCI_REG32(0x6088)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T1			CCI_REG16(0x608C)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T1_MAX		CCI_REG16(0x608E)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T1_MIN		CCI_REG16(0x6090)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T2			CCI_REG16(0x6092)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T2_MAX		CCI_REG16(0x6094)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T2_MIN		CCI_REG16(0x6096)
#define TEVR_REG_SENSOR_CSI_DATA_FORMAT				CCI_REG16(0x6098)

#define DEFAULT_HEADER_VERSION						3U
#define TEVR_BOOT_TIME								800U
#define TEVR_CTRL_READ_RETRIES						5U
#define TEVR_CTRL_RETRY_DELAY_MS					50U
#define TOTAL_MICROSEC_PERSEC						1000000U

#define TEVR_BSL_MODE_NORMAL_IDX					0U
#define TEVR_BSL_MODE_FLASH_IDX						1U

#define V4L2_CID_USER_TEVR_BASE						(V4L2_CID_USER_BASE + 0x2000)
#define V4L2_CID_TEVR_BSL_MODE						(V4L2_CID_USER_TEVR_BASE + 0)
#define V4L2_CID_TEVR_FPS							(V4L2_CID_USER_TEVR_BASE + 1)
#define V4L2_CID_TEVR_SENSOR_ID						(V4L2_CID_USER_TEVR_BASE + 2)

struct header_info {
	u8 header_version;
	u16 content_offset;
	u16 sensor_type;
	u8 sensor_fuseid[16];
	u8 product_name[64];
	u8 lens_id[16];
	u16 fix_checksum;
	u8 tn_fw_version[2];
	u16 vendor_fw_version;
	u16 custom_number;
	u8 build_year;
	u8 build_month;
	u8 build_day;
	u8 build_hour;
	u8 build_minute;
	u8 build_second;
	u16 mipi_datarate;
	u32 content_len;
	u16 content_checksum;
	u16 total_checksum;
} __attribute__((packed));

/*
 * Source pad 0 carries stream 0 (image, long exposure T1 in LI-HDR) and
 * stream 1 (LI-HDR short exposure T2, virtual channel 1) from internal pads.
 */
enum tevr_pads {
	TEVR_PAD_SRC,
	TEVR_PAD_IMG,
	TEVR_PAD_IMG_SHORT,
	TEVR_PAD_NUM,
};

enum tevr_streams {
	TEVR_STREAM_IMG,
	TEVR_STREAM_IMG_SHORT,
	TEVR_STREAM_NUM,
};

struct tevr {
	struct v4l2_subdev sd;
	struct media_pad pads[TEVR_PAD_NUM];
	u64 enabled_streams;
	struct v4l2_mbus_framefmt fmt;
	/* Immutable snapshot, published only after a complete probe-time read. */
	u8 *dtp_blob;
	size_t dtp_size;

	struct regmap *regmap;
	struct header_info *header_info;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *host_pwdn_gpio;
	struct gpio_desc *standby_gpio;

	u16 chip_id;
	u8 bpp;
	int data_lanes;
	u64 *supported_link_freqs;
	unsigned int nr_supported_link_freqs;
	s64 link_freq_menu[1];
	int noncontinuous_clock;
	u8 selected_sensor;
	u8 selected_mode;
	bool supports_over_4k_res;
	bool hw_reset_mode;
	int trigger_mode;
	int vc_id;

	/* V4L2 Controls */
	struct v4l2_ctrl_handler ctrl_handler;
	bool setting_up_controls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *bsl;
	struct v4l2_ctrl *fps;
	struct v4l2_ctrl *sensor_id;
	struct v4l2_ctrl *hdr_mode;
};

static inline struct tevr *to_tevr(struct v4l2_subdev *_sd)
{
	return container_of(_sd, struct tevr, sd);
}

/* Write then read with repeated START and no intermediate STOP. */
static int tevr_i2c_write_read(struct tevr *tevr, u8 *request, u16 request_size,
			       u8 *data, u16 size)
{
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	u16 flags = client->flags & I2C_CLIENT_TEN ? I2C_M_TEN : 0;
	struct i2c_msg msgs[2] = {
		{ .addr = client->addr,
		  .flags = flags,
		  .buf = request,
		  .len = request_size },
		{ .addr = client->addr,
		  .flags = flags | I2C_M_RD,
		  .buf = data,
		  .len = size },
	};
	int ret;

	if (!request || !request_size || !data || !size)
		return -EINVAL;
	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret == ARRAY_SIZE(msgs))
		return 0;
	/* A partial transfer is an error. */
	if (ret >= 0)
		ret = -EIO;
	dev_err(&client->dev, "I2C write/read failed: %d\n", ret);
	return ret;
}

/* Get bayer order based on flip setting. */
static u32 tevr_get_format_code(struct tevr *tevr, u32 code)
{
	unsigned int i;

	for (i = 0; i < tevr_sensor_table[tevr->selected_sensor].code_list_size;
	     i++)
		if (tevr_sensor_table[tevr->selected_sensor].code_list[i] ==
		    code)
			break;

	if (i >= tevr_sensor_table[tevr->selected_sensor].code_list_size)
		i = 0;

	i = (i & ~3) | (tevr->vflip->val ? 2 : 0) | (tevr->hflip->val ? 1 : 0);

	return tevr_sensor_table[tevr->selected_sensor].code_list[i];
}

/* -----------------------------------------------------------------------------
* Power management
*/

static int tevr_check_boot_state(struct tevr *tevr)
{
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	u8 timeout = 0;
	u64 val;
	int ret = 0;

	while (timeout < 20) {
		ret = cci_read(tevr->regmap, TEVR_REG_BOOT_STATE, &val, NULL);
		if (val == 0x04)
			break;
		dev_dbg(&client->dev, "bootup state: 0x%02X\n", (uint8_t)val);
		if (++timeout >= 20) {
			dev_err(&client->dev, "bootup timeout: state: 0x%02X\n",
				(uint8_t)val);
			ret = -EINVAL;
		}
		msleep(20);
	}

	return ret;
}

static int tevr_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct tevr *tevr = to_tevr(sd);
	int ret;

	gpiod_set_value_cansleep(tevr->host_pwdn_gpio, 1);
	gpiod_set_value_cansleep(tevr->reset_gpio, 1);
	msleep(TEVR_BOOT_TIME);

	ret = tevr_check_boot_state(tevr);
	if (ret != 0) {
		goto error;
	}

	return 0;

error:
	gpiod_set_value_cansleep(tevr->reset_gpio, 0);
	gpiod_set_value_cansleep(tevr->host_pwdn_gpio, 0);
	return ret;
}

static int tevr_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct tevr *tevr = to_tevr(sd);

	gpiod_set_value_cansleep(tevr->reset_gpio, 0);
	gpiod_set_value_cansleep(tevr->standby_gpio, 0);
	gpiod_set_value_cansleep(tevr->host_pwdn_gpio, 0);

	return 0;
}

/* -----------------------------------------------------------------------------
* Subdev operations
*/

static int tevr_power(struct v4l2_subdev *sd, int on)
{
	dev_dbg(sd->dev, "%s() [%d]\n", __func__, on);
	if (on)
		return tevr_power_on(sd->dev);
	else
		return tevr_power_off(sd->dev);
}

static int tevr_set_framefmt(struct tevr *tevr, struct v4l2_subdev_state *state)
{
	const struct v4l2_mbus_framefmt *format;
	const struct v4l2_rect *crop;
	int ret = 0;

	format = v4l2_subdev_state_get_format(state, 0);
	crop = v4l2_subdev_state_get_crop(state, 0);

	switch (format->code) {
	case MEDIA_BUS_FMT_SRGGB10_1X10:
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	case MEDIA_BUS_FMT_SBGGR10_1X10:
		tevr->bpp = 10;
		break;
	case MEDIA_BUS_FMT_SRGGB12_1X12:
	case MEDIA_BUS_FMT_SGRBG12_1X12:
	case MEDIA_BUS_FMT_SGBRG12_1X12:
	case MEDIA_BUS_FMT_SBGGR12_1X12:
		tevr->bpp = 12;
		break;
	default:
		tevr->bpp = 10;
		break;
	}

	return ret;
}

static int tevr_configure_lanes(struct tevr *tevr)
{
	u8 lane_mode;

	/* Use the active lane count from DT, not the sensor maximum. */
	switch (tevr->data_lanes) {
	case 1:
		lane_mode = TEVR_CSI_1_LANE_MODE;
		break;
	case 2:
		lane_mode = TEVR_CSI_2_LANE_MODE;
		break;
	case 4:
		lane_mode = TEVR_CSI_4_LANE_MODE;
		break;
	default:
		return -EINVAL;
	}

	return cci_write(tevr->regmap, TEVR_REG_SENSOR_CSI_LANE_MODE,
			 lane_mode, NULL);
}

/* LI-HDR when the short exposure stream is routed */
static bool tevr_li_hdr(struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_route *route;

	for_each_active_route(&state->routing, route)
		if (route->source_stream == TEVR_STREAM_IMG_SHORT)
			return true;

	return false;
}

static int tevr_start_streaming(struct tevr *tevr,
				struct v4l2_subdev_state *state)
{
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	const struct resolution *mode =
		&tevr_sensor_table[tevr->selected_sensor]
			 .res_list[tevr->selected_mode];
	int ret;

	/* the short picture only exists in LI-HDR */
	if (tevr_li_hdr(state) &&
	    tevr->hdr_mode->val != TEVR_IMAGE_MODE_LI_HDR)
		return -EINVAL;

	/* set the HDR mode; before the size writes */
	ret = cci_write(tevr->regmap, TEVR_REG_IMAGE_MODES,
			tevr->hdr_mode->val, NULL);
	if (ret)
		return ret;

	ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_BINNING_CONFIGURATION,
			TEVR_SENSOR_BINNING_NORMAL, NULL);
	if (ret)
		return ret;

	/* MCU applies the window and offsets for this size and binning. */
	ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_X_OUTPUT_SIZE,
			mode->width, NULL);
	if (ret)
		return ret;

	ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_Y_OUTPUT_SIZE,
			mode->height, NULL);
	if (ret)
		return ret;

	ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_BINNING_CONFIGURATION,
			mode->binning, NULL);
	if (ret)
		return ret;

	/* wait for MCU before streaming */
	msleep(200);

	/* Apply format and crop settings. */
	ret = tevr_set_framefmt(tevr, state);
	if (ret) {
		dev_err(&client->dev, "%s failed to set frame format: %d\n",
			__func__, ret);
		return ret;
	}

	/* Apply customized values from user */
	tevr->setting_up_controls = true;
	ret = __v4l2_ctrl_handler_setup(tevr->sd.ctrl_handler);
	tevr->setting_up_controls = false;
	if (ret)
		return ret;

	/* set stream on register */
	ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_MODE_SELECT,
			TEVR_SENSOR_MODE_STREAMING, NULL);
	if (ret)
		return ret;

	/* vflip and hflip cannot change during streaming */
	__v4l2_ctrl_grab(tevr->vflip, true);
	__v4l2_ctrl_grab(tevr->hflip, true);
	__v4l2_ctrl_grab(tevr->hdr_mode, true);

	return 0;
}

static void tevr_stop_streaming(struct tevr *tevr)
{
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	int ret;

	/* set stream off register */
	ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_MODE_SELECT,
			TEVR_SENSOR_MODE_STANDBY, NULL);
	if (ret)
		dev_err(&client->dev, "%s failed to set stream\n", __func__);

	__v4l2_ctrl_grab(tevr->vflip, false);
	__v4l2_ctrl_grab(tevr->hflip, false);
	__v4l2_ctrl_grab(tevr->hdr_mode, false);
}

static int tevr_enable_streams(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state, u32 pad,
			       u64 streams_mask)
{
	struct tevr *tevr = to_tevr(sd);
	int ret;

	dev_dbg(sd->dev, "%s() streams [%llx]\n", __func__, streams_mask);

	/* the sensor sends all routed streams at once */
	if (!tevr->enabled_streams) {
		ret = tevr_start_streaming(tevr, state);
		if (ret)
			return ret;
	}
	tevr->enabled_streams |= streams_mask;

	return 0;
}

static int tevr_disable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state, u32 pad,
				u64 streams_mask)
{
	struct tevr *tevr = to_tevr(sd);

	dev_dbg(sd->dev, "%s() streams [%llx]\n", __func__, streams_mask);

	/* the sensor stops all routed streams at once */
	if (tevr->enabled_streams) {
		tevr_stop_streaming(tevr);
		tevr->enabled_streams = 0;
	}

	return 0;
}

static int tevr_enum_mbus_code(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_mbus_code_enum *code)
{
	struct tevr *tevr = to_tevr(sd);
	const struct sensor_info *sensor =
		&tevr_sensor_table[tevr->selected_sensor];

	if (code->index >= (sensor->code_list_size / 4))
		return -EINVAL;

	dev_dbg(sd->dev, "%s()\n", __func__);

	code->code =
		tevr_get_format_code(tevr, sensor->code_list[code->index * 4]);

	return 0;
}

static int tevr_enum_frame_size(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_frame_size_enum *fse)
{
	struct tevr *tevr = to_tevr(sd);
	const struct sensor_info *sensor =
		&tevr_sensor_table[tevr->selected_sensor];
	u32 code;

	if (fse->index >= sensor->res_list_size)
		return -EINVAL;

	code = tevr_get_format_code(tevr, fse->code);
	if (fse->code != code)
		return -EINVAL;

	dev_dbg(sd->dev, "%s(), index [%u]\n", __func__, fse->index);

	if (!tevr->supports_over_4k_res &&
	    sensor->res_list[fse->index].width > 4096)
		return -EINVAL;

	fse->min_width = fse->max_width = sensor->res_list[fse->index].width;
	fse->min_height = fse->max_height = sensor->res_list[fse->index].height;

	dev_dbg(sd->dev, "%s(), w [%u] h [%u]\n", __func__, fse->min_width,
		fse->min_height);

	return 0;
}

static int tevr_enum_frame_interval(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state,
				    struct v4l2_subdev_frame_interval_enum *fie)
{
	struct tevr *tevr = to_tevr(sd);
	const struct sensor_info *sensor =
		&tevr_sensor_table[tevr->selected_sensor];
	int i;

	dev_dbg(sd->dev, "%s() index [%u]\n", __func__, fie->index);

	u32 code = tevr_get_format_code(tevr, fie->code);

	if (fie->code != code)
		return -EINVAL;

	for (i = 0; i < sensor->res_list_size; i++) {
		if ((fie->width == sensor->res_list[i].width) &&
		    (fie->height == sensor->res_list[i].height)) {
			if (fie->index >= sensor->res_list[i].framerates_size)
				return -EINVAL;

			fie->interval.numerator = 1;
			fie->interval.denominator =
				sensor->res_list[i].framerates[fie->index];
			return 0;
		}
	}

	return -EINVAL;
}

/* both pictures have the same format */
static void tevr_propagate_fmt(struct v4l2_subdev_state *state,
			       const struct v4l2_mbus_framefmt *fmt)
{
	struct v4l2_subdev_route *route;

	for_each_active_route(&state->routing, route) {
		*v4l2_subdev_state_get_format(state, route->sink_pad,
					      route->sink_stream) = *fmt;
		*v4l2_subdev_state_get_format(state, route->source_pad,
					      route->source_stream) = *fmt;
	}
}

static int tevr_set_pad_format(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_format *fmt)
{
	struct tevr *tevr = to_tevr(sd);
	const struct sensor_info *sensor =
		&tevr_sensor_table[tevr->selected_sensor];
	struct v4l2_mbus_framefmt *format;
	int i;

	dev_dbg(sd->dev, "%s()\n", __func__);

	for (i = 0; i < sensor->res_list_size; i++) {
		if (fmt->format.width == sensor->res_list[i].width &&
		    fmt->format.height == sensor->res_list[i].height)
			break;
	}

	if (i >= sensor->res_list_size) {
		return -EINVAL;
	}

	/* Bayer order varies with flips */
	fmt->format.code = tevr_get_format_code(tevr, fmt->format.code);
	fmt->format.width = sensor->res_list[i].width;
	fmt->format.height = sensor->res_list[i].height;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc =
		V4L2_MAP_YCBCR_ENC_DEFAULT(fmt->format.colorspace);
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func =
		V4L2_MAP_XFER_FUNC_DEFAULT(fmt->format.colorspace);
	memset(fmt->format.reserved, 0, sizeof(fmt->format.reserved));

	tevr_propagate_fmt(state, &fmt->format);
	format = v4l2_subdev_state_get_format(state, TEVR_PAD_SRC,
					      TEVR_STREAM_IMG);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		tevr->selected_mode = i;
		tevr->fmt = *format;
	}

	return 0;
}

static int tevr_get_selection(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_selection *sel)
{
	struct tevr *tevr = to_tevr(sd);
	const struct sensor_info *sensor =
		&tevr_sensor_table[tevr->selected_sensor];
	int index = 0;
	struct v4l2_mbus_framefmt *fmt;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		fmt = v4l2_subdev_state_get_format(state, sel->pad);
		if (!fmt)
			return -EINVAL;

		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = fmt->width;
		sel->r.height = fmt->height;

		dev_dbg(sd->dev, "%s() crop selection [%d, %d, %d, %d]\n",
			__func__, sel->r.top, sel->r.left, sel->r.width,
			sel->r.height);
		return 0;

	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = sensor->res_list[index].width;
		sel->r.height = sensor->res_list[index].height;

		dev_dbg(sd->dev, "%s() bounds selection [%d, %d, %d, %d]\n",
			__func__, sel->r.top, sel->r.left, sel->r.width,
			sel->r.height);
		return 0;
	}

	return -EINVAL;
}

static int tevr_get_frame_interval(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_interval *fi)
{
	struct tevr *tevr = to_tevr(sd);

	if (fi->pad != 0)
		return -EINVAL;

	dev_dbg(sd->dev, "%s()\n", __func__);

	fi->interval.numerator = 1;
	fi->interval.denominator = tevr->fps->cur.val * fi->interval.numerator;
	return 0;
}

static int tevr_set_frame_interval(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_interval *fi)
{
	struct tevr *tevr = to_tevr(sd);
	const struct sensor_info *sensor =
		&tevr_sensor_table[tevr->selected_sensor];
	unsigned int max_fps, min_fps;
	unsigned int fps =
		fi->interval.numerator ?
			fi->interval.denominator / fi->interval.numerator :
			fi->interval.denominator;

	if (fi->pad != 0)
		return -EINVAL;

	dev_dbg(sd->dev, "%s()\n", __func__);

	max_fps = sensor->res_list[tevr->selected_mode].framerates[0];
	min_fps = sensor->res_list[tevr->selected_mode]
			  .framerates[sensor->res_list[tevr->selected_mode]
					      .framerates_size -
				      1];

	if (fps > max_fps)
		fps = max_fps;
	else if (fps < min_fps)
		fps = min_fps;

	tevr->fps->cur.val = fps / fi->interval.numerator;
	return cci_write(tevr->regmap, TEVR_REG_SENSOR_FRAMES_PER_SECOND,
			 tevr->fps->cur.val, NULL);
}

static int tevr_get_frame_desc(struct v4l2_subdev *sub_dev, unsigned int pad,
			       struct v4l2_mbus_frame_desc *fd)
{
	struct tevr *tevr = to_tevr(sub_dev);
	struct v4l2_subdev_state *state;
	u32 code;

	if (pad != 0 || !fd)
		return -EINVAL;

	memset(fd, 0x0, sizeof(*fd));

	switch (tevr->fmt.code) {
	case MEDIA_BUS_FMT_SGRBG8_1X8:
	case MEDIA_BUS_FMT_SRGGB8_1X8:
	case MEDIA_BUS_FMT_SBGGR8_1X8:
	case MEDIA_BUS_FMT_SGBRG8_1X8:
		code = MIPI_CSI2_DT_RAW8;
		break;
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SRGGB10_1X10:
	case MEDIA_BUS_FMT_SBGGR10_1X10:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
		code = MIPI_CSI2_DT_RAW10;
		break;
	case MEDIA_BUS_FMT_SGRBG12_1X12:
	case MEDIA_BUS_FMT_SRGGB12_1X12:
	case MEDIA_BUS_FMT_SBGGR12_1X12:
	case MEDIA_BUS_FMT_SGBRG12_1X12:
		code = MIPI_CSI2_DT_RAW12;
		break;
	case MEDIA_BUS_FMT_SGRBG16_1X16:
	case MEDIA_BUS_FMT_SRGGB16_1X16:
	case MEDIA_BUS_FMT_SBGGR16_1X16:
	case MEDIA_BUS_FMT_SGBRG16_1X16:
		code = MIPI_CSI2_DT_RAW16;
		break;
	default:
		code = MIPI_CSI2_DT_RAW10;
		break;
	}

	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->entry[0].flags = 0;
	fd->entry[0].pixelcode = tevr->fmt.code;
	fd->entry[0].stream = TEVR_STREAM_IMG;
	fd->entry[0].bus.csi2.vc = 0;
	fd->entry[0].bus.csi2.dt = code;
	fd->num_entries = 1;

	/* LI-HDR: the short exposure goes on virtual channel 1 */
	state = v4l2_subdev_lock_and_get_active_state(sub_dev);
	if (tevr_li_hdr(state)) {
		fd->entry[1] = fd->entry[0];
		fd->entry[1].stream = TEVR_STREAM_IMG_SHORT;
		fd->entry[1].bus.csi2.vc = 1;
		fd->num_entries = 2;
	}
	v4l2_subdev_unlock_state(state);

	return 0;
}

static int tevr_set_routing(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state,
			    enum v4l2_subdev_format_whence which,
			    struct v4l2_subdev_krouting *routing)
{
	struct v4l2_mbus_framefmt fmt =
		*v4l2_subdev_state_get_format(state, TEVR_PAD_SRC,
					      TEVR_STREAM_IMG);
	int ret;

	ret = v4l2_subdev_set_routing(sd, state, routing);
	if (ret)
		return ret;

	/* new routes start without a format: give them the current one */
	tevr_propagate_fmt(state, &fmt);

	return 0;
}

static int tevr_media_link_setup(struct media_entity *entity,
				 const struct media_pad *local,
				 const struct media_pad *remote, u32 flags)
{
	return 0;
}

static int tevr_init_state(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *state)
{
	struct tevr *tevr = to_tevr(sd);
	const struct sensor_info *sensor =
		&tevr_sensor_table[tevr->selected_sensor];
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.code = sensor->code_list[0],
			.width = sensor->res_list[0].width,
			.height = sensor->res_list[0].height,
		},
	};
	struct v4l2_subdev_route routes[TEVR_STREAM_NUM] = {
		{
			.sink_pad = TEVR_PAD_IMG,
			.source_pad = TEVR_PAD_SRC,
			.source_stream = TEVR_STREAM_IMG,
			.flags = V4L2_SUBDEV_ROUTE_FL_ACTIVE,
		}, {
			/* LI-HDR short exposure, off by default */
			.sink_pad = TEVR_PAD_IMG_SHORT,
			.source_pad = TEVR_PAD_SRC,
			.source_stream = TEVR_STREAM_IMG_SHORT,
		},
	};
	struct v4l2_subdev_krouting routing = {
		.num_routes = ARRAY_SIZE(routes),
		.routes = routes,
	};
	int ret;

	ret = v4l2_subdev_set_routing(sd, state, &routing);
	if (ret)
		return ret;

	tevr_set_pad_format(sd, state, &fmt);

	return 0;
}

static const struct v4l2_subdev_core_ops tevr_core_ops = {
	// s_power only for staging isi driver
	.s_power = tevr_power,
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops tevr_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops tevr_pad_ops = {
	.enum_mbus_code = tevr_enum_mbus_code,
	.enum_frame_size = tevr_enum_frame_size,
	.enum_frame_interval = tevr_enum_frame_interval,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = tevr_set_pad_format,
	.get_selection = tevr_get_selection,
	.get_frame_interval = tevr_get_frame_interval,
	.set_frame_interval = tevr_set_frame_interval,
	.get_frame_desc = tevr_get_frame_desc,
	.set_routing = tevr_set_routing,
	.enable_streams = tevr_enable_streams,
	.disable_streams = tevr_disable_streams,
};

static const struct v4l2_subdev_ops tevr_subdev_ops = {
	.core = &tevr_core_ops,
	.video = &tevr_video_ops,
	.pad = &tevr_pad_ops,
};

static const struct media_entity_operations tevr_media_entity_ops = {
	.link_setup = tevr_media_link_setup,
	.link_validate = v4l2_subdev_link_validate,
};

static const struct v4l2_subdev_internal_ops tevr_internal_ops = {
	.init_state = tevr_init_state,
};

/* -----------------------------------------------------------------------------
* Controls
*/
static const char *const tevr_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
	"Grey Color Bars",
	"PN9",
	"Color Tile"
};

static const int tevr_test_pattern_val[] = {
	TEVR_TEST_PATTERN_DISABLE,
	TEVR_TEST_PATTERN_SOLID_COLOR,
	TEVR_TEST_PATTERN_COLOR_BARS,
	TEVR_TEST_PATTERN_GREY_COLOR,
	TEVR_TEST_PATTERN_PN9,
	TEVR_TEST_PATTERN_COLOR_TILE,
};

/* Solid-pattern test data registers, in V4L2_CID_TEST_PATTERN_RED..GREENB order */
static const u32 tevr_test_data_regs[] = {
	TEVR_REG_TEST_DATA_RED,
	TEVR_REG_TEST_DATA_GREENR,
	TEVR_REG_TEST_DATA_BLUE,
	TEVR_REG_TEST_DATA_GREENB,
};

static const char *const bsl_mode_strings[] = {
	"Normal Mode",
	"Bootstrap Mode",
	NULL
};

static int tevr_set_bsl_mode(struct tevr *tevr, s32 mode)
{
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	dev_dbg(&client->dev, "%s(): set bls mode: %d", __func__, mode);

	switch (mode) {
	case TEVR_BSL_MODE_NORMAL_IDX:
		gpiod_set_value_cansleep(tevr->reset_gpio, 0);
		usleep_range(9000, 10000);
		gpiod_set_value_cansleep(tevr->reset_gpio, 1);
		usleep_range(9000, 10000);

		msleep(TEVR_BOOT_TIME);

		if (tevr_check_boot_state(tevr) != 0) {
			dev_err(&client->dev,
				"check tevs bootup status failed\n");
			return -EINVAL;
		}

		break;
	case TEVR_BSL_MODE_FLASH_IDX:
		gpiod_set_value_cansleep(tevr->reset_gpio, 0);
		usleep_range(9000, 10000);
		gpiod_set_value_cansleep(tevr->standby_gpio, 1);
		msleep(100);
		gpiod_set_value_cansleep(tevr->reset_gpio, 1);
		usleep_range(9000, 10000);
		gpiod_set_value_cansleep(tevr->standby_gpio, 0);
		msleep(100);
		break;
	default:
		dev_err(&client->dev, "%s(): set err bls mode: %d", __func__,
			mode);
		break;
	}

	return 0;
}

static int tevr_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct tevr *tevr =
		container_of(ctrl->handler, struct tevr, ctrl_handler);
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	struct v4l2_subdev_state *state;
	const struct resolution *mode =
		&tevr_sensor_table[tevr->selected_sensor]
			 .res_list[tevr->selected_mode];
	int ret = 0;

	state = v4l2_subdev_get_locked_active_state(&tevr->sd);

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_EXPOSURE_T1,
				ctrl->val, NULL);
		dev_dbg(&client->dev,
				"V4L2_CID_EXPOSURE set to %d\n", ctrl->val);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = cci_write(tevr->regmap, TEVR_REG_IMAGE_ORIENTATION,
				tevr->hflip->val | tevr->vflip->val << 1, NULL);
		dev_dbg(&client->dev,
				"V4L2_CID_FLIP set to %d\n", tevr->hflip->val | tevr->vflip->val << 1);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(tevr->regmap,
				TEVR_REG_SENSOR_FRAME_LENGTH_LINES,
				mode->height + ctrl->val, NULL);
		dev_dbg(&client->dev,
				"V4L2_CID_VBLANK set to %d\n", mode->height + ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_ANALOGUE_GAIN_T1,
				ctrl->val, NULL);
		dev_dbg(&client->dev,
				"V4L2_CID_ANALOGUE_GAIN set to %d\n", ctrl->val);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_DIGITAL_GAIN_T1,
				ctrl->val, NULL);
		dev_dbg(&client->dev,
				"V4L2_CID_DIGITAL_GAIN set to %d\n", ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(tevr->regmap,
				TEVR_REG_SENSOR_TEST_PATTERN_MODES,
				tevr_test_pattern_val[ctrl->val], NULL);
		dev_dbg(&client->dev,
				"V4L2_CID_TEST_PATTERN set to %d\n", ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN_RED:
		ret = cci_write(tevr->regmap, TEVR_REG_TEST_DATA_RED, ctrl->val,
				NULL);
		dev_dbg(&client->dev,
				"V4L2_CID_TEST_PATTERN_RED set to %d\n", ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN_GREENR:
		ret = cci_write(tevr->regmap, TEVR_REG_TEST_DATA_GREENR,
				ctrl->val, NULL);
		dev_dbg(&client->dev,
				"V4L2_CID_TEST_PATTERN_GREENR set to %d\n", ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN_BLUE:
		ret = cci_write(tevr->regmap, TEVR_REG_TEST_DATA_BLUE,
				ctrl->val, NULL);
		dev_dbg(&client->dev,
				"V4L2_CID_TEST_PATTERN_BLUE set to %d\n", ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN_GREENB:
		ret = cci_write(tevr->regmap, TEVR_REG_TEST_DATA_GREENB,
				ctrl->val, NULL);
		dev_dbg(&client->dev,
				"V4L2_CID_TEST_PATTERN_GREENB set to %d\n", ctrl->val);
		break;
	case V4L2_CID_TEVR_BSL_MODE:
		if (tevr->setting_up_controls)
			return 0;
		ret = tevr_set_bsl_mode(tevr, ctrl->val);
		dev_dbg(&client->dev,
				"V4L2_CID_TEVR_BSL_MODE set to %d\n", ctrl->val);
		break;
	case V4L2_CID_TEVR_FPS:
		ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_FRAMES_PER_SECOND,
				ctrl->val, NULL);
		dev_dbg(&client->dev,
				"V4L2_CID_TEVR_FPS set to %d\n", ctrl->val);
		break;
	case V4L2_CID_HDR_SENSOR_MODE:
		/* sent to the MCU at stream start */
		break;
	default:
		dev_err(&client->dev,
			 "ctrl(id:0x%x,val:0x%x) is not handled\n", ctrl->id,
			 ctrl->val);
		ret = -EINVAL;
		break;
	}

	return ret;
}

static const struct v4l2_ctrl_ops tevr_ctrl_ops = {
	.s_ctrl = tevr_set_ctrl,
};

static const struct v4l2_ctrl_config tevr_bsl_mode = {
	.ops = &tevr_ctrl_ops,
	.id = V4L2_CID_TEVR_BSL_MODE,
	.name = "BSL_Mode",
	.type = V4L2_CTRL_TYPE_MENU,
	.max = TEVR_BSL_MODE_FLASH_IDX,
	.def = TEVR_BSL_MODE_NORMAL_IDX,
	.qmenu = bsl_mode_strings,
};

static struct v4l2_ctrl_config tevr_fps = {
	.ops = &tevr_ctrl_ops,
	.id = V4L2_CID_TEVR_FPS,
	.name = "FPS",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = 0x01,
	.max = 60,
	.step = 1,
	.def = 60,
};

static const char *const tevr_hdr_mode_menu[] = {
	"Normal",
	"LI-HDR",
	"eDR",
};

static struct v4l2_ctrl_config tevr_sensor_id = {
	.id = V4L2_CID_TEVR_SENSOR_ID,
	.name = "Sensor ID",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = 0x0000,
	.max = 0x0000,
	.step = 1,
	.def = 0x0000,
	.flags = V4L2_CTRL_FLAG_READ_ONLY,
};

static int tevr_read_ctrl_range(struct tevr *tevr, u32 reg, u32 max_reg,
				u32 min_reg, u8 size, u32 mask,
				s64 *ctrl_def, s64 *ctrl_max,
				s64 *ctrl_min)
{
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	s64 def = 0;
	s64 max = 0;
	s64 min = 0;
	int ret = -ERANGE;
	int i;

	if (size != sizeof(u16) && size != sizeof(u32))
		return -EINVAL;

	for (i = 0; i < TEVR_CTRL_READ_RETRIES; i++) {
		ret = cci_read(tevr->regmap, reg, &def, NULL);
		if (ret) {
			dev_dbg(&client->dev,
				 "control 0x%04x default read failed on attempt %d: %d\n",
				 reg, i + 1, ret);
			goto retry;
		}

		ret = cci_read(tevr->regmap, max_reg, &max, NULL);
		if (ret) {
			dev_dbg(&client->dev,
				 "control 0x%04x maximum read failed on attempt %d: %d\n",
				 reg, i + 1, ret);
			goto retry;
		}

		ret = cci_read(tevr->regmap, min_reg, &min, NULL);
		if (ret) {
			dev_dbg(&client->dev,
				 "control 0x%04x minimum read failed on attempt %d: %d\n",
				 reg, i + 1, ret);
			goto retry;
		}

		if (min <= def && def <= max) {
			*ctrl_min = min & mask;
			*ctrl_max = max & mask;
			*ctrl_def = def & mask;
			return 0;
		}

		ret = -ERANGE;
		dev_dbg(&client->dev,
			 "invalid control range reg 0x%04x: min %lld, max %lld, default %lld\n",
			 reg, min, max, def);

retry:
		if (i + 1 < TEVR_CTRL_READ_RETRIES)
			msleep(TEVR_CTRL_RETRY_DELAY_MS);
	}

	dev_err(&client->dev,
		"failed to read valid control 0x%04x range: min %lld, max %lld, default %lld, error %d\n",
		reg, min, max, def, ret);
	return ret;
}

/* Initialize control handlers */
static int tevr_init_controls(struct tevr *tevr)
{
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	struct v4l2_ctrl_handler *ctrl_hdlr;
	struct v4l2_fwnode_device_properties props;
	const struct resolution *mode =
		&tevr_sensor_table[tevr->selected_sensor]
			 .res_list[tevr->selected_mode];
	u64 val;
	s64 def, max, min;
	int i, ret;

	ctrl_hdlr = &tevr->ctrl_handler;
	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 16);
	if (ret) {
		dev_err(&client->dev,
			"%s() v4l2_ctrl_handler_init() fail. Error code: %d\n",
			__func__, ret);
		return ret;
	}

	ret = tevr_read_ctrl_range(tevr, TEVR_REG_SENSOR_EXPOSURE_T1,
				   TEVR_REG_SENSOR_EXPOSURE_T1_MAX,
				   TEVR_REG_SENSOR_EXPOSURE_T1_MIN,
				   sizeof(u32), 0xFFFFFFFF, &def,
				   &max, &min);
	if (ret)
		goto error;
	tevr->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops,
					   V4L2_CID_EXPOSURE, min, max, 1, def);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "exposure ctrls init error (%d)\n", ret);
		goto error;
	}

	tevr->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops,
					V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "hflip ctrls init error (%d)\n", ret);
		goto error;
	}
	tevr->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	tevr->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops,
					V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "vflip ctrls init error (%d)\n", ret);
		goto error;
	}
	tevr->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	ret = tevr_read_ctrl_range(tevr, TEVR_REG_SENSOR_FRAME_LENGTH_LINES,
				   TEVR_REG_SENSOR_FRAME_LENGTH_LINES_MAX,
				   TEVR_REG_SENSOR_FRAME_LENGTH_LINES_MIN,
				   sizeof(u16), 0xFFFF, &def,
				   &max, &min);
	if (ret)
		goto error;
	tevr->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops,
					 V4L2_CID_VBLANK, min - mode->height,
					 max - mode->height, 1, def - mode->height);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "vblank ctrls init error (%d)\n", ret);
		goto error;
	}

	ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_LINE_LENGTH_PCK, &val,
		       NULL);
	if (ret) {
		dev_err(&client->dev,
			"%s() read TEVR_REG_SENSOR_LINE_LENGTH_PCK fail. Error code: %d\n",
			__func__, ret);
		goto error;
	}

	def = div_u64(val,
	       tevr_sensor_table[tevr->selected_sensor].multiple_of_llpck) -
	      mode->width;
	tevr->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops,
					 V4L2_CID_HBLANK, def, def, 1, def);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "hblank ctrls init error (%d)\n", ret);
		goto error;
	}
	tevr->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ret = tevr_read_ctrl_range(tevr, TEVR_REG_SENSOR_ANALOGUE_GAIN_T1,
				   TEVR_REG_SENSOR_ANALOGUE_GAIN_T1_MAX,
				   TEVR_REG_SENSOR_ANALOGUE_GAIN_T1_MIN,
				   sizeof(u16), 0xFFFF, &def,
				   &max, &min);
	if (ret)
		goto error;
	v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
						min, max, 1, def);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "analogue_gain ctrls init error (%d)\n", ret);
		goto error;
	}

	ret = tevr_read_ctrl_range(tevr, TEVR_REG_SENSOR_DIGITAL_GAIN_T1,
				   TEVR_REG_SENSOR_DIGITAL_GAIN_T1_MAX,
				   TEVR_REG_SENSOR_DIGITAL_GAIN_T1_MIN,
				   sizeof(u16), 0xFFFF, &def,
				   &max, &min);
	if (ret)
		goto error;
	v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
						min, max, 1, def);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "digital_gain ctrls init error (%d)\n", ret);
		goto error;
	}

	ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_CSI_DATA_FORMAT, &val,
		       NULL);
	if (ret) {
		dev_err(&client->dev,
			"%s() read TEVR_REG_SENSOR_CSI_DATA_FORMAT fail. Error code: %d\n",
			__func__, ret);
		goto error;
	}
	tevr->bpp = val >> 8;

	/* Module lane rate is independent of the number of active lanes. */
	tevr->link_freq = v4l2_ctrl_new_int_menu(
		ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_LINK_FREQ,
		ARRAY_SIZE(tevr->link_freq_menu) - 1, 0, tevr->link_freq_menu);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "link_freq ctrls init error (%d)\n", ret);
		goto error;
	}
	tevr->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* By default, PIXEL_RATE is read only */
	def = min = max = div_s64(tevr->link_freq_menu[0] * 2 * tevr->data_lanes,
							  tevr->bpp);
	tevr->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops,
					     V4L2_CID_PIXEL_RATE, min, max, 1,
					     def);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "pixel_rate ctrls init error (%d)\n", ret);
		goto error;
	}
	tevr->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &tevr_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(tevr_test_pattern_menu) - 1, 0,
				     0, tevr_test_pattern_menu);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "test_pattern ctrls init error (%d)\n", ret);
		goto error;
	}

	ret = cci_read(tevr->regmap, TEVR_REG_TEST_DATA_COLOR_MIN, &val, NULL);
	if (ret) {
		dev_err(&client->dev,
			"%s() read TEVR_REG_TEST_DATA_COLOR_MIN fail. Error code: %d\n",
			__func__, ret);
		goto error;
	}
	min = val;

	ret = cci_read(tevr->regmap, TEVR_REG_TEST_DATA_COLOR_MAX, &val, NULL);
	if (ret) {
		dev_err(&client->dev,
			"%s() read TEVR_REG_TEST_DATA_COLOR_MAX fail. Error code: %d\n",
			__func__, ret);
		goto error;
	}
	max = val;

	for (i = 0; i < ARRAY_SIZE(tevr_test_data_regs); i++) {
		ret = cci_read(tevr->regmap, tevr_test_data_regs[i], &val,
			       NULL);
		if (ret) {
			dev_err(&client->dev,
				"%s() read TEVR_REG_TEST_DATA_COLOR[%d] fail. Error code: %d\n",
				__func__, i, ret);
			goto error;
		}
		def = val;

		v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops,
				  V4L2_CID_TEST_PATTERN_RED + i, min, max, 1,
				  def);
		if (ctrl_hdlr->error) {
			ret = ctrl_hdlr->error;
			dev_err(&client->dev, "TP_color[%d] ctrls init error (%d)\n",
					 i, ret);
			goto error;
		}
	}

	tevr->bsl = v4l2_ctrl_new_custom(ctrl_hdlr, &tevr_bsl_mode, NULL);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "bsl ctrls init error (%d)\n", ret);
		goto error;
	}

	ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_FRAMES_PER_SECOND, &val,
		       NULL);
	if (ret) {
		dev_err(&client->dev,
			"%s() read TEVR_REG_SENSOR_FRAMES_PER_SECOND fail. Error code: %d\n",
			__func__, ret);
		goto error;
	}

	tevr->fps = v4l2_ctrl_new_custom(ctrl_hdlr, &tevr_fps, NULL);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "fps ctrls init error (%d)\n", ret);
		goto error;
	}
	tevr->fps->default_value = tevr->fps->cur.val = val;

	tevr->sensor_id = v4l2_ctrl_new_custom(ctrl_hdlr, &tevr_sensor_id, NULL);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "bsl ctrls init error (%d)\n", ret);
		goto error;
	}
	tevr->sensor_id->default_value = tevr->sensor_id->maximum =
		tevr->sensor_id->minimum = tevr->chip_id;

	tevr->hdr_mode = v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &tevr_ctrl_ops,
				V4L2_CID_HDR_SENSOR_MODE,
				ARRAY_SIZE(tevr_hdr_mode_menu) - 1, 0,
				TEVR_IMAGE_MODE_NORMAL, tevr_hdr_mode_menu);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "hdr mode ctrl init error (%d)\n", ret);
		goto error;
	}

	ret = v4l2_fwnode_device_parse(&client->dev, &props);
	if (ret)
		goto error;
	/* libcamera needs the control: a TEVR module is an external camera */
	if (props.orientation == V4L2_FWNODE_PROPERTY_UNSET)
		props.orientation = V4L2_FWNODE_ORIENTATION_EXTERNAL;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &tevr_ctrl_ops,
					      &props);
	if (ret)
		goto error;

	tevr->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error:
	v4l2_ctrl_handler_free(ctrl_hdlr);
	return ret;
}

static void tevr_free_controls(struct tevr *tevr)
{
	v4l2_ctrl_handler_free(tevr->sd.ctrl_handler);
}

/* -----------------------------------------------------------------------------
* Probe & remove
*/

static int tevr_check_hwcfg(struct device *dev, struct tevr *tevr)
{
	struct fwnode_handle *endpoint;
	struct v4l2_fwnode_endpoint ep_cfg = { .bus_type =
						       V4L2_MBUS_CSI2_DPHY };
	int ret = -EINVAL;

	/* Check reset pin and standby pin */
	tevr->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);

	if (IS_ERR(tevr->reset_gpio)) {
		ret = PTR_ERR(tevr->reset_gpio);

		if (ret != -EPROBE_DEFER)
			dev_err(dev, "Cannot get reset GPIO (%d)", ret);
		return ret;
	}

	tevr->standby_gpio =
		devm_gpiod_get_optional(dev, "standby", GPIOD_OUT_LOW);

	if (IS_ERR(tevr->standby_gpio)) {
		ret = PTR_ERR(tevr->standby_gpio);

		if (ret != -EPROBE_DEFER)
			dev_err(dev, "Cannot get standby GPIO (%d)", ret);

		return ret;
	}
	gpiod_set_value_cansleep(tevr->standby_gpio, 0);

	tevr->host_pwdn_gpio =
		devm_gpiod_get_optional(dev, "host-pwdn", GPIOD_OUT_LOW);

	if (IS_ERR(tevr->host_pwdn_gpio)) {
		ret = PTR_ERR(tevr->host_pwdn_gpio);

		if (ret != -EPROBE_DEFER)
			dev_err(dev, "Cannot get host-pwdn GPIO (%d)", ret);

		return ret;
	}

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);

	if (!endpoint)
		return dev_err_probe(dev, -EINVAL, "endpoint node not found\n");

	if (v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep_cfg)) {
		dev_err_probe(dev, -EINVAL, "could not parse endpoint\n");
		goto error_out;
	}

	/* Check the number of MIPI CSI2 data lanes */
	if (ep_cfg.bus.mipi_csi2.num_data_lanes != 1 &&
	    ep_cfg.bus.mipi_csi2.num_data_lanes != 2 &&
	    ep_cfg.bus.mipi_csi2.num_data_lanes != 4) {
		dev_err_probe(
			dev, -EINVAL,
			"only 1, 2 or 4 data lanes are currently supported\n");
		goto error_out;
	}

	tevr->data_lanes = ep_cfg.bus.mipi_csi2.num_data_lanes;

	/* Check the link frequency set in device tree */
	if (!ep_cfg.nr_of_link_frequencies) {
		dev_err_probe(dev, -EINVAL,
			      "link-frequency property not found in DT\n");
		goto error_out;
	}

	tevr->supported_link_freqs =
		devm_kmemdup(dev, ep_cfg.link_frequencies,
			     array_size(ep_cfg.nr_of_link_frequencies,
					sizeof(*ep_cfg.link_frequencies)),
			     GFP_KERNEL);
	if (!tevr->supported_link_freqs) {
		ret = -ENOMEM;
		goto error_out;
	}
	tevr->nr_supported_link_freqs = ep_cfg.nr_of_link_frequencies;

	tevr->noncontinuous_clock = ep_cfg.bus.mipi_csi2.flags &
				    V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK;

	tevr->supports_over_4k_res =
		of_property_read_bool(dev->of_node, "supports-over-4k-res");

	tevr->vc_id = 0;
	if (of_property_read_u32(dev->of_node, "vc-id", &tevr->vc_id) == 0) {
		if (tevr->vc_id > 3) {
			dev_err(dev,
				"value of 'vc-id = <%d>' property is invaild\n",
				tevr->vc_id);
			goto error_out;
		}
	}

	tevr->hw_reset_mode = of_property_read_bool(dev->of_node, "hw-reset");

	tevr->trigger_mode = 0;
	if (of_property_read_u32(dev->of_node, "trigger-mode",
				 &tevr->trigger_mode) == 0) {
		if (tevr->trigger_mode > 3) {
			dev_err(dev,
				"value of 'trigger-mode = <%d>' property is invaild\n",
				tevr->trigger_mode);
			goto error_out;
		}
	}

	dev_dbg(dev,
		"data-lanes [%d], noncontinuous-clock [%d], supports-over-4k-res [%d], vc-id [%d], hw-reset [%d], trigger-mode [%d]\n",
		tevr->data_lanes, tevr->noncontinuous_clock,
		tevr->supports_over_4k_res, tevr->vc_id, tevr->hw_reset_mode,
		tevr->trigger_mode);

	ret = 0;

error_out:
	v4l2_fwnode_endpoint_free(&ep_cfg);
	fwnode_handle_put(endpoint);

	return ret;
}

static int tevr_check_version(struct tevr *tevr)
{
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	u8 version[4] = { 0 };
	u64 val;
	int ret = 0;

	ret = cci_read(tevr->regmap, TEVR_REG_INFO_VERSION_MSB, &val, NULL);
	version[0] = (val & 0xFF00) >> 8;
	version[1] = val & 0xFF;
	ret += cci_read(tevr->regmap, TEVR_REG_INFO_VERSION_LSB, &val, NULL);
	version[2] = (val & 0xFF00) >> 8;
	version[3] = val & 0xFF;
	if (ret < 0) {
		dev_err(&client->dev, "can't check version\n");
		return ret;
	}
	dev_info(&client->dev, "Version:%d.%d.%d.%d\n", version[0], version[1],
		 version[2], version[3]);

	return 0;
}

static int tevr_load_header_info(struct tevr *tevr)
{
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	struct header_info *header = tevr->header_info;
	u8 header_ver;
	u64 val;
	int ret = 0;

	ret = cci_read(tevr->regmap, TEVR_REG_HEADER_1, &val, NULL);
	if (ret < 0) {
		dev_err(&client->dev, "can't recognize header info\n");
		return ret;
	}
	header_ver = (val & 0xFF00) >> 8;

	if (header_ver == DEFAULT_HEADER_VERSION) {
		ret = regmap_bulk_read(tevr->regmap, TEVR_REG_HEADER_1,
				       (u8 *)header,
				       sizeof(struct header_info));
		if (ret < 0) {
			dev_err(&client->dev, "read header info fail\n");
			return ret;
		}

		dev_info(&client->dev,
			 "Product:%s, HeaderVer:%d, MIPI_Rate:%d\n",
			 header->product_name, header->header_version,
			 header->mipi_datarate);

		dev_dbg(&client->dev,
			"content checksum: %x, content length: %d\n",
			header->content_checksum, header->content_len);

		return 0;
	} else {
		dev_err(&client->dev,
			"can't recognize header version number '0x%X'\n",
			header_ver);
		return -EINVAL;
	}
}

static int tevr_dtp_read_chunk(struct tevr *tevr, u32 offset, u8 *data, u16 len)
{
	u8 request[TEVR_DTP_REQ_SIZE];
	u8 response[TEVR_DTP_CHUNK_SIZE];
	int ret;

	if (!len || len > TEVR_DTP_CHUNK_SIZE || offset >= TEVR_DTP_MAX_SIZE ||
	    len > TEVR_DTP_MAX_SIZE - offset)
		return -EINVAL;
	/* Command, offset and length are big-endian on the wire. */
	put_unaligned_be16(CCI_REG_ADDR(TEVR_CMD_DTP_READ),
			   request + TEVR_DTP_REQ_COMMAND);
	put_unaligned_be32(offset, request + TEVR_DTP_REQ_OFFSET);
	put_unaligned_be16(len, request + TEVR_DTP_REQ_LEN_OFFSET);
	ret = tevr_i2c_write_read(tevr, request, sizeof(request), response,
				  len);
	if (ret)
		return ret;
	memcpy(data, response, len);
	return 0;
}

/* Read the full container; userspace validates its contents. */
static int tevr_dtp_fetch(struct tevr *tevr, u8 **result, size_t *size)
{
	u8 header[TEVR_DTP_HEADER_SIZE];
	u32 payload_size, total_size, offset;
	u8 *blob;
	int ret;

	*result = NULL;
	*size = 0;
	ret = tevr_dtp_read_chunk(tevr, 0, header, sizeof(header));
	if (ret)
		return ret;
	payload_size =
		get_unaligned_le32(header + TEVR_DTP_PAYLOAD_SIZE_OFFSET);
	if (!payload_size ||
	    payload_size > TEVR_DTP_MAX_SIZE - TEVR_DTP_HEADER_SIZE)
		return -EFBIG;
	total_size = TEVR_DTP_HEADER_SIZE + payload_size;
	blob = kmalloc(total_size, GFP_KERNEL);
	if (!blob)
		return -ENOMEM;
	memcpy(blob, header, sizeof(header));
	for (offset = sizeof(header); offset < total_size;) {
		u16 len = min_t(u32, TEVR_DTP_CHUNK_SIZE, total_size - offset);

		ret = tevr_dtp_read_chunk(tevr, offset, blob + offset, len);
		if (ret) {
			kfree(blob);
			return ret;
		}
		offset += len;
	}
	/* Userspace checks CRC and decompresses the payload. */
	*result = blob;
	*size = total_size;
	return 0;
}

/* Free the cache after nvmem readers are removed. */
static void tevr_dtp_release(void *data)
{
	struct tevr *tevr = data;

	kfree(tevr->dtp_blob);
	tevr->dtp_blob = NULL;
	tevr->dtp_size = 0;
}

static int tevr_dtp_nvmem_read(void *priv, unsigned int offset, void *val,
			       size_t bytes)
{
	struct tevr *tevr = priv;

	/* Readers share the cache without accessing I2C. */
	if (offset > tevr->dtp_size || bytes > tevr->dtp_size - offset)
		return -EINVAL;
	memcpy(val, tevr->dtp_blob + offset, bytes);
	return 0;
}

static int tevr_dtp_register(struct i2c_client *client, struct tevr *tevr)
{
	struct nvmem_config cfg = {
		.dev = &client->dev,
		.id = NVMEM_DEVID_NONE,
		.owner = THIS_MODULE,
		.read_only = true,
		.root_only = false,
		.reg_read = tevr_dtp_nvmem_read,
		.size = tevr->dtp_size,
		.word_size = 1,
		.stride = 1,
		.priv = tevr,
	};
	struct nvmem_device *nvmem;

	cfg.name = devm_kasprintf(&client->dev, GFP_KERNEL, "tevr-dtp-%s",
				  dev_name(&client->dev));
	if (!cfg.name)
		return -ENOMEM;
	nvmem = devm_nvmem_register(&client->dev, &cfg);
	return PTR_ERR_OR_ZERO(nvmem);
}

/* Cache DTP once during probe, before subdev registration. */
static int tevr_dtp_cache(struct i2c_client *client, struct tevr *tevr)
{
	u8 *blob = NULL;
	size_t size = 0;
	ktime_t started;
	s64 elapsed_us;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	started = ktime_get();
	ret = tevr_dtp_fetch(tevr, &blob, &size);
	elapsed_us = ktime_us_delta(ktime_get(), started);
	/* Time the MCU transfer. */
	dev_dbg(&client->dev,
		"DTP timing: MCU command=0x%04x bytes=%zu elapsed_us=%lld result=%d\n",
		(unsigned int)CCI_REG_ADDR(TEVR_CMD_DTP_READ), size,
		(long long)elapsed_us, ret);
	if (ret)
		goto out;
	/* Register cleanup first so nvmem readers are removed before it. */
	tevr->dtp_blob = blob;
	tevr->dtp_size = size;
	blob = NULL;
	ret = devm_add_action_or_reset(&client->dev, tevr_dtp_release, tevr);
	if (ret)
		goto out;
	ret = tevr_dtp_register(client, tevr);
	if (ret) {
		devm_release_action(&client->dev, tevr_dtp_release, tevr);
		goto out;
	}
	dev_info(&client->dev, "DTP: MCU cached, %zu bytes (CRC not checked)\n",
		 size);
out:
	kfree(blob);
	return ret;
}

/* DT selects active lanes; the sensor table describes the lane limit. */
static int tevr_select_link(struct tevr *tevr)
{
	const struct sensor_info *sensor =
		&tevr_sensor_table[tevr->selected_sensor];
	struct device *dev = tevr->sd.dev;
	unsigned int i;

	/* num_data_lanes is the sensor maximum, not the active count. */
	if (tevr->data_lanes > sensor->num_data_lanes)
		return dev_err_probe(
			dev, -EINVAL,
			"chip 0x%04x supports at most %u lanes, DT requests %d\n",
			tevr->chip_id, sensor->num_data_lanes,
			tevr->data_lanes);

	for (i = 0; i < tevr->nr_supported_link_freqs; i++)
		if (tevr->supported_link_freqs[i] == sensor->link_freq)
			break;
	if (i == tevr->nr_supported_link_freqs)
		return dev_err_probe(dev, -EINVAL,
				     "link frequency %lld missing from DT\n",
				     (long long)sensor->link_freq);

	tevr->link_freq_menu[0] = sensor->link_freq;
	dev_info(dev, "chip 0x%04x: %d lanes, link frequency %lld Hz\n",
		 tevr->chip_id, tevr->data_lanes,
		 (long long)tevr->link_freq_menu[0]);
	return 0;
}

static int tevr_get_chip_id(struct tevr *tevr)
{
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	u64 val;
	int ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_CHIP_ID, &val, NULL);

	if (ret < 0) {
		dev_err(&client->dev, "Can't get chip ID. ret = %d.\n", ret);
		return ret;
	}

	tevr->chip_id = val;

	dev_info(&client->dev, "Chip ID: 0x%.4X\n", tevr->chip_id);

	return 0;
}

static int tevr_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct tevr *tevr;
	int i = ARRAY_SIZE(tevr_sensor_table);
	int ret;

	dev_info(dev, "%s, as module device node: %s\n", __func__,
		 client->dev.of_node->full_name);

	tevr = devm_kzalloc(&client->dev, sizeof(*tevr), GFP_KERNEL);

	if (!tevr)
		return -ENOMEM;

	v4l2_i2c_subdev_init(&tevr->sd, client, &tevr_subdev_ops);

	/* Check the hardware configuration in device tree */
	if (tevr_check_hwcfg(dev, tevr))
		return -EINVAL;

	tevr->regmap = devm_cci_regmap_init_i2c(client, 16);

	if (IS_ERR(tevr->regmap))
		return dev_err_probe(dev, PTR_ERR(tevr->regmap),
				     "failed to initialize CCI\n");

	ret = tevr_power_on(dev);

	if (ret) {
		dev_err(dev, "cannot find tevr camera\n");
		return -EINVAL;
	}

	ret = tevr_get_chip_id(tevr);

	if (ret < 0) {
		dev_err(dev, "get chip ID failed\n");
		goto error_power_off;
	} else {
		for (i = 0; i < ARRAY_SIZE(tevr_sensor_table); i++) {
			if (tevr->chip_id == tevr_sensor_table[i].chip_id)
				break;
		}
	}

	if (i >= ARRAY_SIZE(tevr_sensor_table)) {
		dev_err(dev, "cannot not support the chip ID: 0x%.4X\\n",
			tevr->chip_id);
		ret = -EINVAL;
		goto error_power_off;
	}

	tevr->selected_sensor = i;
	ret = tevr_select_link(tevr);
	if (ret)
		goto error_power_off;

	/* Apply the DT lane mode before reading lane-dependent timing controls. */
	ret = tevr_configure_lanes(tevr);
	if (ret) {
		dev_err(dev, "failed to configure %d lanes: %d\n",
			tevr->data_lanes, ret);
		goto error_power_off;
	}

	dev_dbg(dev, "selected_sensor:%d, chip ID: 0x%.4X\n", i, tevr->chip_id);
	/* Match the default format selected by tevr_init_state(). */
	tevr->selected_mode = 0;

	ret = tevr_check_version(tevr);

	if (ret < 0) {
		dev_err(dev, "check device version failed\n");
		goto error_power_off;
	}

	tevr->header_info =
		devm_kzalloc(dev, sizeof(struct header_info), GFP_KERNEL);

	if (tevr->header_info == NULL) {
		dev_err(dev, "allocate header_info failed\n");
		ret = -ENOMEM;
		goto error_power_off;
	}

	ret = tevr_load_header_info(tevr);

	if (ret < 0) {
		dev_err(dev, "load header information failed\n");
		goto error_power_off;
	}

	/* DTP failure must not prevent camera registration. */
	ret = tevr_dtp_cache(client, tevr);
	if (ret)
		dev_warn(dev, "DTP cache unavailable: %d\n", ret);

	ret = tevr_init_controls(tevr);
	if (ret)
		goto error_power_off;

	/* Initialize subdev */
	tevr->sd.internal_ops = &tevr_internal_ops;
	tevr->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			  V4L2_SUBDEV_FL_HAS_EVENTS | V4L2_SUBDEV_FL_STREAMS;
	tevr->sd.entity.ops = &tevr_media_entity_ops;
	tevr->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	/* Initialize source pad */
	tevr->pads[TEVR_PAD_SRC].flags = MEDIA_PAD_FL_SOURCE;
	tevr->pads[TEVR_PAD_IMG].flags = MEDIA_PAD_FL_SINK |
					 MEDIA_PAD_FL_INTERNAL;
	tevr->pads[TEVR_PAD_IMG_SHORT].flags = MEDIA_PAD_FL_SINK |
					       MEDIA_PAD_FL_INTERNAL;

	ret = media_entity_pads_init(&tevr->sd.entity, TEVR_PAD_NUM,
				     tevr->pads);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init entity pads\n");
		goto error_handler_free;
	}

	tevr->sd.state_lock = tevr->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&tevr->sd);
	if (ret < 0) {
		dev_err_probe(dev, ret, "subdev init error\n");
		goto error_media_entity;
	}

	ret = v4l2_async_register_subdev_sensor(&tevr->sd);
	if (ret < 0) {
		dev_err_probe(dev, ret,
			      "failed to register sensor sub-device\n");
		goto error_subdev_cleanup;
	}

	dev_info(dev, "probe success\n");
	return 0;

error_subdev_cleanup:
	v4l2_subdev_cleanup(&tevr->sd);

error_media_entity:
	media_entity_cleanup(&tevr->sd.entity);

error_handler_free:
	tevr_free_controls(tevr);

error_power_off:
	tevr_power_off(dev);

	return ret;
}

static void tevr_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct tevr *tevr = to_tevr(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	tevr_free_controls(tevr);

	tevr_power_off(&client->dev);
}

static const struct of_device_id tevr_dt_ids[] = {
	{ .compatible = "tn,tevr" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, tevr_dt_ids);

static struct i2c_driver tevr_i2c_driver = {
	.driver = {
		.name = "tevr",
		.of_match_table	= tevr_dt_ids,
	},
	.probe = tevr_probe,
	.remove = tevr_remove,
};

module_i2c_driver(tevr_i2c_driver);

MODULE_AUTHOR("TechNexion Inc.");
MODULE_DESCRIPTION("TechNexion TEVR camera driver");
MODULE_LICENSE("GPL");
MODULE_VERSION("1.0");
MODULE_ALIAS("Camera");
