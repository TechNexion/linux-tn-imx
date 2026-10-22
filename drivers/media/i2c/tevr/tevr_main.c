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
#include <linux/pm_runtime.h>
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
#define TEVR_REG_INFO_VERSION_MSB                   CCI_REG16(0x3000)
#define TEVR_REG_INFO_VERSION_LSB                   CCI_REG16(0x3002)
#define TEVR_REG_BOOT_STATE                         CCI_REG16(0x3004)
#define TEVR_REG_SENSOR_CHIP_ID                     CCI_REG16(0x3008)
#define TEVR_REG_MODEL_NUMBER_0                     CCI_REG16(0x300C)
#define TEVR_REG_MODEL_NUMBER_1                     CCI_REG16(0x300E)
#define TEVR_REG_MODEL_NUMBER_2                     CCI_REG16(0x3010)

/* Define host command register of header page */
#define TEVR_REG_HEADER_1                           CCI_REG16(0x4000)
#define TEVR_REG_HEADER_2                           CCI_REG16(0x4002)
#define TEVR_REG_HEADER_3                           CCI_REG16(0x4004)
#define TEVR_REG_HEADER_4                           CCI_REG16(0x4006)
#define TEVR_REG_HEADER_5                           CCI_REG16(0x4008)
#define TEVR_REG_HEADER_6                           CCI_REG16(0x400A)
#define TEVR_REG_HEADER_7                           CCI_REG16(0x400C)
#define TEVR_REG_HEADER_8                           CCI_REG16(0x400E)
#define TEVR_REG_HEADER_9                           CCI_REG16(0x4010)
#define TEVR_REG_HEADER_10                          CCI_REG16(0x4012)
#define TEVR_REG_HEADER_11                          CCI_REG16(0x4014)
#define TEVR_REG_HEADER_12                          CCI_REG16(0x4016)
#define TEVR_REG_HEADER_13                          CCI_REG16(0x4018)
#define TEVR_REG_HEADER_14                          CCI_REG16(0x401A)
#define TEVR_REG_HEADER_15                          CCI_REG16(0x401C)
#define TEVR_REG_HEADER_16                          CCI_REG16(0x401E)
#define TEVR_REG_HEADER_17                          CCI_REG16(0x4020)
#define TEVR_REG_HEADER_18                          CCI_REG16(0x4022)
#define TEVR_REG_HEADER_19                          CCI_REG16(0x4024)
#define TEVR_REG_HEADER_20                          CCI_REG16(0x4026)
#define TEVR_REG_HEADER_21                          CCI_REG16(0x4028)
#define TEVR_REG_HEADER_22                          CCI_REG16(0x402A)
#define TEVR_REG_HEADER_23                          CCI_REG16(0x402C)
#define TEVR_REG_HEADER_24                          CCI_REG16(0x402E)
#define TEVR_REG_HEADER_25                          CCI_REG16(0x4030)
#define TEVR_REG_HEADER_26                          CCI_REG16(0x4032)
#define TEVR_REG_HEADER_27                          CCI_REG16(0x4034)
#define TEVR_REG_HEADER_28                          CCI_REG16(0x4036)
#define TEVR_REG_HEADER_29                          CCI_REG16(0x4038)
#define TEVR_REG_HEADER_30                          CCI_REG16(0x403A)
#define TEVR_REG_HEADER_31                          CCI_REG16(0x403C)
#define TEVR_REG_HEADER_32                          CCI_REG16(0x403E)
#define TEVR_REG_HEADER_33                          CCI_REG16(0x4040)
#define TEVR_REG_HEADER_34                          CCI_REG16(0x4042)
#define TEVR_REG_HEADER_35                          CCI_REG16(0x4044)
#define TEVR_REG_HEADER_36                          CCI_REG16(0x4046)
#define TEVR_REG_HEADER_37                          CCI_REG16(0x4048)
#define TEVR_REG_HEADER_38                          CCI_REG16(0x404A)
#define TEVR_REG_HEADER_39                          CCI_REG16(0x404C)
#define TEVR_REG_HEADER_40                          CCI_REG16(0x404E)
#define TEVR_REG_HEADER_41                          CCI_REG16(0x4050)
#define TEVR_REG_HEADER_42                          CCI_REG16(0x4052)
#define TEVR_REG_HEADER_43                          CCI_REG16(0x4054)
#define TEVR_REG_HEADER_44                          CCI_REG16(0x4056)
#define TEVR_REG_HEADER_45                          CCI_REG16(0x4058)
#define TEVR_REG_HEADER_46                          CCI_REG16(0x405A)
#define TEVR_REG_HEADER_47                          CCI_REG16(0x405C)
#define TEVR_REG_HEADER_48                          CCI_REG16(0x405E)
#define TEVR_REG_HEADER_49                          CCI_REG16(0x4060)
#define TEVR_REG_HEADER_50                          CCI_REG16(0x4062)
#define TEVR_REG_HEADER_51                          CCI_REG16(0x4064)
#define TEVR_REG_HEADER_52                          CCI_REG16(0x4066)
#define TEVR_REG_HEADER_53                          CCI_REG16(0x4068)
#define TEVR_REG_HEADER_54                          CCI_REG16(0x406A)
#define TEVR_REG_HEADER_55                          CCI_REG16(0x406C)
#define TEVR_REG_HEADER_56                          CCI_REG16(0x406E)
#define TEVR_REG_HEADER_57                          CCI_REG16(0x4070)
#define TEVR_REG_HEADER_58                          CCI_REG16(0x4072)
#define TEVR_REG_HEADER_59                          CCI_REG16(0x4074)
#define TEVR_REG_HEADER_60                          CCI_REG16(0x4076)
#define TEVR_REG_HEADER_61                          CCI_REG16(0x4078)
#define TEVR_REG_HEADER_62                          CCI_REG16(0x407A)
#define TEVR_REG_HEADER_63                          CCI_REG16(0x407C)

/* DTP reads use the command address with an explicit transfer length. */
#define TEVR_CMD_DTP_READ                          CCI_REG16(0x4100)

/* DTP request: command (BE16), file offset (BE32), length (BE16). */
#define TEVR_DTP_REQ_COMMAND                      0U
#define TEVR_DTP_REQ_OFFSET                       2U
#define TEVR_DTP_REQ_LEN_OFFSET                   6U
#define TEVR_DTP_REQ_SIZE                         8U

#define TEVR_DTP_PAYLOAD_SIZE_OFFSET              17U
#define TEVR_DTP_HEADER_SIZE                      25U

/* DTP transfer limits. */
#define TEVR_DTP_MAX_SIZE                          65536U
#define TEVR_DTP_CHUNK_SIZE                        256U

/*
 * Define host command register of sensor control page.
 *
 * Addresses follow the re-adjusted TEVR MCU I2C command table
 * (TEVR_Host_I2C_register_table.xlsx, "Sensor_Control_Page", 2026-10-21): the command
 * offset is a real byte offset, so 16-bit fields are 2 apart and each u32
 * value occupies an MSB/LSB pair of adjacent 16-bit registers.
 * BINNING_CONFIGURATION at 0x600A precedes EXPOSURE_T1 at 0x600C.
 *
 * MODE_SELECT, IMAGE_MODES, TRIGGER_MODES, IMAGE_ORIENTATION, CSI_LANE_MODE
 * and STANDBY_CONTROLLED_BY_GPI are single-byte commands: the MCU consumes
 * one payload byte and ignores the rest, so a 16-bit write of value 0x0001
 * lands the leading 0x00 and leaves the sensor in standby. They must stay
 * CCI_REG8 even though the command table lists them on 16-bit-spaced offsets.
 * BINNING_CONFIGURATION needs a 16-bit payload; its low byte selects the mode.
 */
#define TEVR_REG_SENSOR_MODE_SELECT                 CCI_REG8(0x6000)
#define TEVR_SENSOR_MODE_STANDBY                    (0x00)
#define TEVR_SENSOR_MODE_STREAMING                  (0x01)
#define TEVR_REG_SENSOR_X_OUTPUT_SIZE               CCI_REG16(0x6002)
#define TEVR_REG_SENSOR_Y_OUTPUT_SIZE               CCI_REG16(0x6004)
#define TEVR_REG_SENSOR_X_OUTPUT_OFFSET             CCI_REG16(0x6006)
#define TEVR_REG_SENSOR_Y_OUTPUT_OFFSET             CCI_REG16(0x6008)
#define TEVR_REG_SENSOR_BINNING_CONFIGURATION        CCI_REG16(0x600A)
#define TEVR_SENSOR_BINNING_NORMAL                   0x11
#define TEVR_REG_SENSOR_EXPOSURE_T1                 CCI_REG32(0x600C)
#define TEVR_REG_SENSOR_EXPOSURE_T1_MAX             CCI_REG32(0x6010)
#define TEVR_REG_SENSOR_EXPOSURE_T1_MIN             CCI_REG32(0x6014)
#define TEVR_REG_SENSOR_EXPOSURE_T2                 CCI_REG32(0x6018)
#define TEVR_REG_SENSOR_EXPOSURE_T2_MAX             CCI_REG32(0x601C)
#define TEVR_REG_SENSOR_EXPOSURE_T2_MIN             CCI_REG32(0x6020)
#define TEVR_REG_SENSOR_T1_TO_T2_DIST_CTRL          CCI_REG16(0x6024)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T1             CCI_REG16(0x6026)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T1_MAX         CCI_REG16(0x6028)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T1_MIN         CCI_REG16(0x602A)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T2             CCI_REG16(0x602C)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T2_MAX         CCI_REG16(0x602E)
#define TEVR_REG_SENSOR_DIGITAL_GAIN_T2_MIN         CCI_REG16(0x6030)
#define TEVR_REG_SENSOR_TEST_PATTERN_MODES          CCI_REG16(0x6032)
#define TEVR_TEST_PATTERN_DISABLE                   (0)
#define TEVR_TEST_PATTERN_SOLID_COLOR               (1)
#define TEVR_TEST_PATTERN_COLOR_BARS                (2)
#define TEVR_TEST_PATTERN_GREY_COLOR                (3)
#define TEVR_TEST_PATTERN_PN9                       (4)
#define TEVR_TEST_PATTERN_COLOR_TILE                (5)
#define TEVR_REG_TEST_DATA_RED                      CCI_REG16(0x6034)
#define TEVR_REG_TEST_DATA_GREENR                   CCI_REG16(0x6036)
#define TEVR_REG_TEST_DATA_BLUE                     CCI_REG16(0x6038)
#define TEVR_REG_TEST_DATA_GREENB                   CCI_REG16(0x603A)
#define TEVR_REG_TEST_DATA_COLOR_MAX                CCI_REG16(0x603C)
#define TEVR_REG_TEST_DATA_COLOR_MIN                CCI_REG16(0x603E)
#define TEVR_REG_IMAGE_MODES                        CCI_REG8(0x6040)
#define TEVR_REG_TRIGGER_MODES                      CCI_REG8(0x6042)
#define TEVR_REG_MIPI_DATA_RATE                     CCI_REG16(0x6044)
#define TEVR_REG_DIGITAL_GAIN_GREENR                CCI_REG16(0x6046)
#define TEVR_REG_DIGITAL_GAIN_BLUE                  CCI_REG16(0x6048)
#define TEVR_REG_DIGITAL_GAIN_RED                   CCI_REG16(0x604A)
#define TEVR_REG_DIGITAL_GAIN_GREENB                CCI_REG16(0x604C)
#define TEVR_REG_DIGITAL_GAIN_COLOR_MAX             CCI_REG16(0x604E)
#define TEVR_REG_DIGITAL_GAIN_COLOR_MIN             CCI_REG16(0x6050)
#define TEVR_REG_SHORT_DIGITAL_GAIN_GREENR          CCI_REG16(0x6052)
#define TEVR_REG_SHORT_DIGITAL_GAIN_BLUE            CCI_REG16(0x6054)
#define TEVR_REG_SHORT_DIGITAL_GAIN_RED             CCI_REG16(0x6056)
#define TEVR_REG_SHORT_DIGITAL_GAIN_GREENB          CCI_REG16(0x6058)
#define TEVR_REG_SHORT_DIGITAL_GAIN_COLOR_MAX       CCI_REG16(0x605A)
#define TEVR_REG_SHORT_DIGITAL_GAIN_COLOR_MIN       CCI_REG16(0x605C)
#define TEVR_REG_IMAGE_ORIENTATION                  CCI_REG8(0x605E)
#define TEVR_REG_SENSOR_FRAME_LENGTH_LINES          CCI_REG16(0x6060)
#define TEVR_REG_SENSOR_FRAME_LENGTH_LINES_MAX      CCI_REG16(0x6062)
#define TEVR_REG_SENSOR_FRAME_LENGTH_LINES_MIN      CCI_REG16(0x6064)
#define TEVR_REG_SENSOR_LINE_LENGTH_PCK             CCI_REG16(0x6066)
#define TEVR_REG_SENSOR_LINE_LENGTH_PCK_MAX         CCI_REG16(0x6068)
#define TEVR_REG_SENSOR_LINE_LENGTH_PCK_MIN         CCI_REG16(0x606A)
#define TEVR_REG_SENSOR_CSI_LANE_MODE               CCI_REG8(0x606C)
#define TEVR_REG_SENSOR_FRAME_COUNT                 CCI_REG16(0x606E)
#define TEVR_REG_SENSOR_STANDBY_CONTROLLED_BY_GPI   CCI_REG8(0x6070)
#define TEVR_REG_SENSOR_VT_PIX_CLK_DIV              CCI_REG16(0x6072)
#define TEVR_REG_SENSOR_VT_SYS_CLK_DIV              CCI_REG16(0x6074)
#define TEVR_REG_SENSOR_VT_PRE_PLL_CLK_DIV          CCI_REG16(0x6076)
#define TEVR_REG_SENSOR_VT_PLL_MULTIPLIER           CCI_REG16(0x6078)
#define TEVR_REG_SENSOR_OP_PIX_CLK_DIV              CCI_REG16(0x607A)
#define TEVR_REG_SENSOR_OP_SYS_CLK_DIV              CCI_REG16(0x607C)
#define TEVR_REG_SENSOR_OP_PRE_PLL_CLK_DIV          CCI_REG16(0x607E)
#define TEVR_REG_SENSOR_OP_PLL_MULTIPLIER           CCI_REG16(0x6080)
#define TEVR_REG_SENSOR_FRAMES_PER_SECOND           CCI_REG16(0x6082)
#define TEVR_REG_SENSOR_VT_PIXEL_CLOCK              CCI_REG32(0x6084)
#define TEVR_REG_SENSOR_OP_PIXEL_CLOCK              CCI_REG32(0x6088)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T1            CCI_REG16(0x608C)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T1_MAX        CCI_REG16(0x608E)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T1_MIN        CCI_REG16(0x6090)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T2            CCI_REG16(0x6092)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T2_MAX        CCI_REG16(0x6094)
#define TEVR_REG_SENSOR_ANALOGUE_GAIN_T2_MIN        CCI_REG16(0x6096)
#define TEVR_REG_SENSOR_CSI_DATA_FORMAT             CCI_REG16(0x6098)

#define DEFAULT_HEADER_VERSION                      (3)
#define TEVR_BOOT_TIME                              (800)

#define TEVR_BSL_MODE_NORMAL_IDX                    0
#define TEVR_BSL_MODE_FLASH_IDX                     1

#define CSI_2_LANE_MODE                             1
#define CSI_4_LANE_MODE                             3

#define V4L2_CID_USER_TEVR_BASE                     (V4L2_CID_USER_BASE + 0x2000)
#define V4L2_CID_TEVR_BSL_MODE                      (V4L2_CID_USER_TEVR_BASE + 0)
#define V4L2_CID_TEVR_FPS                           (V4L2_CID_USER_TEVR_BASE + 1)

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

struct tevr {
    struct v4l2_subdev sd;
    struct media_pad pad;
	/* Immutable snapshot, published only after a complete probe-time read. */
	u8 *dtp_blob;
	size_t dtp_size;

    struct regmap *regmap;
    struct header_info *header_info;
    struct gpio_desc *reset_gpio;
    struct gpio_desc *host_pwdn_gpio;
    struct gpio_desc *standby_gpio;

    u16 chip_id;
    int data_lanes;
    int noncontinuous_clock;
    int data_frequency;
    u8 selected_sensor;
    bool supports_over_4k_res;
    bool hw_reset_mode;
    int trigger_mode;
    int vc_id;
    /* Current resolution */
	const struct resolution *resolution;
    u8 bpp; //bits per pixe

    /* V4L2 Controls */
    struct v4l2_ctrl_handler ctrl_handler;
    struct v4l2_ctrl *exposure;
    struct v4l2_ctrl *hflip;
    struct v4l2_ctrl *vflip;
    struct v4l2_ctrl *vblank;
    struct v4l2_ctrl *hblank;
    struct v4l2_ctrl *link_freq;
    struct v4l2_ctrl *pixel_rate;
    struct v4l2_ctrl *bsl;
    struct v4l2_ctrl *fps;
};

/*
 * The supported formats.
 * This table MUST contain 4 entries per format, to cover the various flip
 * combinations in the order
 * - no flip
 * - h flip
 * - v flip
 * - h&v flips
 */
static const u32 tevr_mbus_formats[] = {
    MEDIA_BUS_FMT_SGRBG10_1X10,
    MEDIA_BUS_FMT_SRGGB10_1X10,
    MEDIA_BUS_FMT_SBGGR10_1X10,
    MEDIA_BUS_FMT_SGBRG10_1X10,
};

static inline struct tevr *to_tevr(struct v4l2_subdev *_sd)
{
    return container_of(_sd, struct tevr, sd);
}

static int tevr_i2c_read(struct tevr *tevr, u16 reg, u8 *val, u16 size)
{
    int ret;
    struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);

    ret = regmap_bulk_read(tevr->regmap, reg, val, size);
    if (ret < 0) {
        dev_err(&client->dev,
            "Failed to read from register: ret=%d, reg=0x%x\n", ret,
            reg);
        return ret;
    }

    return 0;
}

/* Write then read with repeated START and no intermediate STOP. */
static int tevr_i2c_write_read(struct tevr *tevr, u8 *request,
			       u16 request_size, u8 *data, u16 size)
{
	struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
	u16 flags = client->flags & I2C_CLIENT_TEN ? I2C_M_TEN : 0;
	struct i2c_msg msgs[2] = {
		{ .addr = client->addr, .flags = flags,
		  .buf = request, .len = request_size },
		{ .addr = client->addr, .flags = flags | I2C_M_RD,
		  .buf = data, .len = size },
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

static int tevr_i2c_write(struct tevr *tevr, u16 reg, u8 *val, u16 size)
{
    int ret;
    struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);

    ret = regmap_bulk_write(tevr->regmap, reg, val, size);
    if (ret < 0) {
        dev_err(&client->dev,
            "Failed to write to register: ret=%d reg=0x%x\n", ret,
            reg);
        return ret;
    }

    return 0;
}

/* Get bayer order based on flip setting. */
static u32 tevr_get_format_code(struct tevr *tevr, u32 code)
{
    unsigned int i;

    for (i = 0; i < ARRAY_SIZE(tevr_mbus_formats); i++)
        if (tevr_mbus_formats[i] == code)
            break;

    if (i >= ARRAY_SIZE(tevr_mbus_formats))
        i = 0;

    i = (i & ~3) | (tevr->vflip->val ? 2 : 0) |
        (tevr->hflip->val ? 1 : 0);

    return tevr_mbus_formats[i];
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
    unsigned int bpp;
    int ret = 0;

    format = v4l2_subdev_state_get_format(state, 0);
    crop = v4l2_subdev_state_get_crop(state, 0);

    switch (format->code) {
    case MEDIA_BUS_FMT_SRGGB10_1X10:
    case MEDIA_BUS_FMT_SGRBG10_1X10:
    case MEDIA_BUS_FMT_SGBRG10_1X10:
    case MEDIA_BUS_FMT_SBGGR10_1X10:
    default:
        bpp = 10;
        break;
    }

    return ret;
}

static int tevr_configure_lanes(struct tevr *tevr)
{
    return cci_write(tevr->regmap,
                     TEVR_REG_SENSOR_CSI_LANE_MODE,
                     tevr->data_lanes == 2 ? CSI_2_LANE_MODE : CSI_4_LANE_MODE,
                     NULL);
}

static int tevr_start_streaming(struct tevr *tevr, struct v4l2_subdev_state *state)
{
    struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
    int ret;

    // ret = pm_runtime_resume_and_get(&client->dev);
    // if (ret < 0)
    // 	return ret;

	/* Reset binning so MCU accepts sizes smaller than the current resolution. */
	ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_BINNING_CONFIGURATION,
			TEVR_SENSOR_BINNING_NORMAL, NULL);
	if (ret)
		goto err_rpm_put;

	/* MCU applies the window and offsets for this size and binning. */
	ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_X_OUTPUT_SIZE,
			tevr->resolution->width, NULL);
	if (ret)
		goto err_rpm_put;
	ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_Y_OUTPUT_SIZE,
			tevr->resolution->height, NULL);
	if (ret)
		goto err_rpm_put;
	ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_BINNING_CONFIGURATION,
			tevr->resolution->binning, NULL);
	if (ret)
		goto err_rpm_put;

    /* Configure two or four Lane mode */
    ret = tevr_configure_lanes(tevr);
    if (ret) {
        dev_err(&client->dev, "%s failed to configure lanes\n", __func__);
        goto err_rpm_put;
    }

    /* Apply format and crop settings. */
    ret = tevr_set_framefmt(tevr, state);
    if (ret) {
        dev_err(&client->dev, "%s failed to set frame format: %d\n",
            __func__, ret);
        goto err_rpm_put;
    }

    /* Apply customized values from user */
    ret =  __v4l2_ctrl_handler_setup(tevr->sd.ctrl_handler);
    if (ret)
        goto err_rpm_put;

    /* set stream on register */
    ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_MODE_SELECT,
        TEVR_SENSOR_MODE_STREAMING, NULL);
    if (ret)
        goto err_rpm_put;

    /* vflip and hflip cannot change during streaming */
    __v4l2_ctrl_grab(tevr->vflip, true);
    __v4l2_ctrl_grab(tevr->hflip, true);

    return 0;

err_rpm_put:
    // pm_runtime_put(&client->dev);
    return ret;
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

    // pm_runtime_put(&client->dev);
}

static int tevr_set_stream(struct v4l2_subdev *sd, int enable)
{
    struct tevr *tevr = to_tevr(sd);
    struct v4l2_subdev_state *state;
    int ret = 0;

    dev_dbg(sd->dev, "%s() enable [%x]\n", __func__, enable);
    state = v4l2_subdev_lock_and_get_active_state(sd);

    if (enable)
        ret = tevr_start_streaming(tevr, state);
    else
        tevr_stop_streaming(tevr);

    v4l2_subdev_unlock_state(state);
    return ret;
}

static int tevr_enum_mbus_code(struct v4l2_subdev *sd,
                               struct v4l2_subdev_state *state,
                               struct v4l2_subdev_mbus_code_enum *code)
{
    struct tevr *tevr = to_tevr(sd);

    if (code->index >= (ARRAY_SIZE(tevr_mbus_formats) / 4))
        return -EINVAL;

    dev_dbg(sd->dev, "%s()\n", __func__);

    code->code = tevr_get_format_code(tevr, tevr_mbus_formats[code->index * 4]);

    return 0;
}

static int tevr_enum_frame_size(struct v4l2_subdev *sd,
                                struct v4l2_subdev_state *state,
                                struct v4l2_subdev_frame_size_enum *fse)
{
    struct tevr *tevr = to_tevr(sd);
    u32 code;

    if (fse->index >= tevr_sensor_table[tevr->selected_sensor].res_list_size)
        return -EINVAL;

    dev_dbg(sd->dev, "%s(), index [%u]\n", __func__, fse->index);

    code = tevr_get_format_code(tevr, fse->code);
    if (fse->code != code)
        return -EINVAL;

    if (!tevr->supports_over_4k_res &&
        tevr_sensor_table[tevr->selected_sensor].res_list[fse->index].width >
            4096)
        return -EINVAL;

    fse->min_width = fse->max_width =
        tevr_sensor_table[tevr->selected_sensor]
            .res_list[fse->index]
            .width;
    fse->min_height = fse->max_height =
        tevr_sensor_table[tevr->selected_sensor]
            .res_list[fse->index]
            .height;

    dev_dbg(sd->dev, "%s(), w [%u] h [%u]\n", __func__, fse->min_width,
        fse->min_height);

    return 0;
}

static int tevr_enum_frame_interval(struct v4l2_subdev *sd,
                                    struct v4l2_subdev_state *state,
                                    struct v4l2_subdev_frame_interval_enum *fie)
{
    struct tevr *tevr = to_tevr(sd);

    if ((fie->pad != 0) || (fie->index >= tevr_sensor_table[tevr->selected_sensor].res_list_size))
        return -EINVAL;

    dev_dbg(sd->dev, "%s() index [%u]\n", __func__, fie->index);

    u32 code = tevr_get_format_code(tevr, fie->code);

    if (fie->code != code)
        return -EINVAL;

    for (int i = fie->index; i < tevr_sensor_table[tevr->selected_sensor].res_list_size; i++) {
        if ((fie->width == tevr_sensor_table[tevr->selected_sensor].res_list[i].width) &&
            (fie->height == tevr_sensor_table[tevr->selected_sensor].res_list[i].height)) {

            /*
             * Report the MCU's live configured rate (same source as
             * tevr_get_frame_interval()), not a hardcoded table value: the
             * table has no way to track a firmware change, so it silently
             * goes stale (it did, this field used to read 30 while the MCU
             * had long been running at 60).
             */
            fie->interval.numerator = 1;
            fie->interval.denominator = tevr->fps->cur.val;
            fie->index = i;
            return 0;
        }
    }

    return -EINVAL;
}

static void tevr_update_pad_format(struct tevr *tevr,
				   const struct resolution *resolution,
                                   struct v4l2_mbus_framefmt *fmt,
                                   u32 code)
{
    /* Bayer order varies with flips */
    fmt->code = tevr_get_format_code(tevr, code);
	fmt->width = resolution->width;
	fmt->height = resolution->height;
    fmt->field = V4L2_FIELD_NONE;
    fmt->colorspace = V4L2_COLORSPACE_RAW;
    fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
    fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
    fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int tevr_set_pad_format(struct v4l2_subdev *sd,
                               struct v4l2_subdev_state *state,
                               struct v4l2_subdev_format *fmt)
{
    struct tevr *tevr = to_tevr(sd);
	const struct resolution *resolution;
    struct v4l2_mbus_framefmt *format;
    struct v4l2_rect *crop;

    dev_dbg(sd->dev, "%s()\n", __func__);
	resolution = v4l2_find_nearest_size(tevr_sensor_table[tevr->selected_sensor].res_list,
          tevr_sensor_table[tevr->selected_sensor].res_list_size,
                      width, height,
                      fmt->format.width, fmt->format.height);

	tevr_update_pad_format(tevr, resolution, &fmt->format, fmt->format.code);

    format = v4l2_subdev_state_get_format(state, 0);
    crop = v4l2_subdev_state_get_crop(state, 0);

    *format = fmt->format;

    crop->width = format->width;
    crop->height = format->height;
    crop->left = 0;
    crop->top = 0;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE)
		tevr->resolution = resolution;

    return 0;
}

static int tevr_get_selection(struct v4l2_subdev *sd,
                              struct v4l2_subdev_state *state,
                              struct v4l2_subdev_selection *sel)
{
    dev_dbg(sd->dev, "%s()\n", __func__);
    switch (sel->target) {
    case V4L2_SEL_TGT_CROP:
    case V4L2_SEL_TGT_NATIVE_SIZE:
    case V4L2_SEL_TGT_CROP_DEFAULT:
    case V4L2_SEL_TGT_CROP_BOUNDS:
        sel->r = *v4l2_subdev_state_get_crop(state, 0);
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

    fi->interval.numerator = 1000;
    fi->interval.denominator = tevr->fps->cur.val * fi->interval.numerator;
    return 0;
}

static int tevr_set_frame_interval(struct v4l2_subdev *sd,
                                   struct v4l2_subdev_state *state,
                                   struct v4l2_subdev_frame_interval *fi)
{
    struct tevr *tevr = to_tevr(sd);

    if (fi->pad != 0)
        return -EINVAL;

    dev_dbg(sd->dev, "%s()\n", __func__);

    tevr->fps->cur.val = fi->interval.denominator / fi->interval.numerator;
    return cci_write(tevr->regmap, TEVR_REG_SENSOR_FRAMES_PER_SECOND, tevr->fps->cur.val, NULL);
}

static int tevr_get_frame_desc(struct v4l2_subdev *sub_dev, unsigned int pad,
			       struct v4l2_mbus_frame_desc *fd)
{
	// struct tevr *tevr = to_tevr(sub_dev);
	if (pad != 0 || !fd)
		return -EINVAL;

	memset(fd, 0x0, sizeof(*fd));

	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->entry[0].flags = 0;
	fd->entry[0].pixelcode = MEDIA_BUS_FMT_SGRBG10_1X10;
	fd->entry[0].bus.csi2.vc = 0;
	// fd->entry[0].bus.csi2.dt =
	// 	tevr->fmt.code == MEDIA_BUS_FMT_SGRBG8_1X8 ?
	// 		MIPI_CSI2_DT_RAW8 :
	// 	tevr->fmt.code == MEDIA_BUS_FMT_SGRBG10_1X10 ?
	// 		MIPI_CSI2_DT_RAW10 :
	// 	tevr->fmt.code == MEDIA_BUS_FMT_SGRBG12_1X12 ?
	// 		MIPI_CSI2_DT_RAW12 :
	// 	tevr->fmt.code == MEDIA_BUS_FMT_SGRBG16_1X16 ?
	// 		MIPI_CSI2_DT_RAW16 :
	// 		MIPI_CSI2_DT_YUV422_8B;
    fd->entry[0].bus.csi2.dt = MIPI_CSI2_DT_RAW10;
	fd->num_entries = 1;

	return 0;
}

static int tevr_media_link_setup(struct media_entity *entity,
                                 const struct media_pad *local,
                                 const struct media_pad *remote,
                                 u32 flags)
{
    return 0;
}

static int tevr_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
    struct tevr *tevr = to_tevr(sd);
    struct v4l2_subdev_format fmt = {
        .which = V4L2_SUBDEV_FORMAT_TRY,
        .pad = 0,
        .format = {
            .code = MEDIA_BUS_FMT_SGRBG10_1X10,
			.width = tevr->resolution->width,
			.height = tevr->resolution->height,
        },
    };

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
    .s_stream = tevr_set_stream,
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
static s64 tevr_link_freqs[] = {
    375000000
};

static const char * const tevr_test_pattern_menu[] = {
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

    u16 val;
    u8 bootcmd[6] = { 0x00, 0x12, 0x3A, 0x61, 0x44, 0xDE };
    u8 startup[6] = { 0x00, 0x40, 0xE2, 0x51, 0x21, 0x5B };
    dev_dbg(&client->dev, "%s(): set bls mode: %d", __func__, mode);

    switch (mode) {
    case TEVR_BSL_MODE_NORMAL_IDX:
        tevr_i2c_write(tevr, 0x8001, startup, 6);
		tevr_i2c_read(tevr, 0x8001, (u8 *)&val, 1);

        msleep(TEVR_BOOT_TIME);

        if (tevr_check_boot_state(tevr) != 0) {
            dev_err(&client->dev, "check tevs bootup status failed\n");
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
        tevr_i2c_write(tevr, 0x8001, bootcmd, 6);
		tevr_i2c_read(tevr, 0x8001, (u8 *)&val, 1);
        break;
    default:
        dev_err(&client->dev, "%s(): set err bls mode: %d", __func__, mode);
        break;
    }

    return 0;
}

static int tevr_set_ctrl(struct v4l2_ctrl *ctrl)
{
    struct tevr *tevr = container_of(ctrl->handler, struct tevr, ctrl_handler);
    struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
    struct v4l2_subdev_state *state;
    int ret = 0;

    state = v4l2_subdev_get_locked_active_state(&tevr->sd);

    /*
     * Applying V4L2 control value only happens
     * when power is up for streaming
     */
    // if (pm_runtime_get_if_in_use(&client->dev) == 0)
    // 	return 0;

    switch (ctrl->id) {
    case V4L2_CID_EXPOSURE:
        ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_EXPOSURE_T1, ctrl->val, NULL);
        break;
    case V4L2_CID_HFLIP:
    case V4L2_CID_VFLIP:
        ret = cci_write(tevr->regmap, TEVR_REG_IMAGE_ORIENTATION, tevr->hflip->val | tevr->vflip->val << 1, NULL);
        break;
    case V4L2_CID_VBLANK:
		ret = cci_write(tevr->regmap,
				TEVR_REG_SENSOR_FRAME_LENGTH_LINES,
				tevr->resolution->height + ctrl->val, NULL);
        break;
    case V4L2_CID_ANALOGUE_GAIN:
        ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_ANALOGUE_GAIN_T1, ctrl->val, NULL);
        break;
    case V4L2_CID_DIGITAL_GAIN:
        ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_DIGITAL_GAIN_T1, ctrl->val, NULL);
        break;
    case V4L2_CID_TEST_PATTERN:
        ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_TEST_PATTERN_MODES, tevr_test_pattern_val[ctrl->val], NULL);
        break;
    case V4L2_CID_TEST_PATTERN_RED:
        ret = cci_write(tevr->regmap, TEVR_REG_TEST_DATA_RED, ctrl->val, NULL);
        break;
    case V4L2_CID_TEST_PATTERN_GREENR:
        ret = cci_write(tevr->regmap, TEVR_REG_TEST_DATA_GREENR, ctrl->val, NULL);
        break;
    case V4L2_CID_TEST_PATTERN_BLUE:
        ret = cci_write(tevr->regmap, TEVR_REG_TEST_DATA_BLUE, ctrl->val, NULL);
        break;
    case V4L2_CID_TEST_PATTERN_GREENB:
        ret = cci_write(tevr->regmap, TEVR_REG_TEST_DATA_GREENB, ctrl->val, NULL);
        break;
    case V4L2_CID_TEVR_BSL_MODE:
        return tevr_set_bsl_mode(tevr, ctrl->val);
    case V4L2_CID_TEVR_FPS:
        ret = cci_write(tevr->regmap, TEVR_REG_SENSOR_FRAMES_PER_SECOND, ctrl->val, NULL);
        break;
    default:
        dev_info(&client->dev, "ctrl(id:0x%x,val:0x%x) is not handled\n", ctrl->id, ctrl->val);
        ret = -EINVAL;
        break;
    }

    // pm_runtime_put(&client->dev);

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
    .max = 30,
    .step = 1,
    .def = 30,
};

/* Initialize control handlers */
static int tevr_init_controls(struct tevr *tevr)
{
    struct i2c_client *client = v4l2_get_subdevdata(&tevr->sd);
    struct v4l2_ctrl_handler *ctrl_hdlr;
    struct v4l2_fwnode_device_properties props;
    u64 val;
    s64 def, max, min;
    int i, ret;

    ctrl_hdlr = &tevr->ctrl_handler;
    ret = v4l2_ctrl_handler_init(ctrl_hdlr, 14);

    if (ret) {
        dev_err(&client->dev, "%s() v4l2_ctrl_handler_init() fail. Error code: %d\n", __func__, ret);
        return ret;
    }

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_EXPOSURE_T1_MIN, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_EXPOSURE_TIME_MIN fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    min = val;

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_EXPOSURE_T1_MAX, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_EXPOSURE_TIME_MAX fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    max = val;

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_EXPOSURE_T1, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_EXPOSURE_T1 fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    def = val;

    tevr->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_EXPOSURE, min, max, 1, def);

    if (tevr->exposure == NULL) {
        dev_err(&client->dev, "%s() tevr->exposure is null.\n", __func__);
        goto error;
    }

    tevr->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1, 0);

    if (tevr->hflip)
        tevr->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;
    else {
        dev_err(&client->dev, "%s() tevr->hflip is null.\n", __func__);
        goto error;
    }

    tevr->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1, 0);

    if (tevr->vflip)
        tevr->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;
    else {
        dev_err(&client->dev, "%s() tevr->vflip is null.\n", __func__);
        goto error;
    }

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_FRAME_LENGTH_LINES_MIN, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_FRAME_LENGTH_LINES_MIN fail. Error code: %d\n", __func__, ret);
        goto error;
    }

	min = val - tevr->resolution->height;

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_FRAME_LENGTH_LINES_MAX, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_FRAME_LENGTH_LINES_MAX fail. Error code: %d\n", __func__, ret);
        goto error;
    }

	max = val - tevr->resolution->height;

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_FRAME_LENGTH_LINES, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_FRAME_LENGTH_LINES fail. Error code: %d\n", __func__, ret);
        goto error;
    }

	def = val - tevr->resolution->height;

    tevr->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_VBLANK, min, max, 1, def);

    if (tevr->vblank == NULL) {
        dev_err(&client->dev, "%s() tevr->vblank is null.\n", __func__);
        goto error;
    }

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_LINE_LENGTH_PCK, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_LINE_LENGTH_PCK fail. Error code: %d\n", __func__, ret);
        goto error;
    }

	def = (val / tevr_sensor_table[tevr->selected_sensor].multiple_of_llpck) -
		tevr->resolution->width;

    tevr->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_HBLANK, def, def, 1, def);

    if (tevr->hblank)
        tevr->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
    else {
        dev_err(&client->dev, "%s() tevr->hblank is null.\n", __func__);
        goto error;
    }

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_ANALOGUE_GAIN_T1_MIN, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_ANALOGUE_GAIN_T1_MIN fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    min = val;

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_ANALOGUE_GAIN_T1_MAX, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_ANALOGUE_GAIN_T1_MAX fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    max = val;

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_ANALOGUE_GAIN_T1, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_ANALOGUE_GAIN_T1 fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    def = val;

    if (v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_ANALOGUE_GAIN, min, max, 1, def) == NULL) {
        dev_err(&client->dev, "%s() return of v4l2_ctrl_new_std() is null for V4L2_CID_ANALOGUE_GAIN.\n", __func__);
        goto error;
    }

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_DIGITAL_GAIN_T1_MIN, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_DIGITAL_GAIN_MIN fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    min = val;

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_DIGITAL_GAIN_T1_MAX, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_DIGITAL_GAIN_MAX fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    max = val;

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_DIGITAL_GAIN_T1, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_DIGITAL_GAIN fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    def = val;

    if (v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_DIGITAL_GAIN, min, max, 1, def) == NULL) {
        dev_err(&client->dev, "%s() return of v4l2_ctrl_new_std() is null for V4L2_CID_DIGITAL_GAIN.\n", __func__);
        goto error;
    }

    /* By default, PIXEL_RATE is read only */
    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_OP_PIXEL_CLOCK, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_OP_PIXEL_CLOCK fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    def = min = max = val * tevr->data_lanes;
    tevr->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_PIXEL_RATE, min, max, 1, def);

    if (tevr->pixel_rate)
        tevr->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
    else {
        dev_err(&client->dev, "%s() tevr->pixel_rate is null.\n", __func__);
        goto error;
    }

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_CSI_DATA_FORMAT, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_SENSOR_CSI_DATA_FORMAT fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    tevr->bpp = val >> 8;
    /* link_freq = (pixel_rate * bpp) / (2 * data_lanes) */
    tevr_link_freqs[0] = (tevr->pixel_rate->default_value * tevr->bpp) / (2 * tevr->data_lanes);
    tevr->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr,
                                             &tevr_ctrl_ops,
                                             V4L2_CID_LINK_FREQ,
                                             ARRAY_SIZE(tevr_link_freqs) - 1,
                                             0,
                                             tevr_link_freqs);

    if (tevr->link_freq)
        tevr->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
    else {
        dev_err(&client->dev, "%s() tevr->link_freq is null.\n", __func__);
        goto error;
    }

    v4l2_ctrl_new_std_menu_items(ctrl_hdlr,
                                 &tevr_ctrl_ops,
                                 V4L2_CID_TEST_PATTERN,
                                 ARRAY_SIZE(tevr_test_pattern_menu) - 1,
                                 0,
                                 0,
                                 tevr_test_pattern_menu);

    ret = cci_read(tevr->regmap, TEVR_REG_TEST_DATA_COLOR_MIN, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_TEST_DATA_COLOR_MIN fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    min = val;

    ret = cci_read(tevr->regmap, TEVR_REG_TEST_DATA_COLOR_MAX, &val, NULL);

    if (ret) {
        dev_err(&client->dev, "%s() cci_read() TEVR_REG_TEST_DATA_COLOR_MIN fail. Error code: %d\n", __func__, ret);
        goto error;
    }

    max = val;

    for (i = 0; i < ARRAY_SIZE(tevr_test_data_regs); i++) {
        ret = cci_read(tevr->regmap, tevr_test_data_regs[i], &val, NULL);

        if (ret) {
            dev_err(&client->dev, "%s() cci_read() TEVR_REG_TEST_DATA_COLOR_MIN fail. Error code: %d\n", __func__, ret);
            goto error;
        }

        def = val;

        v4l2_ctrl_new_std(ctrl_hdlr, &tevr_ctrl_ops, V4L2_CID_TEST_PATTERN_RED + i, min, max, 1, def);
    }

    tevr->bsl = v4l2_ctrl_new_custom(ctrl_hdlr, &tevr_bsl_mode, NULL);

    if (tevr->bsl == NULL) {
        dev_err(&client->dev, "%s() tevr->bsl is null.\n", __func__);
        goto error;
    }

    ret = cci_read(tevr->regmap, TEVR_REG_SENSOR_FRAMES_PER_SECOND, &val, NULL);

    if (ret)
        goto error;

    tevr_fps.def = val;
    tevr_fps.max = val;

    tevr->fps = v4l2_ctrl_new_custom(ctrl_hdlr, &tevr_fps, NULL);

    if (tevr->fps) {
        tevr->fps->default_value = tevr->fps->cur.val = val;
        tevr->fps->maximum = tevr_fps.max;
        tevr->fps->minimum = tevr_fps.min;
    } else {
        dev_err(&client->dev, "%s() tevr->fps is null.\n", __func__);
        goto error;
    }

    ret = v4l2_fwnode_device_parse(&client->dev, &props);
    if (ret)
        goto error;

    ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &tevr_ctrl_ops, &props);
    if (ret)
        goto error;

    tevr->sd.ctrl_handler = ctrl_hdlr;

    return 0;

error:
    /*
     * The v4l2_ctrl_new_*() failure paths jump here without touching ret,
     * so it may still hold the 0 from the last successful cci_read(). Make
     * sure probe sees a failure instead of finalizing a freed handler.
     */
    if (!ret)
        ret = ctrl_hdlr->error ? : -EINVAL;

    if (ctrl_hdlr->error)
        dev_err_probe(&client->dev, ctrl_hdlr->error, "Control init failed\n");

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
    struct v4l2_fwnode_endpoint ep_cfg = {
        .bus_type = V4L2_MBUS_CSI2_DPHY
    };
    int ret = -EINVAL;

    /* Check reset pin and standby pin */
    tevr->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);

    if (IS_ERR(tevr->reset_gpio)) {
        ret = PTR_ERR(tevr->reset_gpio);

        if (ret != -EPROBE_DEFER)
            dev_err(dev, "Cannot get reset GPIO (%d)", ret);
        return ret;
    }

    tevr->standby_gpio = devm_gpiod_get_optional(dev, "standby", GPIOD_OUT_LOW);

    if (IS_ERR(tevr->standby_gpio)) {
        ret = PTR_ERR(tevr->standby_gpio);

        if (ret != -EPROBE_DEFER)
            dev_err(dev, "Cannot get standby GPIO (%d)", ret);

        return ret;
    }

    tevr->host_pwdn_gpio = devm_gpiod_get_optional(dev, "host-pwdn", GPIOD_OUT_LOW);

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

    dev_dbg(dev, "ep_cfg.bus.mipi_csi2.num_data_lanes [%d], ep_cfg.nr_of_link_frequencies [%d], ep_cfg.bus.mipi_csi2.flags [%d], ep_cfg.link_frequencies[0] [%lld]\n",
            ep_cfg.bus.mipi_csi2.num_data_lanes, ep_cfg.nr_of_link_frequencies, ep_cfg.bus.mipi_csi2.flags, ep_cfg.link_frequencies[0]);

    /* Check the number of MIPI CSI2 data lanes */
    if (ep_cfg.bus.mipi_csi2.num_data_lanes != 2 && ep_cfg.bus.mipi_csi2.num_data_lanes != 4) {
        dev_err_probe(dev, -EINVAL, "only 2 or 4 data lanes are currently supported\n");
        goto error_out;
    }

    tevr->data_lanes = ep_cfg.bus.mipi_csi2.num_data_lanes;

    /* Check the link frequency set in device tree */
    if (!ep_cfg.nr_of_link_frequencies) {
        dev_err_probe(dev, -EINVAL, "link-frequency property not found in DT\n");
        goto error_out;
    }

    // if (ep_cfg.nr_of_link_frequencies != 1 ||
    //    (ep_cfg.link_frequencies[0] != ((tevr->lanes == 2) ?
    //     IMX219_DEFAULT_LINK_FREQ : IMX219_DEFAULT_LINK_FREQ_4LANE))) {
    // 	dev_err_probe(dev, -EINVAL,
    // 		      "Link frequency not supported: %lld\n",
    // 		      ep_cfg.link_frequencies[0]);
    // 	goto error_out;
    // }

    tevr->noncontinuous_clock = ep_cfg.bus.mipi_csi2.flags & V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK;

    tevr->data_frequency = 0;
    if (of_property_read_u32(dev->of_node, "data-frequency", &tevr->data_frequency) == 0) {
        if ((tevr->data_frequency != 0) && ((tevr->data_frequency < 100) || (tevr->data_frequency > 1200))) {
            dev_err(dev, "value of 'data-frequency = <%d>' property is invaild\n", tevr->data_frequency);
            goto error_out;
        }
    }

    tevr->supports_over_4k_res = of_property_read_bool(dev->of_node, "supports-over-4k-res");

    tevr->vc_id = 0;

    if (of_property_read_u32(dev->of_node, "vc-id", &tevr->vc_id) == 0) {
        if (tevr->vc_id > 3) {
            dev_err(dev, "value of 'vc-id = <%d>' property is invaild\n", tevr->vc_id);
            goto error_out;
        }
    }

    tevr->hw_reset_mode = of_property_read_bool(dev->of_node, "hw-reset");

    tevr->trigger_mode = 0;
    if (of_property_read_u32(dev->of_node, "trigger-mode", &tevr->trigger_mode) == 0) {
        if (tevr->trigger_mode > 3) {
            dev_err(dev, "value of 'trigger-mode = <%d>' property is invaild\n", tevr->trigger_mode);
            goto error_out;
        }
    }

    dev_dbg(dev, "data-lanes [%d], noncontinuous-clock [%d], data_frequency [%d], supports-over-4k-res [%d], vc-id [%d], hw-reset [%d], trigger-mode [%d]\n",
             tevr->data_lanes, tevr->noncontinuous_clock, tevr->data_frequency, tevr->supports_over_4k_res, tevr->vc_id, tevr->hw_reset_mode, tevr->trigger_mode);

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
        ret = regmap_bulk_read(tevr->regmap, TEVR_REG_HEADER_1,(u8 *)header,
                    sizeof(struct header_info));
        if (ret < 0) {
            dev_err(&client->dev, "read header info fail\n");
            return ret;
        }

        dev_info(&client->dev, "Product:%s, HeaderVer:%d, MIPI_Rate:%d\n",
             header->product_name, header->header_version,
             header->mipi_datarate);

        dev_dbg(&client->dev, "content checksum: %x, content length: %d\n",
            header->content_checksum, header->content_len);

        return 0;
    } else {
        dev_err(&client->dev, "can't recognize header version number '0x%X'\n",
            header_ver);
        return -EINVAL;
    }
}

static int tevr_dtp_read_chunk(struct tevr *tevr, u32 offset,
			       u8 *data, u16 len)
{
	u8 request[TEVR_DTP_REQ_SIZE];
	u8 response[TEVR_DTP_CHUNK_SIZE];
	int ret;

	if (!len || len > TEVR_DTP_CHUNK_SIZE ||
	    offset >= TEVR_DTP_MAX_SIZE || len > TEVR_DTP_MAX_SIZE - offset)
		return -EINVAL;
	/* Command, offset and length are big-endian on the wire. */
	put_unaligned_be16(CCI_REG_ADDR(TEVR_CMD_DTP_READ),
			   request + TEVR_DTP_REQ_COMMAND);
	put_unaligned_be32(offset, request + TEVR_DTP_REQ_OFFSET);
	put_unaligned_be16(len, request + TEVR_DTP_REQ_LEN_OFFSET);
	ret = tevr_i2c_write_read(tevr, request, sizeof(request), response, len);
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
	payload_size = get_unaligned_le32(header + TEVR_DTP_PAYLOAD_SIZE_OFFSET);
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

static int tevr_dtp_nvmem_read(void *priv, unsigned int offset,
			       void *val, size_t bytes)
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
        return dev_err_probe(dev, PTR_ERR(tevr->regmap), "failed to initialize CCI\n");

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
        dev_err(dev, "cannot not support the chip ID: 0x%.4X\\n", tevr->chip_id);
        ret = -EINVAL;
        goto error_power_off;
    }

    tevr->selected_sensor = i;
    dev_dbg(dev, "selected_sensor:%d, chip ID: 0x%.4X\n", i, tevr->chip_id);
	tevr->resolution = &tevr_sensor_table[tevr->selected_sensor]
		.res_list[tevr_sensor_table[tevr->selected_sensor].res_list_size - 1];

    ret = tevr_check_version(tevr);

    if (ret < 0) {
        dev_err(dev, "check device version failed\n");
        goto error_power_off;
    }

    tevr->header_info = devm_kzalloc(dev, sizeof(struct header_info), GFP_KERNEL);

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
    tevr->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
    tevr->sd.entity.ops = &tevr_media_entity_ops;
    tevr->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

    /* Initialize source pad */
    tevr->pad.flags = MEDIA_PAD_FL_SOURCE;

    ret = media_entity_pads_init(&tevr->sd.entity, 1, &tevr->pad);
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

    // /* Enable runtime PM and turn off the device */
    // pm_runtime_set_active(dev);
    // pm_runtime_enable(dev);
    // pm_runtime_idle(dev);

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

    // pm_runtime_disable(&client->dev);
    // if (!pm_runtime_status_suspended(&client->dev))
    // 	tevr_power_off(&client->dev);
    // pm_runtime_set_suspended(&client->dev);
    tevr_power_off(&client->dev);
}

static const struct of_device_id tevr_dt_ids[] = {
    { .compatible = "tn,tevr" },
    { /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, tevr_dt_ids);

// static const struct dev_pm_ops tevr_pm_ops = {
// 	SET_RUNTIME_PM_OPS(tevr_power_off, tevr_power_on, NULL)
// };

static struct i2c_driver tevr_i2c_driver = {
    .driver = {
        .name = "tevr",
        .of_match_table	= tevr_dt_ids,
        // .pm = &tevr_pm_ops,
    },
    .probe = tevr_probe,
    .remove = tevr_remove,
};

module_i2c_driver(tevr_i2c_driver);

MODULE_AUTHOR("TECHNEXION Inc.");
MODULE_DESCRIPTION("TechNexion TEVR camera driver");
MODULE_LICENSE("GPL");
MODULE_VERSION("1.0");
MODULE_ALIAS("Camera");
