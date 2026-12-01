// SPDX-License-Identifier: GPL-2.0
/*
 * TechNexion TEVR and TEVT camera driver
 *
 * Copyright (C) 2026 TechNexion Inc.
 */

#ifndef __SENSOR_TABLES_H__
#define __SENSOR_TABLES_H__
#include <linux/kernel.h>
#include <media/v4l2-subdev.h>

#define SENSOR_CHIP_ID_ONSEMI_AR0235		0x1850U
#define SENSOR_CHIP_ID_ONSEMI_AR0246		0x1F56U
#define SENSOR_CHIP_ID_ONSEMI_AR0544		0x0453U
#define SENSOR_CHIP_ID_ONSEMI_AR0830		0x0553U
#define SENSOR_CHIP_ID_ONSEMI_AR1223		0x2F56U

struct resolution {
	u16 width;
	u16 height;
	u16 binning;
	u16 *framerates;
	u16 framerates_size;
};

/*
 * AR0235 default setting for 4 data lanes and data frequency 850 MHz.
 *
 * The supported formats.
 * This table MUST contain 4 entries per format, to cover the various flip
 * combinations in the order
 * - no flip
 * - h flip
 * - v flip
 * - h&v flips
 */
static u32 ar0235_code_list[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
};

static u16 ar0235_framerates_1920x1200[] = { 120 };
static u16 ar0235_framerates_1920x1080[] = { 120 };
static u16 ar0235_framerates_1280x720[] = { 120 };
static u16 ar0235_framerates_640x480[] = { 120 };

static struct resolution ar0235_res_list[] = {
	{ .width = 1920, .height = 1200, .binning = 0x11,
	  .framerates = ar0235_framerates_1920x1200,
	  .framerates_size = ARRAY_SIZE(ar0235_framerates_1920x1200) },
	{ .width = 1920, .height = 1080, .binning = 0x11,
	  .framerates = ar0235_framerates_1920x1080,
	  .framerates_size = ARRAY_SIZE(ar0235_framerates_1920x1080) },
	{ .width = 1280, .height = 720, .binning = 0x11,
	  .framerates = ar0235_framerates_1280x720,
	  .framerates_size = ARRAY_SIZE(ar0235_framerates_1280x720) },
	{ .width = 640, .height = 480, .binning = 0x22,
	  .framerates = ar0235_framerates_640x480,
	  .framerates_size = ARRAY_SIZE(ar0235_framerates_640x480) },
};

/*
 * AR0544 default setting for 2 data lanes and data frequency 1720 MHz.
 *
 * The supported formats.
 * This table MUST contain 4 entries per format, to cover the various flip
 * combinations in the order
 * - no flip
 * - h flip
 * - v flip
 * - h&v flips
 */
static u32 ar0544_code_list[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
};

static u16 ar0544_framerates_2592x1944[] = { 60 };
static u16 ar0544_framerates_1920x1080[] = { 60 };
static u16 ar0544_framerates_1280x720[] = { 60 };
static u16 ar0544_framerates_640x480[] = { 60 };

static struct resolution ar0544_res_list[] = {
	{ .width = 2592, .height = 1944, .binning = 0x11,
	  .framerates = ar0544_framerates_2592x1944,
	  .framerates_size = ARRAY_SIZE(ar0544_framerates_2592x1944) },
	{ .width = 1920, .height = 1080, .binning = 0x11,
	  .framerates = ar0544_framerates_1920x1080,
	  .framerates_size = ARRAY_SIZE(ar0544_framerates_1920x1080) },
	{ .width = 1280, .height = 720, .binning = 0x22,
	  .framerates = ar0544_framerates_1280x720,
	  .framerates_size = ARRAY_SIZE(ar0544_framerates_1280x720) },
	{ .width = 640, .height = 480, .binning = 0x44,
	  .framerates = ar0544_framerates_640x480,
	  .framerates_size = ARRAY_SIZE(ar0544_framerates_640x480) },
};

/*
 * AR0830 default setting for 4 data lanes and data frequency 1500 MHz.
 *
 * The supported formats.
 * This table MUST contain 4 entries per format, to cover the various flip
 * combinations in the order
 * - no flip
 * - h flip
 * - v flip
 * - h&v flips
 */
static u32 ar0830_code_list[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
};

static u16 ar0830_framerates_3840x2160[] = { 60 };
static u16 ar0830_framerates_1920x1080[] = { 60 };
static u16 ar0830_framerates_1280x720[] = { 60 };
static u16 ar0830_framerates_640x480[] = { 60 };

static struct resolution ar0830_res_list[] = {
	{ .width = 3840, .height = 2160, .binning = 0x11,
	  .framerates = ar0830_framerates_3840x2160,
	  .framerates_size = ARRAY_SIZE(ar0830_framerates_3840x2160) },
	{ .width = 1920, .height = 1080, .binning = 0x22,
	  .framerates = ar0830_framerates_1920x1080,
	  .framerates_size = ARRAY_SIZE(ar0830_framerates_1920x1080) },
	{ .width = 1280, .height = 720,  .binning = 0x22,
	  .framerates = ar0830_framerates_1280x720,
	  .framerates_size = ARRAY_SIZE(ar0830_framerates_1280x720) },
	{ .width = 640,  .height = 480,  .binning = 0x44,
	  .framerates = ar0830_framerates_640x480,
	  .framerates_size = ARRAY_SIZE(ar0830_framerates_640x480) },
};

/*
 * AR1223 default setting for 4 data lanes and data frequency 2500 MHz.
 *
 * The supported formats.
 * This table MUST contain 4 entries per format, to cover the various flip
 * combinations in the order
 * - no flip
 * - h flip
 * - v flip
 * - h&v flips
 */
static u32 ar1223_code_list[] = {
	MEDIA_BUS_FMT_SGRBG12_1X12,
	MEDIA_BUS_FMT_SRGGB12_1X12,
	MEDIA_BUS_FMT_SBGGR12_1X12,
	MEDIA_BUS_FMT_SGBRG12_1X12,
};

static u16 ar1223_framerates_4096x3046[] = { 60 };
static u16 ar1223_framerates_3840x2160[] = { 60 };
static u16 ar1223_framerates_1920x1080[] = { 60 };
static u16 ar1223_framerates_1280x720[] = { 60 };
static u16 ar1223_framerates_640x480[] = { 60 };

static struct resolution ar1223_res_list[] = {
	{ .width = 4096, .height = 3046, .binning = 0x11,
	  .framerates = ar1223_framerates_4096x3046,
	  .framerates_size = ARRAY_SIZE(ar1223_framerates_4096x3046) },
	{ .width = 3840, .height = 2160, .binning = 0x11,
	  .framerates = ar1223_framerates_3840x2160,
	  .framerates_size = ARRAY_SIZE(ar1223_framerates_3840x2160) },
	{ .width = 1920, .height = 1080, .binning = 0x22,
	  .framerates = ar1223_framerates_1920x1080,
	  .framerates_size = ARRAY_SIZE(ar1223_framerates_1920x1080) },
	{ .width = 1280, .height = 720,  .binning = 0x22,
	  .framerates = ar1223_framerates_1280x720,
	  .framerates_size = ARRAY_SIZE(ar1223_framerates_1280x720) },
	{ .width = 640,  .height = 480,  .binning = 0x44,
	  .framerates = ar1223_framerates_640x480,
	  .framerates_size = ARRAY_SIZE(ar1223_framerates_640x480) },
};

struct sensor_info {
	const u16 chip_id;
	u8 num_data_lanes;
	s64 link_freq;
	struct resolution *res_list;
	u32 res_list_size;
	u32 *code_list;
	u32 code_list_size;
	int multiple_of_llpck; //divisor to convert the LINE_LENGTH_PCK reading into pixel_rate units.
};

static struct sensor_info tevr_sensor_table[] = {
	{ .chip_id = SENSOR_CHIP_ID_ONSEMI_AR0235,
	.num_data_lanes = 4,
	.link_freq = 425000000,
	.res_list = ar0235_res_list,
	.res_list_size = ARRAY_SIZE(ar0235_res_list),
	.code_list = ar0235_code_list,
	.code_list_size = ARRAY_SIZE(ar0235_code_list),
	.multiple_of_llpck = 1 },
	{ .chip_id = SENSOR_CHIP_ID_ONSEMI_AR0235,
	.num_data_lanes = 2,
	.link_freq = 860000000,
	.res_list = ar0544_res_list,
	.res_list_size = ARRAY_SIZE(ar0544_res_list),
	.code_list = ar0544_code_list,
	.code_list_size = ARRAY_SIZE(ar0544_code_list),
	.multiple_of_llpck = 1 },
	{ .chip_id = SENSOR_CHIP_ID_ONSEMI_AR0830,
	.num_data_lanes = 4,
	.link_freq = 750000000,
	.res_list = ar0830_res_list,
	.res_list_size = ARRAY_SIZE(ar0830_res_list),
	.code_list = ar0830_code_list,
	.code_list_size = ARRAY_SIZE(ar0830_code_list),
	.multiple_of_llpck = 1 },
	{ .chip_id = SENSOR_CHIP_ID_ONSEMI_AR1223,
	.num_data_lanes = 4,
	.link_freq = 1250000000,
	.res_list = ar1223_res_list,
	.res_list_size = ARRAY_SIZE(ar1223_res_list),
	.code_list = ar1223_code_list,
	.code_list_size = ARRAY_SIZE(ar1223_code_list),
	.multiple_of_llpck = 1 },
};

#endif //__SENSOR_TABLES_H__