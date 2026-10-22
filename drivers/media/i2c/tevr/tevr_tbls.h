#ifndef __SENSOR_TABLES_H__
#define __SENSOR_TABLES_H__
#include <linux/kernel.h>

#define SENSOR_CHIP_ID_ONSEMI_AR0830        0x0553
#define SENSOR_CHIP_ID_ONSEMI_AR0544        0x0453

struct resolution {
    unsigned int width;
    unsigned int height;
	u16 binning;
};

/*
 * AR0830 default setting for 4 data lanes and data frequency 750 MHz.
 *
 * No framerate field: tevr_enum_frame_interval() reports the MCU's live
 * configured rate (TEVR_REG_SENSOR_FRAMES_PER_SECOND via tevr->fps->cur.val),
 * the same source tevr_get_frame_interval() already uses. A hardcoded value
 * here would go stale the next time MCU firmware changes the rate -- it did
 * once already (this used to say 30 while the MCU had long been at 60,
 * which capped any client that negotiates off the advertised frame interval,
 * e.g. GStreamer's libcamerasrc defaulting its caps request to 30fps).
 */
static struct resolution ar0830_res_list[] = {
	{ .width = 3840, .height = 2160, .binning = 0x11 },
	{ .width = 1920, .height = 1080, .binning = 0x22 },
	{ .width = 1280, .height = 720,  .binning = 0x22 },
	{ .width = 640,  .height = 480,  .binning = 0x44 },
};

/*
 * AR0544 full resolution, matching the TEVS-AR0544 entry in
 * drivers/media/i2c/tevs/tevs_tbls.h. TEVR reads exposure/gain/timing live
 * from the MCU at probe time, so unlike tevs this table only needs to list
 * the resolution(s) the MCU exposes, not per-mode register values.
 */
static struct resolution ar0544_res_list[] = {
	{ .width = 2592, .height = 1944, .binning = 0x11 },
};

struct sensor_info {
    const u16 chip_id;
    struct resolution *res_list;
    u32 res_list_size;
    int multiple_of_llpck; //divisor to convert the MCU LINE_LENGTH_PCK reading into pixel_rate units.
};

static struct sensor_info tevr_sensor_table[] = {
    { .chip_id = SENSOR_CHIP_ID_ONSEMI_AR0830,
      .res_list = ar0830_res_list,
      .res_list_size = ARRAY_SIZE(ar0830_res_list),
      /*
       * Re-adjusted MCU command table reports LINE_LENGTH_PCK (0x6066)
       * directly in pixel_rate units (active pixels + horizontal blanking),
       * so no scaling is needed. The old table returned twice that, hence
       * this used to be 2; keeping the /2 makes HBLANK go negative.
       */
      .multiple_of_llpck = 1 },
    { .chip_id = SENSOR_CHIP_ID_ONSEMI_AR0544,
      .res_list = ar0544_res_list,
      .res_list_size = ARRAY_SIZE(ar0544_res_list),
      /*
       * Carried over from the AR0830 entry above (same MCU command table
       * convention), not yet confirmed against real AR0544 MCU firmware.
       * Verify by reading LINE_LENGTH_PCK/FRAME_LENGTH_LINES/FRAMES_PER_SECOND
       * back once the module is on the board, same as notes/tevr-hblank-llpck-rootcause.md.
       */
      .multiple_of_llpck = 1 },
};

#endif //__SENSOR_TABLES_H__