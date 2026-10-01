#ifndef __SENSOR_TABLES_H__
#define __SENSOR_TABLES_H__
#include <linux/kernel.h>

#define SENSOR_CHIP_ID_ONSEMI_AR0830        0x0553

struct resolution {
    unsigned int width;
    unsigned int height;
    unsigned int framerates;
    unsigned int mode;
};

/* AR0830 default setting for 4 data lanes and data frequency 750 MHz */
static struct resolution ar0830_res_list[] = {
    { .width = 3840, .height = 2160, .framerates = 30, .mode = 0 },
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
       * Re-adjusted MCU command table reports LINE_LENGTH_PCK (0x6064)
       * directly in pixel_rate units (active pixels + horizontal blanking),
       * so no scaling is needed. The old table returned twice that, hence
       * this used to be 2; keeping the /2 makes HBLANK go negative.
       */
      .multiple_of_llpck = 1 },
};

#endif //__SENSOR_TABLES_H__