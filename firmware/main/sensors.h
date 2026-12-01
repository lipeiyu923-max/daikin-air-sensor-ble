#ifndef DAIKIN_SENSORS_H
#define DAIKIN_SENSORS_H

#include <stdbool.h>
#include <stdint.h>

enum {
    DAIKIN_SENS_TH = 1u << 0,
    DAIKIN_SENS_CO2 = 1u << 1,
    DAIKIN_SENS_PM25 = 1u << 2,
    DAIKIN_SENS_PM_MEASURING = 1u << 3,
    DAIKIN_SENS_CO2_WARMUP = 1u << 4,
    DAIKIN_SENS_TVOC = 1u << 6,
    DAIKIN_SENS_TVOC_WARMUP = 1u << 7,
};

typedef struct {
    uint8_t flags;
    int16_t temp_x10;
    uint8_t humidity_pct;
    uint16_t co2_ppm;
    uint16_t pm25_ug_m3;
    uint16_t tvoc_ppb;
} daikin_readings_t;

static inline uint16_t daikin_ab_tvoc_value(uint16_t tvoc_ppb)
{
    uint32_t scaled = (uint32_t)tvoc_ppb * 3;
    return scaled > 10000 ? 10000 : (uint16_t)scaled;
}

typedef enum {
    DAIKIN_CAL_OK = 0,
    DAIKIN_CAL_WARMUP,
    DAIKIN_CAL_TRANSPORT,
    DAIKIN_CAL_RESPONSE,
} daikin_cal_result_t;

bool daikin_sensors_init(void);
daikin_readings_t daikin_sensors_read(void);
void daikin_sgp30_sample(daikin_readings_t *readings);

/* Temperature offset in tenths of a degree Celsius, range 0..100, default 60. */
bool daikin_sensors_set_temp_offset(int16_t offset_x10);
int16_t daikin_sensors_get_temp_offset(void);

/* Manual CM1106 calibration to 420 ppm; rejected while the sensor warms up. */
daikin_cal_result_t daikin_cm1106_calibrate(void);

#endif
