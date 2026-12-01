#include "sensors.h"

#include <inttypes.h>
#include <math.h>
#include <stddef.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#define HDC_ADDR 0x40
#define PM_ADDR 0x28
#define SGP_ADDR 0x58
#define BB_HALF_US 5
#define BB_CLOCK_TIMEOUT_US 500
#define RETRY_US (10LL * 1000 * 1000)
#define HEALTH_LOG_US (60LL * 1000 * 1000)
#define SGP_WARMUP_US (15LL * 1000 * 1000)
#define CM_WARMUP_US (180LL * 1000 * 1000)
#define CM_UART UART_NUM_1

#define TEMP_OFFSET_DEFAULT_X10 60
#define TEMP_OFFSET_MAX_X10 100
#define NVS_NAMESPACE "daikin_cal"
#define HOUR_US (3600LL * 1000 * 1000)
#define BASELINE_MIN_HOURS 12
#define CO2_CAL_TARGET_PPM 420
#define CO2_AUTO_MIN_PPM 390
#define CO2_AUTO_MAX_PPM 430
#define CO2_AUTO_SKIP_US (10LL * 60 * 1000 * 1000)
#define CO2_AUTO_WINDOW_US (30LL * 60 * 1000 * 1000)
#define CO2_AUTO_LIMIT_US (24LL * 3600 * 1000 * 1000)

static const char *TAG = "DAIKIN_SENS";

typedef struct {
    int sda;
    int scl;
    bool bitbang;
    i2c_master_bus_handle_t handle;
    int64_t retry_us;
} sensor_bus_t;

typedef enum {
    SENSOR_OK,
    SENSOR_INIT,
    SENSOR_TRANSPORT,
    SENSOR_TIMEOUT,
    SENSOR_SHORT_FRAME,
    SENSOR_HEADER,
    SENSOR_CHECKSUM,
    SENSOR_VALUE,
    SENSOR_CLOSED,
    SENSOR_FAULT,
    SENSOR_STATUS,
} sensor_error_t;

typedef struct {
    const char *name;
    sensor_error_t error;
    uint32_t failures;
    uint32_t streak;
    int64_t logged_us;
} sensor_health_t;

static sensor_bus_t s_th_bus = { .sda = 19, .scl = 21, .bitbang = true };
static sensor_bus_t s_pm_bus = { .sda = 23, .scl = 22 };
static sensor_bus_t *s_hdc_bus;
static i2c_master_dev_handle_t s_hdc;
static i2c_master_dev_handle_t s_pm;
static i2c_master_dev_handle_t s_sgp;
static bool s_hdc_ready;
static bool s_uart_ready;
static int64_t s_hdc_retry_us;
static int64_t s_uart_retry_us;
static int64_t s_pm_retry_us;
static int64_t s_sgp_retry_us;
static int64_t s_sgp_initialized_us;
static bool s_humidity_known;
static uint16_t s_humidity;
static uint32_t s_iaq_attempts;
static uint32_t s_iaq_tx_ok;
static int64_t s_iaq_last_us;
static int64_t s_iaq_interval_min_us;
static int64_t s_iaq_interval_max_us;
static sensor_health_t s_health[] = {
    { .name = "HDC1080" }, { .name = "CM1106" }, { .name = "PM2105" },
    { .name = "SGP30" }, { .name = "SGP30 humidity" },
};

enum { HEALTH_TH, HEALTH_CO2, HEALTH_PM, HEALTH_TVOC, HEALTH_COMP };

static int16_t s_temp_offset_x10 = TEMP_OFFSET_DEFAULT_X10;
static bool s_nvs_ready;
static nvs_handle_t s_nvs;
static uint32_t s_uptime_hours;
static int64_t s_last_hour_us;
static uint16_t s_base_co2;
static uint16_t s_base_tvoc;
static bool s_base_valid;
static bool s_base_restored;
static int64_t s_co2_streak_start_us;
static int64_t s_last_auto_cal_us;

/* Magnus saturation-vapour-pressure factor; the 0.06112 kPa scale cancels in ratios. */
static float magnus_es(float t)
{
    return expf(17.62f * t / (243.12f + t));
}

static void health_update(int sensor, sensor_error_t error, int detail)
{
    static const char *const reasons[] = {
        "ok", "initialization", "transport", "timeout", "short frame", "header", "checksum",
        "value", "closed", "sensor fault", "unknown status",
    };
    sensor_health_t *health = &s_health[sensor];
    if (error == SENSOR_OK) {
        if (health->error != SENSOR_OK) {
            ESP_LOGI(TAG, "%s recovered after %" PRIu32 " failures",
                     health->name, health->streak);
        }
        health->error = SENSOR_OK;
        health->streak = 0;
        return;
    }
    ++health->failures;
    ++health->streak;
    int64_t now = esp_timer_get_time();
    if (health->error == SENSOR_OK || now - health->logged_us >= HEALTH_LOG_US) {
        ESP_LOGW(TAG, "%s error=%s detail=%d streak=%" PRIu32 " total=%" PRIu32,
                 health->name, reasons[error], detail, health->streak, health->failures);
        health->logged_us = now;
    }
    health->error = error;
}

static void health_log(void)
{
    static int64_t last;
    int64_t now = esp_timer_get_time();
    if (now - last < HEALTH_LOG_US) return;
    last = now;
    ESP_LOGI(TAG, "failures th=%" PRIu32 " co2=%" PRIu32 " pm=%" PRIu32
             " tvoc=%" PRIu32 " compensation=%" PRIu32,
             s_health[HEALTH_TH].failures, s_health[HEALTH_CO2].failures,
             s_health[HEALTH_PM].failures, s_health[HEALTH_TVOC].failures,
             s_health[HEALTH_COMP].failures);
    ESP_LOGI(TAG, "IAQ commands attempts=%" PRIu32 " tx_ok=%" PRIu32 " interval_min/max_us=%" PRId64 "/%" PRId64,
             s_iaq_attempts, s_iaq_tx_ok, s_iaq_interval_min_us, s_iaq_interval_max_us);
}

static void bb_delay(void)
{
    esp_rom_delay_us(BB_HALF_US);
}

static esp_err_t bb_high(sensor_bus_t *bus)
{
    gpio_set_level(bus->scl, 1);
    int64_t deadline = esp_timer_get_time() + BB_CLOCK_TIMEOUT_US;
    while (!gpio_get_level(bus->scl)) {
        if (esp_timer_get_time() >= deadline) return ESP_ERR_TIMEOUT;
        bb_delay();
    }
    bb_delay();
    return ESP_OK;
}

static esp_err_t bb_release(sensor_bus_t *bus)
{
    const gpio_config_t io = {
        .pin_bit_mask = (1ULL << bus->sda) | (1ULL << bus->scl),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) return err;
    gpio_set_level(bus->sda, 1);
    err = bb_high(bus);
    if (err != ESP_OK) return err;
    return gpio_get_level(bus->sda) ? ESP_OK : ESP_ERR_INVALID_STATE;
}

static esp_err_t bb_stop(sensor_bus_t *bus)
{
    gpio_set_level(bus->scl, 0);
    gpio_set_level(bus->sda, 0);
    bb_delay();
    esp_err_t err = bb_high(bus);
    gpio_set_level(bus->sda, 1);
    bb_delay();
    return err;
}

static esp_err_t bb_write_byte(sensor_bus_t *bus, uint8_t value)
{
    for (int bit = 7; bit >= 0; --bit) {
        gpio_set_level(bus->sda, (value >> bit) & 1);
        bb_delay();
        esp_err_t err = bb_high(bus);
        if (err != ESP_OK) return err;
        gpio_set_level(bus->scl, 0);
        bb_delay();
    }
    gpio_set_level(bus->sda, 1);
    bb_delay();
    esp_err_t err = bb_high(bus);
    if (err != ESP_OK) return err;
    int nack = gpio_get_level(bus->sda);
    gpio_set_level(bus->scl, 0);
    bb_delay();
    return nack ? ESP_ERR_NOT_FOUND : ESP_OK;
}

static esp_err_t bb_start(sensor_bus_t *bus, uint8_t address, bool read)
{
    esp_err_t err = bb_release(bus);
    if (err != ESP_OK) return err;
    gpio_set_level(bus->sda, 0);
    bb_delay();
    gpio_set_level(bus->scl, 0);
    bb_delay();
    return bb_write_byte(bus, (uint8_t)((address << 1) | read));
}

static esp_err_t bb_read_byte(sensor_bus_t *bus, uint8_t *value, bool ack)
{
    uint8_t result = 0;
    gpio_set_level(bus->sda, 1);
    for (int bit = 0; bit < 8; ++bit) {
        esp_err_t err = bb_high(bus);
        if (err != ESP_OK) return err;
        result = (uint8_t)((result << 1) | gpio_get_level(bus->sda));
        gpio_set_level(bus->scl, 0);
        bb_delay();
    }
    gpio_set_level(bus->sda, !ack);
    bb_delay();
    esp_err_t err = bb_high(bus);
    if (err != ESP_OK) return err;
    gpio_set_level(bus->scl, 0);
    gpio_set_level(bus->sda, 1);
    bb_delay();
    *value = result;
    return ESP_OK;
}

static esp_err_t bus_ensure(sensor_bus_t *bus)
{
    if (bus->bitbang || bus->handle) return ESP_OK;
    int64_t now = esp_timer_get_time();
    if (now < bus->retry_us) return ESP_ERR_INVALID_STATE;
    bus->retry_us = now + RETRY_US;
    const i2c_master_bus_config_t config = {
        .i2c_port = -1,
        .sda_io_num = bus->sda,
        .scl_io_num = bus->scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&config, &bus->handle);
    if (err == ESP_OK) ESP_LOGI(TAG, "hardware I2C ready on %d/%d", bus->sda, bus->scl);
    return err;
}

static esp_err_t bus_probe(sensor_bus_t *bus, uint8_t address)
{
    esp_err_t err = bus_ensure(bus);
    if (err != ESP_OK) return err;
    if (!bus->bitbang) return i2c_master_probe(bus->handle, address, 15);
    err = bb_start(bus, address, false);
    esp_err_t stop = bb_stop(bus);
    return err != ESP_OK ? err : stop;
}

static esp_err_t bus_device(sensor_bus_t *bus, uint8_t address,
                            i2c_master_dev_handle_t *device)
{
    esp_err_t err = bus_ensure(bus);
    if (err != ESP_OK || bus->bitbang || *device) return err;
    const i2c_device_config_t config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = 100000,
    };
    return i2c_master_bus_add_device(bus->handle, &config, device);
}

static esp_err_t bus_write(sensor_bus_t *bus, i2c_master_dev_handle_t device,
                          uint8_t address, const uint8_t *data, size_t size)
{
    if (!bus->bitbang) return device ? i2c_master_transmit(device, data, size, 50)
                                     : ESP_ERR_INVALID_STATE;
    esp_err_t err = bb_start(bus, address, false);
    for (size_t i = 0; i < size && err == ESP_OK; ++i) err = bb_write_byte(bus, data[i]);
    esp_err_t stop = bb_stop(bus);
    return err != ESP_OK ? err : stop;
}

static esp_err_t bus_read(sensor_bus_t *bus, i2c_master_dev_handle_t device,
                         uint8_t address, uint8_t *data, size_t size)
{
    if (!bus->bitbang) return device ? i2c_master_receive(device, data, size, 50)
                                     : ESP_ERR_INVALID_STATE;
    esp_err_t err = bb_start(bus, address, true);
    for (size_t i = 0; i < size && err == ESP_OK; ++i) {
        err = bb_read_byte(bus, &data[i], i + 1 < size);
    }
    esp_err_t stop = bb_stop(bus);
    return err != ESP_OK ? err : stop;
}

static bool hdc_ensure(void)
{
    if (s_hdc_ready) return true;
    int64_t now = esp_timer_get_time();
    if (now < s_hdc_retry_us) return false;
    s_hdc_retry_us = now + RETRY_US;
    sensor_bus_t *buses[] = { &s_th_bus, &s_pm_bus };
    esp_err_t err = ESP_ERR_NOT_FOUND;
    for (size_t i = 0; i < 2; ++i) {
        err = bus_probe(buses[i], HDC_ADDR);
        if (err != ESP_OK) continue;
        if (s_hdc && s_hdc_bus != buses[i]) {
            err = i2c_master_bus_rm_device(s_hdc);
            if (err != ESP_OK) break;
            s_hdc = NULL;
        }
        err = bus_device(buses[i], HDC_ADDR, &s_hdc);
        if (err != ESP_OK) break;
        s_hdc_bus = buses[i];
        s_hdc_ready = true;
        ESP_LOGI(TAG, "HDC1080 ready on %d/%d (%s)", s_hdc_bus->sda,
                 s_hdc_bus->scl, s_hdc_bus->bitbang ? "bitbang" : "hardware");
        return true;
    }
    health_update(HEALTH_TH, SENSOR_INIT, err);
    return false;
}

static bool uart_ensure(void)
{
    if (s_uart_ready) return true;
    int64_t now = esp_timer_get_time();
    if (now < s_uart_retry_us) return false;
    s_uart_retry_us = now + RETRY_US;
    const uart_config_t config = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(CM_UART, 512, 512, 0, NULL, 0);
    if (err == ESP_OK) {
        err = uart_param_config(CM_UART, &config);
        if (err == ESP_OK) err = uart_set_pin(CM_UART, 17, 16, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        if (err != ESP_OK) uart_driver_delete(CM_UART);
    }
    s_uart_ready = err == ESP_OK;
    if (!s_uart_ready) health_update(HEALTH_CO2, SENSOR_INIT, err);
    return s_uart_ready;
}

static bool hdc_read(int16_t *temperature, uint8_t *humidity)
{
    if (!hdc_ensure()) return false;
    const uint8_t reg = 0;
    esp_err_t err = bus_write(s_hdc_bus, s_hdc, HDC_ADDR, &reg, 1);
    uint8_t frame[4];
    if (err == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(20));
        err = bus_read(s_hdc_bus, s_hdc, HDC_ADDR, frame, sizeof(frame));
    }
    if (err != ESP_OK) {
        health_update(HEALTH_TH, SENSOR_TRANSPORT, err);
        if (s_health[HEALTH_TH].streak >= 3) {
            s_hdc_ready = false;
            s_hdc_retry_us = esp_timer_get_time() + RETRY_US;
        }
        return false;
    }
    uint16_t raw = ((uint16_t)frame[0] << 8) | frame[1];
    float t_raw = raw * (165.0f / 65536.0f) - 40.0f;
    if (!raw || raw == UINT16_MAX || t_raw < -40 || t_raw > 85) {
        health_update(HEALTH_TH, SENSOR_VALUE, raw);
        return false;
    }
    float t = t_raw - s_temp_offset_x10 / 10.0f;
    uint16_t raw_rh = ((uint16_t)frame[2] << 8) | frame[3];
    float rh_raw = raw_rh * (100.0f / 65536.0f);
    float rh = rh_raw * magnus_es(t_raw) / magnus_es(t);
    uint32_t rh_rounded = (uint32_t)(rh + 0.5f);
    *temperature = (int16_t)(t * 10 + (t >= 0 ? 0.5f : -0.5f));
    *humidity = (uint8_t)(rh_rounded > 100 ? 100 : rh_rounded);
    health_update(HEALTH_TH, SENSOR_OK, 0);
    return true;
}

static uint8_t cm_crc(const uint8_t *data, size_t size)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < size; ++i) sum += data[i];
    return (uint8_t)(0 - sum);
}

static bool cm_read(uint16_t *co2)
{
    if (!uart_ensure()) return false;
    uint8_t request[] = { 0x11, 0x01, 0x01, 0 };
    request[3] = cm_crc(request, 3);
    uart_flush_input(CM_UART);
    if (uart_write_bytes(CM_UART, request, sizeof(request)) != sizeof(request)) {
        health_update(HEALTH_CO2, SENSOR_TRANSPORT, ESP_FAIL);
        return false;
    }
    uint8_t frame[8];
    int count = uart_read_bytes(CM_UART, frame, sizeof(frame), pdMS_TO_TICKS(300));
    if (count != sizeof(frame)) {
        health_update(HEALTH_CO2, count == 0 ? SENSOR_TIMEOUT
                      : count < 0 ? SENSOR_TRANSPORT : SENSOR_SHORT_FRAME, count);
        return false;
    }
    if (frame[0] != 0x16 || frame[1] != 5 || frame[2] != 1) {
        health_update(HEALTH_CO2, SENSOR_HEADER, frame[0]);
        return false;
    }
    if (frame[7] != cm_crc(frame, 7)) {
        health_update(HEALTH_CO2, SENSOR_CHECKSUM, frame[7]);
        return false;
    }
    *co2 = ((uint16_t)frame[3] << 8) | frame[4];
    health_update(HEALTH_CO2, SENSOR_OK, 0);
    return true;
}

daikin_cal_result_t daikin_cm1106_calibrate(void)
{
    int64_t now = esp_timer_get_time();
    if (now < CM_WARMUP_US) {
        ESP_LOGW(TAG, "CO2 calibration rejected: warmup %" PRId64 "s < 180s", now / 1000000);
        return DAIKIN_CAL_WARMUP;
    }
    if (!uart_ensure()) return DAIKIN_CAL_TRANSPORT;
    uint8_t request[] = { 0x11, 0x03, 0x03,
                          (uint8_t)(CO2_CAL_TARGET_PPM >> 8), (uint8_t)CO2_CAL_TARGET_PPM, 0 };
    request[5] = cm_crc(request, 5);
    uart_flush_input(CM_UART);
    if (uart_write_bytes(CM_UART, request, sizeof(request)) != sizeof(request)) {
        health_update(HEALTH_CO2, SENSOR_TRANSPORT, ESP_FAIL);
        ESP_LOGW(TAG, "CO2 calibration failed: uart write");
        return DAIKIN_CAL_TRANSPORT;
    }
    uint8_t frame[4];
    int count = uart_read_bytes(CM_UART, frame, sizeof(frame), pdMS_TO_TICKS(300));
    if (count != sizeof(frame)) {
        health_update(HEALTH_CO2, count == 0 ? SENSOR_TIMEOUT
                      : count < 0 ? SENSOR_TRANSPORT : SENSOR_SHORT_FRAME, count);
        ESP_LOGW(TAG, "CO2 calibration failed: response count=%d", count);
        return DAIKIN_CAL_TRANSPORT;
    }
    if (frame[0] != 0x16 || frame[1] != 0x01 || frame[2] != 0x03
        || frame[3] != cm_crc(frame, 3)) {
        health_update(HEALTH_CO2, SENSOR_HEADER, frame[0]);
        ESP_LOGW(TAG, "CO2 calibration failed: response %02x %02x %02x %02x",
                 frame[0], frame[1], frame[2], frame[3]);
        return DAIKIN_CAL_RESPONSE;
    }
    health_update(HEALTH_CO2, SENSOR_OK, 0);
    ESP_LOGI(TAG, "CO2 calibrated to %d ppm", CO2_CAL_TARGET_PPM);
    return DAIKIN_CAL_OK;
}

static uint8_t pm_read(uint16_t *pm25)
{
    int64_t now = esp_timer_get_time();
    if (now < s_pm_retry_us) return 0;
    if (!s_pm_bus.bitbang && !s_pm) {
        s_pm_retry_us = now + RETRY_US;
        esp_err_t err = bus_device(&s_pm_bus, PM_ADDR, &s_pm);
        if (err != ESP_OK) {
            health_update(HEALTH_PM, SENSOR_INIT, err);
            return 0;
        }
    }
    uint8_t frame[12];
    esp_err_t err = bus_read(&s_pm_bus, s_pm, PM_ADDR, frame, sizeof(frame));
    if (err != ESP_OK) {
        s_pm_retry_us = esp_timer_get_time() + RETRY_US;
        health_update(HEALTH_PM, SENSOR_TRANSPORT, err);
        return 0;
    }
    s_pm_retry_us = 0;
    if (frame[0] != 0x16) {
        health_update(HEALTH_PM, SENSOR_HEADER, frame[0]);
        return 0;
    }
    if (frame[2] == 3) {
        health_update(HEALTH_PM, SENSOR_OK, 0);
        return DAIKIN_SENS_PM_MEASURING;
    }
    if (frame[2] != 0x80) {
        sensor_error_t error = frame[2] == 1 ? SENSOR_CLOSED
            : frame[2] == 2 ? SENSOR_FAULT : SENSOR_STATUS;
        health_update(HEALTH_PM, error, frame[2]);
        ESP_LOGD(TAG, "PM2105 raw: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x",
                 frame[0], frame[1], frame[2], frame[3], frame[4], frame[5],
                 frame[6], frame[7], frame[8], frame[9], frame[10], frame[11]);
        return 0;
    }
    *pm25 = ((uint16_t)frame[5] << 8) | frame[6];
    health_update(HEALTH_PM, SENSOR_OK, 0);
    return DAIKIN_SENS_PM25;
}

static uint8_t sgp_crc(const uint8_t *word)
{
    uint8_t crc = 0xff;
    for (int i = 0; i < 2; ++i) {
        crc ^= word[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (uint8_t)((crc << 1) ^ (crc & 0x80 ? 0x31 : 0));
        }
    }
    return crc;
}

static esp_err_t sgp_read(const uint8_t command[2], uint8_t *response, size_t size)
{
    bool measure = command[0] == 0x20 && command[1] == 0x08;
    if (measure) {
        int64_t now = esp_timer_get_time();
        if (s_iaq_last_us) {
            int64_t interval = now - s_iaq_last_us;
            if (!s_iaq_interval_min_us || interval < s_iaq_interval_min_us) s_iaq_interval_min_us = interval;
            if (interval > s_iaq_interval_max_us) s_iaq_interval_max_us = interval;
        }
        s_iaq_last_us = now;
        ++s_iaq_attempts;
    }
    esp_err_t err = bus_write(&s_th_bus, s_sgp, SGP_ADDR, command, 2);
    if (err != ESP_OK) return err;
    if (measure) ++s_iaq_tx_ok;
    vTaskDelay(pdMS_TO_TICKS(20) + 1);
    err = bus_read(&s_th_bus, s_sgp, SGP_ADDR, response, size);
    if (err != ESP_OK) return err;
    for (size_t i = 0; i < size; i += 3) {
        if (sgp_crc(response + i) != response[i + 2]) return ESP_ERR_INVALID_CRC;
    }
    return ESP_OK;
}

static void sgp_compensate(const daikin_readings_t *readings)
{
    uint16_t humidity = 0;
    if (readings->flags & DAIKIN_SENS_TH) {
        float t = readings->temp_x10 / 10.0f;
        float vapor = readings->humidity_pct * 0.06112f * magnus_es(t);
        float absolute = 216.7f * vapor / (273.15f + t);
        humidity = (uint16_t)fminf(absolute * 256 + 0.5f, 65535);
    }
    if (s_humidity_known && humidity == s_humidity) return;
    uint8_t command[] = { 0x20, 0x61, (uint8_t)(humidity >> 8), (uint8_t)humidity, 0 };
    command[4] = sgp_crc(command + 2);
    esp_err_t err = bus_write(&s_th_bus, s_sgp, SGP_ADDR, command, sizeof(command));
    if (err == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(20) + 1);
        s_humidity = humidity;
        s_humidity_known = true;
        health_update(HEALTH_COMP, SENSOR_OK, 0);
    } else {
        health_update(HEALTH_COMP, SENSOR_TRANSPORT, err);
    }
}

static bool sgp_read_baseline(uint16_t *co2, uint16_t *tvoc)
{
    const uint8_t command[] = { 0x20, 0x15 };
    uint8_t result[6];
    esp_err_t err = sgp_read(command, result, sizeof(result));
    if (err != ESP_OK) {
        health_update(HEALTH_TVOC, err == ESP_ERR_INVALID_CRC ? SENSOR_CHECKSUM : SENSOR_TRANSPORT, err);
        return false;
    }
    *co2 = ((uint16_t)result[0] << 8) | result[1];
    *tvoc = ((uint16_t)result[3] << 8) | result[4];
    return true;
}

static void sgp_restore_baseline(void)
{
    if (!s_base_valid || s_base_restored) return;
    uint8_t command[] = { 0x20, 0x1e,
        (uint8_t)(s_base_co2 >> 8), (uint8_t)s_base_co2, 0,
        (uint8_t)(s_base_tvoc >> 8), (uint8_t)s_base_tvoc, 0 };
    command[4] = sgp_crc(command + 2);
    command[7] = sgp_crc(command + 5);
    esp_err_t err = bus_write(&s_th_bus, s_sgp, SGP_ADDR, command, sizeof(command));
    if (err == ESP_OK) {
        s_base_restored = true;
        ESP_LOGI(TAG, "SGP30 baseline restored: co2=%u tvoc=%u", s_base_co2, s_base_tvoc);
    } else {
        ESP_LOGW(TAG, "SGP30 baseline restore failed: %d", err);
    }
}

void daikin_sgp30_sample(daikin_readings_t *readings)
{
    health_log();
    readings->flags &= ~(DAIKIN_SENS_TVOC | DAIKIN_SENS_TVOC_WARMUP);
    readings->tvoc_ppb = 0;
    if (!s_sgp_initialized_us) {
        int64_t now = esp_timer_get_time();
        if (now < s_sgp_retry_us) return;
        s_sgp_retry_us = now + RETRY_US;
        esp_err_t err = bus_device(&s_th_bus, SGP_ADDR, &s_sgp);
        const uint8_t feature_command[] = { 0x20, 0x2f };
        const uint8_t init_command[] = { 0x20, 0x03 };
        uint8_t feature[3];
        if (err == ESP_OK) err = sgp_read(feature_command, feature, sizeof(feature));
        if (err == ESP_OK && (feature[0] & 0xf0)) err = ESP_ERR_INVALID_RESPONSE;
        if (err == ESP_OK) err = bus_write(&s_th_bus, s_sgp, SGP_ADDR, init_command, 2);
        if (err != ESP_OK) {
            health_update(HEALTH_TVOC, SENSOR_INIT, err);
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(10) + 1);
        s_sgp_initialized_us = esp_timer_get_time();
        s_humidity_known = false;
        s_base_restored = false;
        health_update(HEALTH_TVOC, SENSOR_OK, 0);
        ESP_LOGI(TAG, "SGP30 initialized: feature=0x%02x%02x; nvs=%d baseline_valid=%d",
                 feature[0], feature[1], s_nvs_ready, s_base_valid);
        sgp_restore_baseline();
        readings->flags |= DAIKIN_SENS_TVOC_WARMUP;
        return;
    }
    sgp_compensate(readings);
    const uint8_t measure_command[] = { 0x20, 0x08 };
    uint8_t result[6];
    esp_err_t err = sgp_read(measure_command, result, sizeof(result));
    if (err != ESP_OK) {
        health_update(HEALTH_TVOC, err == ESP_ERR_INVALID_CRC ? SENSOR_CHECKSUM : SENSOR_TRANSPORT, err);
        if (s_health[HEALTH_TVOC].streak >= 3) {
            s_sgp_initialized_us = 0;
            s_sgp_retry_us = esp_timer_get_time() + RETRY_US;
        }
        return;
    }
    health_update(HEALTH_TVOC, SENSOR_OK, 0);
    if (esp_timer_get_time() - s_sgp_initialized_us < SGP_WARMUP_US) {
        readings->flags |= DAIKIN_SENS_TVOC_WARMUP;
    } else {
        readings->tvoc_ppb = ((uint16_t)result[3] << 8) | result[4];
        readings->flags |= DAIKIN_SENS_TVOC;
    }
}

bool daikin_sensors_set_temp_offset(int16_t offset_x10)
{
    if (offset_x10 < 0 || offset_x10 > TEMP_OFFSET_MAX_X10) return false;
    s_temp_offset_x10 = offset_x10;
    if (s_nvs_ready) {
        esp_err_t err = nvs_set_u16(s_nvs, "temp_off", (uint16_t)offset_x10);
        if (err == ESP_OK) err = nvs_commit(s_nvs);
        if (err != ESP_OK) ESP_LOGW(TAG, "temp offset persist failed: %d", err);
    }
    ESP_LOGI(TAG, "temp offset set: %d.%d C", offset_x10 / 10, offset_x10 % 10);
    return true;
}

int16_t daikin_sensors_get_temp_offset(void)
{
    return s_temp_offset_x10;
}

static void nvs_load(void)
{
    s_nvs_ready = false;
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS init failed: %d; persistence disabled, factory NVS untouched", err);
        return;
    }
    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &s_nvs);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS open %s failed: %d; persistence disabled", NVS_NAMESPACE, err);
        return;
    }
    s_nvs_ready = true;
    uint16_t offset;
    if (nvs_get_u16(s_nvs, "temp_off", &offset) == ESP_OK && offset <= TEMP_OFFSET_MAX_X10) {
        s_temp_offset_x10 = (int16_t)offset;
        ESP_LOGI(TAG, "temp offset loaded: %d.%d C", offset / 10, offset % 10);
    }
    uint32_t hours;
    if (nvs_get_u32(s_nvs, "run_hours", &hours) == ESP_OK) s_uptime_hours = hours;
    uint8_t valid;
    uint16_t co2, tvoc;
    if (nvs_get_u8(s_nvs, "base_valid", &valid) == ESP_OK && valid == 1
        && nvs_get_u16(s_nvs, "base_co2", &co2) == ESP_OK
        && nvs_get_u16(s_nvs, "base_tvoc", &tvoc) == ESP_OK) {
        s_base_co2 = co2;
        s_base_tvoc = tvoc;
        s_base_valid = true;
    }
    s_last_hour_us = esp_timer_get_time();
    ESP_LOGI(TAG, "NVS ready: hours=%" PRIu32 " baseline_valid=%d", s_uptime_hours, s_base_valid);
}

static void persistence_tick(void)
{
    int64_t now = esp_timer_get_time();
    if (now - s_last_hour_us < HOUR_US) return;
    s_last_hour_us = now;
    ++s_uptime_hours;
    if (s_nvs_ready) {
        esp_err_t err = nvs_set_u32(s_nvs, "run_hours", s_uptime_hours);
        if (err == ESP_OK) err = nvs_commit(s_nvs);
        if (err != ESP_OK) ESP_LOGW(TAG, "run_hours persist failed: %d", err);
    }
    if (s_uptime_hours < BASELINE_MIN_HOURS || !s_sgp_initialized_us) return;
    uint16_t co2, tvoc;
    if (!sgp_read_baseline(&co2, &tvoc)) return;
    s_base_co2 = co2;
    s_base_tvoc = tvoc;
    s_base_valid = true;
    if (s_nvs_ready) {
        esp_err_t err = nvs_set_u16(s_nvs, "base_co2", co2);
        if (err == ESP_OK) err = nvs_set_u16(s_nvs, "base_tvoc", tvoc);
        if (err == ESP_OK) err = nvs_set_u8(s_nvs, "base_valid", 1);
        if (err == ESP_OK) err = nvs_commit(s_nvs);
        if (err != ESP_OK) ESP_LOGW(TAG, "baseline persist failed: %d", err);
    }
    ESP_LOGI(TAG, "SGP30 baseline saved: co2=%u tvoc=%u hours=%" PRIu32, co2, tvoc, s_uptime_hours);
}

static void co2_auto_cal_update(const daikin_readings_t *readings)
{
    int64_t now = esp_timer_get_time();
    bool in_range = (readings->flags & DAIKIN_SENS_CO2)
        && readings->co2_ppm >= CO2_AUTO_MIN_PPM && readings->co2_ppm <= CO2_AUTO_MAX_PPM;
    if (now < CO2_AUTO_SKIP_US || !in_range) {
        s_co2_streak_start_us = 0;
        return;
    }
    if (!s_co2_streak_start_us) {
        s_co2_streak_start_us = now;
        return;
    }
    if (now - s_co2_streak_start_us < CO2_AUTO_WINDOW_US) return;
    if (s_last_auto_cal_us && now - s_last_auto_cal_us < CO2_AUTO_LIMIT_US) return;
    ESP_LOGI(TAG, "CO2 auto calibration triggered: %u ppm stable for 30 min", readings->co2_ppm);
    daikin_cal_result_t result = daikin_cm1106_calibrate();
    s_last_auto_cal_us = now;
    s_co2_streak_start_us = 0;
    ESP_LOGI(TAG, "CO2 auto calibration result=%d", result);
}

bool daikin_sensors_init(void)
{
    vTaskDelay(pdMS_TO_TICKS(100));
    nvs_load();
    esp_err_t th_probe = bus_probe(&s_th_bus, HDC_ADDR);
    if (!s_pm_bus.handle) s_pm_bus.bitbang = true;
    esp_err_t pm_probe = bus_probe(&s_pm_bus, HDC_ADDR);
    if (!s_pm_bus.handle) s_pm_bus.bitbang = pm_probe == ESP_OK;
    if (th_probe != ESP_OK && pm_probe != ESP_OK) s_th_bus.bitbang = false;
    ESP_LOGI(TAG, "bus modes: 19/21=%s 23/22=%s",
             s_th_bus.bitbang ? "bitbang" : "hardware",
             s_pm_bus.bitbang ? "bitbang" : "hardware");
    bool th = hdc_ensure();
    bool co2 = uart_ensure();
    esp_err_t pm = bus_device(&s_pm_bus, PM_ADDR, &s_pm);
    esp_err_t sgp = bus_device(&s_th_bus, SGP_ADDR, &s_sgp);
    if (pm != ESP_OK) health_update(HEALTH_PM, SENSOR_INIT, pm);
    if (sgp != ESP_OK) health_update(HEALTH_TVOC, SENSOR_INIT, sgp);
    return th || co2 || pm == ESP_OK || sgp == ESP_OK;
}

daikin_readings_t daikin_sensors_read(void)
{
    daikin_readings_t readings = { 0 };
    if (hdc_read(&readings.temp_x10, &readings.humidity_pct)) readings.flags |= DAIKIN_SENS_TH;
    readings.flags |= pm_read(&readings.pm25_ug_m3);
    bool co2_ok = cm_read(&readings.co2_ppm);
    if (esp_timer_get_time() < CM_WARMUP_US) readings.flags |= DAIKIN_SENS_CO2_WARMUP;
    else if (co2_ok) readings.flags |= DAIKIN_SENS_CO2;
    co2_auto_cal_update(&readings);
    persistence_tick();
    return readings;
}
