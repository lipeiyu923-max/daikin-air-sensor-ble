"""Run the real sensor C against temporary SDK mocks using the x86 host compiler."""

import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

SDK = r'''
#ifndef HOST_SDK_H
#define HOST_SDK_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_NO_MEM 0x101
#define ESP_ERR_INVALID_ARG 0x102
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_INVALID_SIZE 0x104
#define ESP_ERR_NOT_FOUND 0x105
#define ESP_ERR_NOT_SUPPORTED 0x106
#define ESP_ERR_TIMEOUT 0x107
#define ESP_ERR_INVALID_RESPONSE 0x108
#define ESP_ERR_INVALID_CRC 0x109

typedef uint32_t TickType_t;
/* Deliberately not a 1 ms tick: catches ms/tick API confusion. */
#define configTICK_RATE_HZ 100
#define portTICK_PERIOD_MS 10
#define pdMS_TO_TICKS(ms) ((TickType_t)((ms) / portTICK_PERIOD_MS))
void vTaskDelay(TickType_t ticks);
int64_t esp_timer_get_time(void);
void esp_rom_delay_us(uint32_t us);
void host_log(const char *level, const char *tag, const char *fmt, ...);
#define ESP_LOGI(tag, ...) host_log("I", tag, __VA_ARGS__)
#define ESP_LOGW(tag, ...) host_log("W", tag, __VA_ARGS__)
#define ESP_LOGD(tag, ...) host_log("D", tag, __VA_ARGS__)

typedef struct {
    uint64_t pin_bit_mask;
    int mode, pull_up_en, pull_down_en, intr_type;
} gpio_config_t;
#define GPIO_MODE_INPUT_OUTPUT_OD 1
#define GPIO_PULLUP_ENABLE 1
#define GPIO_PULLDOWN_DISABLE 0
esp_err_t gpio_config(const gpio_config_t *config);
esp_err_t gpio_set_level(int pin, uint32_t level);
int gpio_get_level(int pin);

typedef struct host_bus *i2c_master_bus_handle_t;
typedef struct host_device *i2c_master_dev_handle_t;
typedef struct {
    int i2c_port, sda_io_num, scl_io_num, clk_source, glitch_ignore_cnt;
    struct { unsigned enable_internal_pullup : 1; } flags;
} i2c_master_bus_config_t;
typedef struct {
    int dev_addr_length, device_address, scl_speed_hz;
} i2c_device_config_t;
#define I2C_CLK_SRC_DEFAULT 0
#define I2C_ADDR_BIT_LEN_7 0
esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *, i2c_master_bus_handle_t *);
esp_err_t i2c_master_probe(i2c_master_bus_handle_t, uint16_t, int);
esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t, const i2c_device_config_t *, i2c_master_dev_handle_t *);
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t);
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t, const uint8_t *, size_t, int);
esp_err_t i2c_master_receive(i2c_master_dev_handle_t, uint8_t *, size_t, int);

typedef struct { int baud_rate, data_bits, parity, stop_bits, flow_ctrl, source_clk; } uart_config_t;
#define UART_NUM_1 1
#define UART_DATA_8_BITS 8
#define UART_PARITY_DISABLE 0
#define UART_STOP_BITS_1 1
#define UART_HW_FLOWCTRL_DISABLE 0
#define UART_SCLK_DEFAULT 0
#define UART_PIN_NO_CHANGE -1
esp_err_t uart_driver_install(int, int, int, int, void *, int);
esp_err_t uart_param_config(int, const uart_config_t *);
esp_err_t uart_set_pin(int, int, int, int, int);
esp_err_t uart_driver_delete(int);
esp_err_t uart_flush_input(int);
int uart_write_bytes(int, const void *, size_t);
int uart_read_bytes(int, void *, uint32_t, TickType_t);

typedef uint32_t nvs_handle_t;
#define NVS_READWRITE 1
#define ESP_ERR_NVS_NOT_FOUND 0x1102
esp_err_t nvs_flash_init(void);
esp_err_t nvs_open(const char *, int, nvs_handle_t *);
esp_err_t nvs_get_u16(nvs_handle_t, const char *, uint16_t *);
esp_err_t nvs_get_u32(nvs_handle_t, const char *, uint32_t *);
esp_err_t nvs_get_u8(nvs_handle_t, const char *, uint8_t *);
esp_err_t nvs_set_u16(nvs_handle_t, const char *, uint16_t);
esp_err_t nvs_set_u32(nvs_handle_t, const char *, uint32_t);
esp_err_t nvs_set_u8(nvs_handle_t, const char *, uint8_t);
esp_err_t nvs_commit(nvs_handle_t);
#endif
'''

HARNESS = r'''
#include "host_sdk.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
/* Include, never copy/reimplement, the production translation unit. */
#include "SENSORS_SOURCE"
#if defined(_WIN32) && defined(__i386__)
/* The 32-bit Windows CRT exports exp, not expf. */
float expf(float x) { return (float)exp((double)x); }
#endif

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%s:%d: CHECK failed: %s\n", __func__, __LINE__, #expr); \
    return 1; } } while (0)
#define MOCK_REQUIRE(expr) do { if (!(expr)) { \
    fprintf(stderr, "mock contract at line %d: %s\n", __LINE__, #expr); exit(90); \
} } while (0)

struct host_bus { int index; };
struct host_device { int bus, address; };
static struct host_bus mock_buses[2] = { {0}, {1} };
static struct host_device mock_devices[2][128];
static int64_t now_us;
static int bus_create_calls[2], probe_calls[2][128], add_calls[2][128];
static int tx_calls[128], rx_calls[128], rm_calls;
static esp_err_t create_error[2], probe_error[2][128], add_error[2][128];
static esp_err_t tx_error[128], rx_error[128];
static uint8_t last_tx[128][64];
static size_t last_tx_size[128], last_rx_size[128];
static int probe_timeout, tx_timeout, rx_timeout;
static uint8_t sgp_feature[3], sgp_result[6], pm_frame[12], hdc_frame[4];
static uint8_t uart_frame[8], uart_request[16];
static uint8_t uart_cal_frame[4], sgp_baseline[6];
static int uart_cal_count;
static size_t uart_write_size;
#define NVS_MOCK_MAX 16
static struct { char key[16]; uint32_t value; int present; } nvs_store[NVS_MOCK_MAX];
static int nvs_store_count;
static esp_err_t nvs_flash_init_error, nvs_open_error, nvs_set_error, nvs_commit_error;
static int nvs_flash_init_calls, nvs_open_calls, nvs_commit_calls, nvs_set_calls;
static int uart_install_calls, uart_config_calls, uart_pin_calls, uart_delete_calls;
static int uart_write_calls, uart_read_calls, uart_flush_calls;
static int uart_install_error, uart_config_error, uart_pin_error, uart_count, uart_write_count;
static TickType_t uart_timeout, last_delay_ticks;
static int gpio_config_calls, gpio_set_calls, gpio_get_calls;
static int pin_level[64], stuck_sda, stuck_scl;
static int gpio_sda_queue[512], gpio_sda_size, gpio_sda_index;
static int gpio_event_pin[4096], gpio_event_level[4096], gpio_event_count;
static int delay_calls;
static char logs[32768];
static size_t log_used;
static int info_logs, warning_logs, debug_logs;

void host_log(const char *level, const char *tag, const char *fmt, ...)
{
    va_list ap;
    int n;
    if (!strcmp(level, "W")) ++warning_logs;
    if (!strcmp(level, "I")) ++info_logs;
    if (!strcmp(level, "D")) ++debug_logs;
    n = snprintf(logs + log_used, sizeof(logs) - log_used, "%s %s ", level, tag);
    MOCK_REQUIRE(n > 0 && (size_t)n < sizeof(logs) - log_used);
    log_used += n;
    va_start(ap, fmt);
    n = vsnprintf(logs + log_used, sizeof(logs) - log_used, fmt, ap);
    va_end(ap);
    MOCK_REQUIRE(n >= 0 && (size_t)n + 2 < sizeof(logs) - log_used);
    log_used += n;
    logs[log_used++] = '\n'; logs[log_used] = 0;
}
int64_t esp_timer_get_time(void) { return now_us; }
void esp_rom_delay_us(uint32_t us) { now_us += us; ++delay_calls; }
void vTaskDelay(TickType_t ticks)
{
    last_delay_ticks = ticks;
    now_us += (int64_t)ticks * portTICK_PERIOD_MS * 1000;
}
esp_err_t gpio_config(const gpio_config_t *config)
{
    ++gpio_config_calls;
    MOCK_REQUIRE(config->mode == GPIO_MODE_INPUT_OUTPUT_OD);
    MOCK_REQUIRE(config->pull_up_en == GPIO_PULLUP_ENABLE);
    return ESP_OK;
}
esp_err_t gpio_set_level(int pin, uint32_t level)
{
    MOCK_REQUIRE(pin >= 0 && pin < 64 && level <= 1);
    ++gpio_set_calls; pin_level[pin] = level;
    MOCK_REQUIRE(gpio_event_count < 4096);
    gpio_event_pin[gpio_event_count] = pin;
    gpio_event_level[gpio_event_count++] = level;
    return ESP_OK;
}
int gpio_get_level(int pin)
{
    MOCK_REQUIRE(pin >= 0 && pin < 64);
    ++gpio_get_calls;
    /* Hard fail as well as subprocess timeout if a busy loop makes no progress. */
    MOCK_REQUIRE(gpio_get_calls < 10000);
    if ((pin == 21 || pin == 22) && stuck_scl) return 0;
    if (pin == 19 || pin == 23) {
        if (stuck_sda) return 0;
        if (gpio_sda_index < gpio_sda_size) return gpio_sda_queue[gpio_sda_index++];
    }
    return pin_level[pin];
}
esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *config, i2c_master_bus_handle_t *bus)
{
    int i = config->sda_io_num == 19 ? 0 : 1;
    MOCK_REQUIRE(config->sda_io_num == 19 || config->sda_io_num == 23);
    MOCK_REQUIRE(config->scl_io_num == (i == 0 ? 21 : 22));
    ++bus_create_calls[i];
    if (create_error[i]) return create_error[i];
    *bus = &mock_buses[i]; return ESP_OK;
}
esp_err_t i2c_master_probe(i2c_master_bus_handle_t bus, uint16_t address, int timeout)
{
    MOCK_REQUIRE(bus && address < 128);
    ++probe_calls[bus->index][address]; probe_timeout = timeout;
    return probe_error[bus->index][address];
}
esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t bus, const i2c_device_config_t *config,
                                    i2c_master_dev_handle_t *device)
{
    int i = bus->index, a = config->device_address;
    MOCK_REQUIRE(a < 128 && config->scl_speed_hz == 100000);
    ++add_calls[i][a];
    if (add_error[i][a]) return add_error[i][a];
    *device = &mock_devices[i][a]; return ESP_OK;
}
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t device)
{ MOCK_REQUIRE(device); ++rm_calls; return ESP_OK; }
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t device, const uint8_t *data, size_t size, int timeout)
{
    int a = device->address;
    MOCK_REQUIRE(size <= 64); ++tx_calls[a];
    memcpy(last_tx[a], data, size); last_tx_size[a] = size; tx_timeout = timeout;
    return tx_error[a];
}
esp_err_t i2c_master_receive(i2c_master_dev_handle_t device, uint8_t *data, size_t size, int timeout)
{
    int a = device->address;
    const uint8_t *frame = NULL;
    size_t expected = 0;
    ++rx_calls[a]; last_rx_size[a] = size; rx_timeout = timeout;
    if (rx_error[a]) return rx_error[a];
    if (a == SGP_ADDR) {
        MOCK_REQUIRE(last_tx_size[a] == 2 && last_tx[a][0] == 0x20);
        if (last_tx[a][1] == 0x2f) { frame = sgp_feature; expected = 3; }
        if (last_tx[a][1] == 0x08) { frame = sgp_result; expected = 6; }
        if (last_tx[a][1] == 0x15) { frame = sgp_baseline; expected = 6; }
    }
    if (a == PM_ADDR) { frame = pm_frame; expected = 12; }
    if (a == HDC_ADDR) { frame = hdc_frame; expected = 4; }
    MOCK_REQUIRE(frame && size == expected);
    memcpy(data, frame, size); return ESP_OK;
}
esp_err_t uart_driver_install(int port, int rx, int tx, int queue, void *handle, int flags)
{
    MOCK_REQUIRE(port == CM_UART && rx == 512 && tx == 512 && !queue && !handle && !flags);
    ++uart_install_calls; return uart_install_error;
}
esp_err_t uart_param_config(int port, const uart_config_t *config)
{ MOCK_REQUIRE(port == CM_UART && config->baud_rate == 9600); ++uart_config_calls; return uart_config_error; }
esp_err_t uart_set_pin(int port, int tx, int rx, int rts, int cts)
{ MOCK_REQUIRE(port == CM_UART && tx == 17 && rx == 16 && rts == -1 && cts == -1); ++uart_pin_calls; return uart_pin_error; }
esp_err_t uart_driver_delete(int port)
{ MOCK_REQUIRE(port == CM_UART); ++uart_delete_calls; return ESP_OK; }
esp_err_t uart_flush_input(int port)
{ MOCK_REQUIRE(port == CM_UART); ++uart_flush_calls; return ESP_OK; }
int uart_write_bytes(int port, const void *data, size_t size)
{
    MOCK_REQUIRE(port == CM_UART && (size == 4 || size == 6));
    memcpy(uart_request, data, size); uart_write_size = size; ++uart_write_calls;
    return uart_write_count < 0 ? (int)size : uart_write_count;
}
int uart_read_bytes(int port, void *data, uint32_t size, TickType_t ticks)
{
    MOCK_REQUIRE(port == CM_UART && (size == 8 || size == 4));
    ++uart_read_calls; uart_timeout = ticks;
    if (size == 4) {
        if (uart_cal_count > 0) memcpy(data, uart_cal_frame, uart_cal_count > 4 ? 4 : uart_cal_count);
        return uart_cal_count;
    }
    if (uart_count > 0) memcpy(data, uart_frame, uart_count > 8 ? 8 : uart_count);
    return uart_count;
}

static int nvs_find(const char *key)
{ int i; for (i = 0; i < nvs_store_count; ++i) if (!strcmp(nvs_store[i].key, key)) return i; return -1; }
static void nvs_put(const char *key, uint32_t value)
{
    int i = nvs_find(key);
    if (i < 0) { MOCK_REQUIRE(nvs_store_count < NVS_MOCK_MAX); i = nvs_store_count++;
        strncpy(nvs_store[i].key, key, 15); nvs_store[i].key[15] = 0; }
    nvs_store[i].value = value; nvs_store[i].present = 1;
}
static int nvs_has(const char *key) { int i = nvs_find(key); return i >= 0 && nvs_store[i].present; }
static uint32_t nvs_value(const char *key)
{ int i = nvs_find(key); MOCK_REQUIRE(i >= 0 && nvs_store[i].present); return nvs_store[i].value; }
static void nvs_store_clear(void) { nvs_store_count = 0; memset(nvs_store, 0, sizeof(nvs_store)); }
esp_err_t nvs_flash_init(void) { ++nvs_flash_init_calls; return nvs_flash_init_error; }
esp_err_t nvs_open(const char *ns, int mode, nvs_handle_t *h)
{
    MOCK_REQUIRE(!strcmp(ns, "daikin_cal") && mode == NVS_READWRITE && h);
    ++nvs_open_calls; if (nvs_open_error) return nvs_open_error; *h = 1; return ESP_OK;
}
static esp_err_t nvs_get(nvs_handle_t h, const char *key, uint32_t *out)
{
    MOCK_REQUIRE(h == 1); int i = nvs_find(key);
    if (i < 0 || !nvs_store[i].present) return ESP_ERR_NVS_NOT_FOUND;
    *out = nvs_store[i].value; return ESP_OK;
}
esp_err_t nvs_get_u16(nvs_handle_t h, const char *k, uint16_t *o)
{ uint32_t v; esp_err_t e = nvs_get(h, k, &v); if (e == ESP_OK) *o = (uint16_t)v; return e; }
esp_err_t nvs_get_u32(nvs_handle_t h, const char *k, uint32_t *o) { return nvs_get(h, k, o); }
esp_err_t nvs_get_u8(nvs_handle_t h, const char *k, uint8_t *o)
{ uint32_t v; esp_err_t e = nvs_get(h, k, &v); if (e == ESP_OK) *o = (uint8_t)v; return e; }
static esp_err_t nvs_set(nvs_handle_t h, const char *k, uint32_t v)
{ MOCK_REQUIRE(h == 1); ++nvs_set_calls; if (nvs_set_error) return nvs_set_error; nvs_put(k, v); return ESP_OK; }
esp_err_t nvs_set_u16(nvs_handle_t h, const char *k, uint16_t v) { return nvs_set(h, k, v); }
esp_err_t nvs_set_u32(nvs_handle_t h, const char *k, uint32_t v) { return nvs_set(h, k, v); }
esp_err_t nvs_set_u8(nvs_handle_t h, const char *k, uint8_t v) { return nvs_set(h, k, v); }
esp_err_t nvs_commit(nvs_handle_t h) { MOCK_REQUIRE(h == 1); ++nvs_commit_calls; return nvs_commit_error; }

static void clear_logs(void)
{ log_used = 0; logs[0] = 0; info_logs = warning_logs = debug_logs = 0; }
static void reset_state(void)
{
    int i, a;
    now_us = 1000000;
    memset(bus_create_calls, 0, sizeof(bus_create_calls));
    memset(probe_calls, 0, sizeof(probe_calls)); memset(add_calls, 0, sizeof(add_calls));
    memset(tx_calls, 0, sizeof(tx_calls)); memset(rx_calls, 0, sizeof(rx_calls));
    memset(create_error, 0, sizeof(create_error)); memset(probe_error, 0, sizeof(probe_error));
    memset(add_error, 0, sizeof(add_error)); memset(tx_error, 0, sizeof(tx_error));
    memset(rx_error, 0, sizeof(rx_error)); memset(last_tx_size, 0, sizeof(last_tx_size));
    memset(last_rx_size, 0, sizeof(last_rx_size));
    for (i = 0; i < 2; ++i) for (a = 0; a < 128; ++a) {
        mock_devices[i][a].bus = i; mock_devices[i][a].address = a;
    }
    s_th_bus = (sensor_bus_t){ .sda = 19, .scl = 21, .handle = &mock_buses[0] };
    s_pm_bus = (sensor_bus_t){ .sda = 23, .scl = 22, .handle = &mock_buses[1] };
    s_hdc_bus = NULL; s_hdc = s_pm = s_sgp = NULL;
    s_hdc_ready = s_uart_ready = false;
    s_hdc_retry_us = s_uart_retry_us = s_pm_retry_us = s_sgp_retry_us = 0;
    s_sgp_initialized_us = 0; s_humidity_known = false; s_humidity = 0;
    for (i = 0; i < 5; ++i) {
        s_health[i].error = SENSOR_OK; s_health[i].failures = s_health[i].streak = 0;
        s_health[i].logged_us = 0;
    }
    gpio_config_calls = gpio_set_calls = gpio_get_calls = gpio_event_count = 0;
    gpio_sda_size = gpio_sda_index = 0; stuck_sda = stuck_scl = 0;
    for (i = 0; i < 64; ++i) pin_level[i] = 1;
    delay_calls = rm_calls = 0;
    uart_install_calls = uart_config_calls = uart_pin_calls = uart_delete_calls = 0;
    uart_write_calls = uart_read_calls = uart_flush_calls = 0;
    uart_install_error = uart_config_error = uart_pin_error = 0;
    uart_count = 8; uart_write_count = -1;
    memset(uart_frame, 0, sizeof(uart_frame));
    memset(pm_frame, 0, sizeof(pm_frame)); memset(hdc_frame, 0, sizeof(hdc_frame));
    sgp_feature[0] = 0; sgp_feature[1] = 0x22; sgp_feature[2] = sgp_crc(sgp_feature);
    sgp_result[0] = 0xbe; sgp_result[1] = 0xef; sgp_result[2] = 0x92;
    sgp_result[3] = 0; sgp_result[4] = 42; sgp_result[5] = sgp_crc(sgp_result + 3);
    pm_frame[0] = 0x16; pm_frame[1] = 0x0b; pm_frame[2] = 0x80;
    uart_frame[0] = 0x16; uart_frame[1] = 5; uart_frame[2] = 1;
    uart_frame[3] = 0x04; uart_frame[4] = 0xd2; uart_frame[7] = cm_crc(uart_frame, 7);
    uart_cal_count = 4; uart_write_size = 0;
    uart_cal_frame[0] = 0x16; uart_cal_frame[1] = 0x01; uart_cal_frame[2] = 0x03;
    uart_cal_frame[3] = cm_crc(uart_cal_frame, 3);
    sgp_baseline[0] = 0x12; sgp_baseline[1] = 0x34; sgp_baseline[2] = sgp_crc(sgp_baseline);
    sgp_baseline[3] = 0x56; sgp_baseline[4] = 0x78; sgp_baseline[5] = sgp_crc(sgp_baseline + 3);
    s_temp_offset_x10 = TEMP_OFFSET_DEFAULT_X10;
    s_nvs_ready = false; s_nvs = 0;
    s_uptime_hours = 0; s_last_hour_us = now_us;
    s_base_co2 = s_base_tvoc = 0; s_base_valid = false; s_base_restored = false;
    s_co2_streak_start_us = 0; s_last_auto_cal_us = 0;
    nvs_store_clear();
    nvs_flash_init_error = nvs_open_error = nvs_set_error = nvs_commit_error = 0;
    nvs_flash_init_calls = nvs_open_calls = nvs_commit_calls = nvs_set_calls = 0;
    clear_logs();
}
static void ready_sgp(void)
{
    s_sgp = &mock_devices[0][SGP_ADDR]; s_sgp_initialized_us = now_us;
    now_us += SGP_WARMUP_US;
    s_humidity_known = true; s_humidity = 0;
}
static void ready_hdc(void)
{ s_hdc_bus = &s_th_bus; s_hdc = &mock_devices[0][HDC_ADDR]; s_hdc_ready = true; }
static void queue_sda(int value)
{ MOCK_REQUIRE(gpio_sda_size < 512); gpio_sda_queue[gpio_sda_size++] = value; }
static void queue_byte(uint8_t value)
{ int i; for (i = 7; i >= 0; --i) queue_sda((value >> i) & 1); }
static int no_gpio(void)
{ return !gpio_config_calls && !gpio_set_calls && !gpio_get_calls; }

static int test_compiler_c99_math(void)
{
    volatile float x = 1.0f, y = 65535.0f;
    float e = expf(x), m = fminf(x, y);
    float constant = fminf(x, 65535), nested = 20.0f * expf(x);
    float compound_argument = fminf(x * 20 + 2.5f, 65535);
    fprintf(stderr, "native C99 math: expf(1)=%g fminf(1,65535)=%g literal=%g nested=%g\n",
            e, m, constant, nested);
    CHECK(e > 2.718f && e < 2.719f && m == 1.0f && constant == 1.0f);
    CHECK(nested > 54.36f && nested < 54.37f);
    fprintf(stderr, "compound fminf argument=%g expected=22.5\n", compound_argument);
    CHECK(compound_argument == 22.5f); return 0;
}
static int test_sgp_crc_vector(void)
{
    const uint8_t word[] = {0xbe, 0xef};
    CHECK(sgp_crc(word) == 0x92); return 0;
}
static int test_cm_checksum_and_valid_frame(void)
{
    const uint8_t request[] = {0x11, 0x01, 0x01};
    const uint8_t response[] = {0x16, 5, 1, 4, 0xd2, 0, 0};
    uint16_t value = 0;
    CHECK(cm_crc(request, 3) == 0xed);
    CHECK(cm_crc(response, 7) == 0x0e);
    CHECK(cm_read(&value) && value == 1234);
    CHECK(uart_request[3] == 0xed && uart_flush_calls == 1);
    CHECK(uart_timeout == pdMS_TO_TICKS(300)); return 0;
}
static int test_sgp_first_word_crc_failure(void)
{
    daikin_readings_t r = {.flags = DAIKIN_SENS_TH | DAIKIN_SENS_TVOC, .tvoc_ppb = 999};
    ready_sgp(); sgp_result[2] ^= 1;
    daikin_sgp30_sample(&r);
    CHECK(!(r.flags & (DAIKIN_SENS_TVOC | DAIKIN_SENS_TVOC_WARMUP)) && r.tvoc_ppb == 0);
    CHECK(r.flags & DAIKIN_SENS_TH);
    CHECK(s_health[HEALTH_TVOC].error == SENSOR_CHECKSUM);
    CHECK(strstr(logs, "SGP30 error=checksum")); return 0;
}
static int test_sgp_second_word_crc_failure(void)
{
    daikin_readings_t r = {.flags = DAIKIN_SENS_TVOC_WARMUP, .tvoc_ppb = 999};
    ready_sgp(); sgp_result[5] ^= 1;
    daikin_sgp30_sample(&r);
    CHECK(!(r.flags & (DAIKIN_SENS_TVOC | DAIKIN_SENS_TVOC_WARMUP)) && r.tvoc_ppb == 0);
    CHECK(s_health[HEALTH_TVOC].error == SENSOR_CHECKSUM);
    CHECK(strstr(logs, "SGP30 error=checksum")); return 0;
}
static int test_sgp_tvoc_second_word(void)
{
    daikin_readings_t r = {0}; ready_sgp();
    sgp_result[3] = 0x12; sgp_result[4] = 0x34; sgp_result[5] = sgp_crc(sgp_result + 3);
    daikin_sgp30_sample(&r);
    CHECK(r.flags == DAIKIN_SENS_TVOC && r.tvoc_ppb == 0x1234);
    CHECK(last_rx_size[SGP_ADDR] == 6 && rx_timeout == 50); return 0;
}
static int test_sgp_zero_is_valid(void)
{
    daikin_readings_t r = {.tvoc_ppb = 999}; ready_sgp();
    sgp_result[3] = sgp_result[4] = 0; sgp_result[5] = 0x81;
    daikin_sgp30_sample(&r);
    CHECK(r.flags == DAIKIN_SENS_TVOC && r.tvoc_ppb == 0); return 0;
}
static int test_sgp_warmup_exact_15_seconds(void)
{
    daikin_readings_t r = {.flags = DAIKIN_SENS_PM25, .tvoc_ppb = 999};
    int64_t measure_delay = (pdMS_TO_TICKS(20) + 1) * portTICK_PERIOD_MS * 1000LL;
    ready_sgp(); now_us = s_sgp_initialized_us + SGP_WARMUP_US - measure_delay - 1;
    daikin_sgp30_sample(&r);
    CHECK(r.flags == (DAIKIN_SENS_PM25 | DAIKIN_SENS_TVOC_WARMUP) && r.tvoc_ppb == 0);
    now_us = s_sgp_initialized_us + SGP_WARMUP_US - measure_delay;
    daikin_sgp30_sample(&r);
    CHECK(r.flags == (DAIKIN_SENS_PM25 | DAIKIN_SENS_TVOC) && r.tvoc_ppb == 42); return 0;
}
static int test_sgp_three_failures_reinitialize(void)
{
    daikin_readings_t r = {0}; int count; int64_t deadline;
    ready_sgp(); rx_error[SGP_ADDR] = ESP_ERR_TIMEOUT;
    daikin_sgp30_sample(&r); CHECK(s_sgp_initialized_us != 0);
    daikin_sgp30_sample(&r); CHECK(s_sgp_initialized_us != 0);
    daikin_sgp30_sample(&r); CHECK(s_sgp_initialized_us == 0);
    CHECK(s_health[HEALTH_TVOC].streak == 3);
    deadline = s_sgp_retry_us; CHECK(deadline - now_us == RETRY_US);
    count = tx_calls[SGP_ADDR]; rx_error[SGP_ADDR] = ESP_OK;
    now_us = deadline - 1; daikin_sgp30_sample(&r); CHECK(tx_calls[SGP_ADDR] == count);
    now_us = deadline; daikin_sgp30_sample(&r);
    CHECK(s_sgp_initialized_us && r.flags == DAIKIN_SENS_TVOC_WARMUP);
    CHECK(!s_humidity_known && s_health[HEALTH_TVOC].streak == 0);
    CHECK(strstr(logs, "SGP30 recovered after 3 failures")); return 0;
}
static int test_sgp_initial_probe_recovers_bounded(void)
{
    daikin_readings_t r = {.flags = DAIKIN_SENS_TVOC, .tvoc_ppb = 99};
    int64_t deadline; int i;
    rx_error[SGP_ADDR] = ESP_ERR_NOT_FOUND;
    daikin_sgp30_sample(&r);
    CHECK(s_sgp_initialized_us == 0 && r.flags == 0 && r.tvoc_ppb == 0);
    CHECK(s_health[HEALTH_TVOC].error == SENSOR_INIT);
    CHECK(strstr(logs, "SGP30 error=initialization"));
    deadline = s_sgp_retry_us;
    for (i = 0; i < 100; ++i) daikin_sgp30_sample(&r);
    CHECK(rx_calls[SGP_ADDR] == 1 && add_calls[0][SGP_ADDR] == 1);
    rx_error[SGP_ADDR] = ESP_OK; now_us = deadline;
    daikin_sgp30_sample(&r);
    CHECK(s_sgp_initialized_us && r.flags == DAIKIN_SENS_TVOC_WARMUP);
    CHECK(rx_calls[SGP_ADDR] == 2 && strstr(logs, "SGP30 recovered after 1 failures")); return 0;
}
static int test_sgp_feature_crc_rejected(void)
{
    daikin_readings_t r = {0}; sgp_feature[2] ^= 1;
    daikin_sgp30_sample(&r);
    CHECK(!s_sgp_initialized_us && !r.flags && tx_calls[SGP_ADDR] == 1);
    CHECK(s_health[HEALTH_TVOC].error == SENSOR_INIT);
    CHECK(strstr(logs, "error=initialization")); return 0;
}
static int test_sgp_feature_invalid_rejected(void)
{
    daikin_readings_t r = {0}; sgp_feature[0] = 0xf0; sgp_feature[2] = sgp_crc(sgp_feature);
    daikin_sgp30_sample(&r);
    CHECK(!s_sgp_initialized_us && !r.flags && tx_calls[SGP_ADDR] == 1);
    CHECK(s_health[HEALTH_TVOC].error == SENSOR_INIT); return 0;
}
static int test_humidity_unknown_zero_forced(void)
{
    daikin_readings_t r = {0}; s_sgp = &mock_devices[0][SGP_ADDR];
    CHECK(!s_humidity_known && s_humidity == 0);
    sgp_compensate(&r);
    CHECK(tx_calls[SGP_ADDR] == 1 && last_tx_size[SGP_ADDR] == 5);
    CHECK(last_tx[SGP_ADDR][0] == 0x20 && last_tx[SGP_ADDR][1] == 0x61);
    CHECK(last_tx[SGP_ADDR][2] == 0 && last_tx[SGP_ADDR][3] == 0 && last_tx[SGP_ADDR][4] == 0x81);
    CHECK(s_humidity_known && s_humidity == 0);
    sgp_compensate(&r); CHECK(tx_calls[SGP_ADDR] == 1); return 0;
}
static int test_humidity_failure_does_not_cache(void)
{
    daikin_readings_t r = {.flags = DAIKIN_SENS_TH, .temp_x10 = 250, .humidity_pct = 50};
    s_sgp = &mock_devices[0][SGP_ADDR]; tx_error[SGP_ADDR] = ESP_ERR_TIMEOUT;
    sgp_compensate(&r);
    CHECK(!s_humidity_known && s_humidity == 0);
    CHECK(s_health[HEALTH_COMP].error == SENSOR_TRANSPORT);
    CHECK(strstr(logs, "SGP30 humidity error=transport"));
    tx_error[SGP_ADDR] = ESP_OK; sgp_compensate(&r);
    CHECK(tx_calls[SGP_ADDR] == 2 && s_humidity_known && s_humidity == 2940);
    CHECK(strstr(logs, "SGP30 humidity recovered after 1 failures"));
    r.humidity_pct = 0; tx_error[SGP_ADDR] = ESP_ERR_TIMEOUT; sgp_compensate(&r);
    CHECK(s_humidity_known && s_humidity == 2940);
    tx_error[SGP_ADDR] = ESP_OK; sgp_compensate(&r);
    CHECK(s_humidity == 0 && tx_calls[SGP_ADDR] == 4); return 0;
}
static int test_humidity_25c_50pct_encoding(void)
{
    daikin_readings_t r = {.flags = DAIKIN_SENS_TH, .temp_x10 = 250, .humidity_pct = 50};
    s_sgp = &mock_devices[0][SGP_ADDR]; sgp_compensate(&r);
    fprintf(stderr, "humidity: known=%d encoded=%u frame=%02x %02x %02x %02x %02x input=%u/%d/%u\n",
            s_humidity_known, s_humidity, last_tx[SGP_ADDR][0], last_tx[SGP_ADDR][1],
            last_tx[SGP_ADDR][2], last_tx[SGP_ADDR][3], last_tx[SGP_ADDR][4],
            r.flags, r.temp_x10, r.humidity_pct);
    CHECK(s_humidity == 2940 && last_tx[SGP_ADDR][2] == 0x0b && last_tx[SGP_ADDR][3] == 0x7c);
    CHECK(last_tx[SGP_ADDR][4] == sgp_crc(last_tx[SGP_ADDR] + 2));
    sgp_compensate(&r); CHECK(tx_calls[SGP_ADDR] == 1);
    r.flags = 0; sgp_compensate(&r); CHECK(tx_calls[SGP_ADDR] == 2 && s_humidity == 0); return 0;
}
static int test_humidity_forced_after_reinitialize(void)
{
    daikin_readings_t r = {0}; int count;
    ready_sgp(); rx_error[SGP_ADDR] = ESP_ERR_TIMEOUT;
    daikin_sgp30_sample(&r); daikin_sgp30_sample(&r); daikin_sgp30_sample(&r);
    CHECK(!s_sgp_initialized_us && s_humidity_known);
    now_us = s_sgp_retry_us; rx_error[SGP_ADDR] = ESP_OK;
    daikin_sgp30_sample(&r); CHECK(!s_humidity_known);
    count = tx_calls[SGP_ADDR]; daikin_sgp30_sample(&r);
    CHECK(s_humidity_known && s_humidity == 0 && tx_calls[SGP_ADDR] == count + 2);
    CHECK(r.flags == DAIKIN_SENS_TVOC_WARMUP); return 0;
}
static int test_pm_measuring_03(void)
{
    uint16_t value = 0xaaaa; pm_frame[2] = 3; pm_frame[5] = 0xff;
    CHECK(pm_read(&value) == DAIKIN_SENS_PM_MEASURING && value == 0xaaaa);
    CHECK(last_rx_size[PM_ADDR] == 12 && s_health[HEALTH_PM].error == SENSOR_OK); return 0;
}
static int test_pm_valid_80_big_endian_bytes_5_6(void)
{
    uint16_t value = 0; pm_frame[3] = 0xff; pm_frame[4] = 0xee;
    pm_frame[5] = 0x12; pm_frame[6] = 0x34; pm_frame[7] = 0xcc;
    CHECK(pm_read(&value) == DAIKIN_SENS_PM25 && value == 0x1234);
    CHECK(last_rx_size[PM_ADDR] == 12); return 0;
}
static int test_pm_zero_is_valid(void)
{
    uint16_t value = 99;
    CHECK(pm_read(&value) == DAIKIN_SENS_PM25 && value == 0); return 0;
}
static int test_pm_malformed_header(void)
{
    uint16_t value = 99; pm_frame[0] = 0;
    CHECK(pm_read(&value) == 0 && value == 99);
    CHECK(s_health[HEALTH_PM].error == SENSOR_HEADER && strstr(logs, "PM2105 error=header")); return 0;
}
static int test_pm_transport_truncated_response(void)
{
    uint16_t value = 99;
    /* ESP I2C returns an error, not a byte count, when a full read fails. */
    rx_error[PM_ADDR] = ESP_ERR_INVALID_RESPONSE;
    CHECK(pm_read(&value) == 0 && value == 99);
    CHECK(s_health[HEALTH_PM].error == SENSOR_TRANSPORT && strstr(logs, "PM2105 error=transport")); return 0;
}
static int test_pm_closed_fault_and_unknown_status(void)
{
    const uint8_t status[] = {1, 2, 0x7f};
    const sensor_error_t errors[] = {SENSOR_CLOSED, SENSOR_FAULT, SENSOR_STATUS};
    const char *reasons[] = {"error=closed", "error=sensor fault", "error=unknown status"};
    uint16_t value = 99; int i;
    for (i = 0; i < 3; ++i) {
        reset_state(); pm_frame[2] = status[i];
        CHECK(pm_read(&value) == 0 && value == 99);
        CHECK(s_health[HEALTH_PM].error == errors[i] && strstr(logs, reasons[i]));
        CHECK(s_pm_retry_us == 0);
    }
    return 0;
}
static int test_probe_timeout_is_15ms_not_ticks(void)
{
    CHECK(pdMS_TO_TICKS(15) != 15);
    CHECK(bus_probe(&s_th_bus, HDC_ADDR) == ESP_OK && probe_timeout == 15);
    CHECK(no_gpio()); return 0;
}
static int test_hdc_initially_missing_recovers_bounded(void)
{
    int i; int64_t deadline;
    probe_error[0][HDC_ADDR] = probe_error[1][HDC_ADDR] = ESP_ERR_NOT_FOUND;
    CHECK(!hdc_ensure()); deadline = s_hdc_retry_us;
    CHECK(strstr(logs, "HDC1080 error=initialization"));
    for (i = 0; i < 100; ++i) CHECK(!hdc_ensure());
    CHECK(probe_calls[0][HDC_ADDR] == 1 && probe_calls[1][HDC_ADDR] == 1);
    now_us = deadline - 1; CHECK(!hdc_ensure());
    probe_error[1][HDC_ADDR] = ESP_OK; now_us = deadline;
    CHECK(hdc_ensure() && s_hdc_bus == &s_pm_bus && s_hdc);
    CHECK(add_calls[1][HDC_ADDR] == 1 && no_gpio()); return 0;
}
static int test_hdc_bus_creation_retry(void)
{
    int i;
    s_th_bus.handle = s_pm_bus.handle = NULL;
    create_error[0] = create_error[1] = ESP_ERR_NO_MEM;
    CHECK(!hdc_ensure());
    for (i = 0; i < 100; ++i) CHECK(!hdc_ensure());
    CHECK(bus_create_calls[0] == 1 && bus_create_calls[1] == 1);
    create_error[0] = create_error[1] = ESP_OK; now_us = s_hdc_retry_us;
    CHECK(hdc_ensure() && s_hdc_bus == &s_th_bus);
    CHECK(bus_create_calls[0] == 2 && no_gpio()); return 0;
}
static int test_sgp_bus_creation_retry(void)
{
    daikin_readings_t r = {0}; int i;
    s_th_bus.handle = NULL; create_error[0] = ESP_ERR_NO_MEM;
    daikin_sgp30_sample(&r);
    for (i = 0; i < 100; ++i) daikin_sgp30_sample(&r);
    CHECK(!s_sgp_initialized_us && bus_create_calls[0] == 1);
    now_us = s_sgp_retry_us; create_error[0] = ESP_OK; daikin_sgp30_sample(&r);
    CHECK(s_sgp_initialized_us && bus_create_calls[0] == 2 && no_gpio()); return 0;
}
static int test_uart_install_unavailable_recovers_bounded(void)
{
    int i; int64_t deadline;
    uart_install_error = ESP_ERR_NO_MEM; CHECK(!uart_ensure()); deadline = s_uart_retry_us;
    for (i = 0; i < 100; ++i) CHECK(!uart_ensure());
    CHECK(uart_install_calls == 1 && !uart_config_calls && !uart_delete_calls);
    CHECK(strstr(logs, "CM1106 error=initialization"));
    now_us = deadline - 1; CHECK(!uart_ensure());
    now_us = deadline; uart_install_error = ESP_OK; CHECK(uart_ensure());
    CHECK(uart_install_calls == 2 && uart_config_calls == 1 && uart_pin_calls == 1);
    CHECK(uart_ensure() && uart_install_calls == 2); return 0;
}
static int test_uart_partial_setup_cleanup_and_retry(void)
{
    int mode, i;
    for (mode = 0; mode < 2; ++mode) {
        reset_state();
        if (!mode) uart_config_error = ESP_FAIL; else uart_pin_error = ESP_FAIL;
        CHECK(!uart_ensure() && uart_delete_calls == 1 && !s_uart_ready);
        for (i = 0; i < 50; ++i) CHECK(!uart_ensure());
        CHECK(uart_install_calls == 1 && uart_delete_calls == 1);
        now_us = s_uart_retry_us; uart_config_error = uart_pin_error = ESP_OK;
        CHECK(uart_ensure() && uart_install_calls == 2 && uart_delete_calls == 1);
    }
    return 0;
}
static int test_pm_initial_device_retry(void)
{
    uint16_t value = 99; int i;
    add_error[1][PM_ADDR] = ESP_ERR_NO_MEM;
    CHECK(pm_read(&value) == 0 && !s_pm);
    CHECK(strstr(logs, "PM2105 error=initialization"));
    for (i = 0; i < 100; ++i) CHECK(pm_read(&value) == 0);
    CHECK(add_calls[1][PM_ADDR] == 1 && rx_calls[PM_ADDR] == 0);
    now_us = s_pm_retry_us; add_error[1][PM_ADDR] = ESP_OK;
    CHECK(pm_read(&value) == DAIKIN_SENS_PM25 && s_pm);
    CHECK(add_calls[1][PM_ADDR] == 2 && value == 0); return 0;
}
static int test_pm_initial_bus_retry(void)
{
    uint16_t value = 99; int i;
    s_pm_bus.handle = NULL; create_error[1] = ESP_ERR_NO_MEM;
    CHECK(pm_read(&value) == 0);
    for (i = 0; i < 100; ++i) CHECK(pm_read(&value) == 0);
    CHECK(bus_create_calls[1] == 1 && !rx_calls[PM_ADDR]);
    now_us = s_pm_retry_us; create_error[1] = ESP_OK;
    CHECK(pm_read(&value) == DAIKIN_SENS_PM25 && bus_create_calls[1] == 2); return 0;
}
static int test_pm_absent_on_wire_bounded_retry(void)
{
    uint16_t value = 0; int i;
    /* Adding an ESP-IDF device handle does not prove a sensor is present. */
    int64_t deadline;
    rx_error[PM_ADDR] = ESP_ERR_NOT_FOUND; CHECK(pm_read(&value) == 0);
    deadline = s_pm_retry_us; CHECK(deadline == now_us + RETRY_US);
    for (i = 0; i < 100; ++i) CHECK(pm_read(&value) == 0);
    CHECK(rx_calls[PM_ADDR] == 1 && add_calls[1][PM_ADDR] == 1);
    now_us = deadline - 1; CHECK(pm_read(&value) == 0 && rx_calls[PM_ADDR] == 1);
    now_us = deadline; CHECK(pm_read(&value) == 0 && rx_calls[PM_ADDR] == 2);
    deadline = s_pm_retry_us; CHECK(deadline == now_us + RETRY_US);
    now_us = deadline; rx_error[PM_ADDR] = ESP_OK;
    CHECK(pm_read(&value) == DAIKIN_SENS_PM25 && s_pm_retry_us == 0);
    CHECK(strstr(logs, "PM2105 recovered after 2 failures")); return 0;
}
static int test_pm_healthy_five_second_polling(void)
{
    uint16_t value = 99;
    CHECK(pm_read(&value) == DAIKIN_SENS_PM25 && s_pm_retry_us == 0);
    now_us += 5000000; pm_frame[2] = 3;
    CHECK(pm_read(&value) == DAIKIN_SENS_PM_MEASURING && rx_calls[PM_ADDR] == 2);
    now_us += 5000000; pm_frame[2] = 0x80;
    CHECK(pm_read(&value) == DAIKIN_SENS_PM25 && rx_calls[PM_ADDR] == 3);
    CHECK(s_pm_retry_us == 0 && add_calls[1][PM_ADDR] == 1); return 0;
}
static int test_pm_backoff_other_sensors_continue(void)
{
    daikin_readings_t r; int64_t start;
    ready_hdc(); ready_sgp(); now_us = CM_WARMUP_US; start = now_us;
    hdc_frame[0] = 0x64; hdc_frame[1] = 0xd0; hdc_frame[2] = 0x80;
    rx_error[PM_ADDR] = ESP_ERR_NOT_FOUND;
    r = daikin_sensors_read(); daikin_sgp30_sample(&r);
    CHECK(r.flags == (DAIKIN_SENS_TH | DAIKIN_SENS_CO2 | DAIKIN_SENS_TVOC));
    CHECK(!r.pm25_ug_m3 && r.co2_ppm == 1234 && r.tvoc_ppb == 42);
    now_us = start + 5000000;
    r = daikin_sensors_read(); daikin_sgp30_sample(&r);
    CHECK(r.flags == (DAIKIN_SENS_TH | DAIKIN_SENS_CO2 | DAIKIN_SENS_TVOC));
    CHECK(rx_calls[PM_ADDR] == 1 && rx_calls[HDC_ADDR] == 2 && uart_read_calls == 2);
    CHECK(rx_calls[SGP_ADDR] == 2 && r.temp_x10 == 190 && r.humidity_pct == 72);
    now_us = start + RETRY_US; rx_error[PM_ADDR] = ESP_OK;
    r = daikin_sensors_read(); daikin_sgp30_sample(&r);
    CHECK(r.flags == 0x47 && rx_calls[PM_ADDR] == 2 && s_pm_retry_us == 0);
    now_us = start + RETRY_US + 5000000;
    r = daikin_sensors_read(); CHECK(rx_calls[PM_ADDR] == 3);
    CHECK((r.flags & DAIKIN_SENS_PM25) && r.pm25_ug_m3 == 0); return 0;
}
static int test_pm_bitbang_absent_bounded_retry(void)
{
    uint16_t value = 99; int i, gpio_calls; int64_t deadline;
    s_pm_bus.handle = NULL; s_pm_bus.bitbang = true; stuck_sda = 1;
    CHECK(pm_read(&value) == 0 && value == 99);
    gpio_calls = gpio_config_calls + gpio_set_calls + gpio_get_calls;
    deadline = s_pm_retry_us;
    for (i = 0; i < 100; ++i) CHECK(pm_read(&value) == 0);
    now_us = deadline - 1; CHECK(pm_read(&value) == 0);
    CHECK(gpio_calls == gpio_config_calls + gpio_set_calls + gpio_get_calls);
    stuck_sda = 0; now_us = deadline;
    pm_frame[5] = 1; pm_frame[6] = 2;
    queue_sda(1); queue_sda(0);
    for (i = 0; i < 12; ++i) queue_byte(pm_frame[i]);
    CHECK(pm_read(&value) == DAIKIN_SENS_PM25 && value == 258 && s_pm_retry_us == 0);
    CHECK(bus_create_calls[1] == 0 && gpio_sda_index == gpio_sda_size); return 0;
}
static int test_boot_bitbang_hdc_primary(void)
{
    s_th_bus.handle = s_pm_bus.handle = NULL; s_th_bus.bitbang = true;
    queue_sda(1); queue_sda(0);
    queue_sda(1); queue_sda(1);
    queue_sda(1); queue_sda(0);
    CHECK(daikin_sensors_init());
    CHECK(s_th_bus.bitbang && !s_pm_bus.bitbang && s_hdc_bus == &s_th_bus);
    CHECK(s_hdc_ready && !s_hdc && !s_sgp && s_pm);
    CHECK(bus_create_calls[0] == 0 && bus_create_calls[1] == 1);
    CHECK(gpio_sda_index == gpio_sda_size && uart_install_calls == 1); return 0;
}
static int test_boot_bitbang_hdc_fallback(void)
{
    s_th_bus.handle = s_pm_bus.handle = NULL; s_th_bus.bitbang = true;
    queue_sda(1); queue_sda(1);
    queue_sda(1); queue_sda(0);
    queue_sda(1); queue_sda(1);
    queue_sda(1); queue_sda(0);
    CHECK(daikin_sensors_init());
    CHECK(s_th_bus.bitbang && s_pm_bus.bitbang && s_hdc_bus == &s_pm_bus);
    CHECK(s_hdc_ready && !s_hdc && !s_sgp && !s_pm);
    CHECK(bus_create_calls[0] == 0 && bus_create_calls[1] == 0);
    CHECK(gpio_sda_index == gpio_sda_size && uart_install_calls == 1); return 0;
}
static int test_hardware_bus_ownership(void)
{
    uint8_t command = 0, frame[4]; i2c_master_dev_handle_t device = NULL;
    CHECK(bus_probe(&s_th_bus, HDC_ADDR) == ESP_OK);
    CHECK(bus_device(&s_th_bus, HDC_ADDR, &device) == ESP_OK);
    CHECK(bus_write(&s_th_bus, device, HDC_ADDR, &command, 1) == ESP_OK);
    CHECK(bus_read(&s_th_bus, device, HDC_ADDR, frame, 4) == ESP_OK);
    CHECK(bus_write(&s_th_bus, NULL, HDC_ADDR, &command, 1) == ESP_ERR_INVALID_STATE);
    CHECK(bus_read(&s_th_bus, NULL, HDC_ADDR, frame, 4) == ESP_ERR_INVALID_STATE);
    CHECK(no_gpio() && tx_timeout == 50 && rx_timeout == 50); return 0;
}
static int test_hardware_owned_init_no_bitbang(void)
{
    daikin_sensors_init(); CHECK(no_gpio());
    probe_error[0][HDC_ADDR] = probe_error[1][HDC_ADDR] = ESP_ERR_NOT_FOUND;
    daikin_sensors_init(); CHECK(no_gpio());
    CHECK(!s_th_bus.bitbang && !s_pm_bus.bitbang);
    CHECK(bus_create_calls[0] == 0 && bus_create_calls[1] == 0);
    CHECK(add_calls[0][HDC_ADDR] == 1 && add_calls[0][SGP_ADDR] == 1);
    CHECK(add_calls[1][PM_ADDR] == 1 && uart_install_calls == 1); return 0;
}
static int test_stuck_sda_read_write_bounded(void)
{
    uint8_t data = 0x55; int64_t start = now_us;
    s_th_bus.handle = NULL; s_th_bus.bitbang = true; stuck_sda = 1;
    CHECK(bus_probe(&s_th_bus, HDC_ADDR) == ESP_ERR_INVALID_STATE);
    CHECK(bus_write(&s_th_bus, NULL, HDC_ADDR, &data, 1) == ESP_ERR_INVALID_STATE);
    CHECK(bus_read(&s_th_bus, NULL, HDC_ADDR, &data, 1) == ESP_ERR_INVALID_STATE);
    CHECK(now_us - start < 2000 && gpio_get_calls < 100);
    CHECK(pin_level[19] == 1 && pin_level[21] == 1); return 0;
}
static int test_stuck_scl_timeout_read_write_bounded(void)
{
    uint8_t data = 0x55; int64_t start = now_us;
    s_th_bus.handle = NULL; s_th_bus.bitbang = true; stuck_scl = 1;
    CHECK(bb_high(&s_th_bus) == ESP_ERR_TIMEOUT);
    CHECK(now_us - start == BB_CLOCK_TIMEOUT_US);
    CHECK(bb_write_byte(&s_th_bus, data) == ESP_ERR_TIMEOUT);
    CHECK(bb_read_byte(&s_th_bus, &data, true) == ESP_ERR_TIMEOUT && data == 0x55);
    start = now_us;
    CHECK(bus_write(&s_th_bus, NULL, HDC_ADDR, &data, 1) == ESP_ERR_TIMEOUT);
    CHECK(bus_read(&s_th_bus, NULL, HDC_ADDR, &data, 1) == ESP_ERR_TIMEOUT);
    CHECK(now_us - start < 3000 && gpio_get_calls < 1000); return 0;
}
static int test_bitbang_byte_order_ack_nack(void)
{
    uint8_t data = 0; int i;
    s_th_bus.handle = NULL; s_th_bus.bitbang = true;
    queue_sda(0); CHECK(bb_write_byte(&s_th_bus, 0xa5) == ESP_OK);
    for (i = 0; i < 8; ++i) {
        CHECK(gpio_event_pin[i * 3] == 19);
        CHECK(gpio_event_level[i * 3] == ((0xa5 >> (7 - i)) & 1));
    }
    queue_sda(1); CHECK(bb_write_byte(&s_th_bus, 0) == ESP_ERR_NOT_FOUND);
    gpio_event_count = 0; queue_byte(0x96);
    CHECK(bb_read_byte(&s_th_bus, &data, true) == ESP_OK && data == 0x96);
    CHECK(gpio_event_pin[17] == 19 && gpio_event_level[17] == 0);
    gpio_event_count = 0; queue_byte(0x5a);
    CHECK(bb_read_byte(&s_th_bus, &data, false) == ESP_OK && data == 0x5a);
    CHECK(gpio_event_pin[17] == 19 && gpio_event_level[17] == 1); return 0;
}
static int test_bitbang_full_read_write(void)
{
    uint8_t data = 0xaa;
    s_th_bus.handle = NULL; s_th_bus.bitbang = true;
    queue_sda(1); queue_sda(0); queue_sda(0);
    CHECK(bus_write(&s_th_bus, NULL, HDC_ADDR, &data, 1) == ESP_OK);
    queue_sda(1); queue_sda(0); queue_byte(0x42);
    CHECK(bus_read(&s_th_bus, NULL, HDC_ADDR, &data, 1) == ESP_OK && data == 0x42);
    CHECK(pin_level[19] == 1 && pin_level[21] == 1 && gpio_sda_index == gpio_sda_size); return 0;
}
static int test_hdc_negative_temperature_and_invalid_clearing(void)
{
    daikin_readings_t r; uint16_t raw;
    ready_hdc(); now_us = CM_WARMUP_US;
    raw = 11717; /* About -10.5 C raw: corrected rounding must produce -165. */
    hdc_frame[0] = raw >> 8; hdc_frame[1] = raw & 255;
    hdc_frame[2] = 0x80; hdc_frame[3] = 0;
    add_error[1][PM_ADDR] = ESP_FAIL; uart_install_error = ESP_FAIL;
    r = daikin_sensors_read();
    fprintf(stderr, "readings: flags=%u temp=%d humidity=%u co2=%u pm=%u\n",
            r.flags, r.temp_x10, r.humidity_pct, r.co2_ppm, r.pm25_ug_m3);
    CHECK(r.flags == DAIKIN_SENS_TH && r.temp_x10 == -165 && r.humidity_pct == 81);
    hdc_frame[2] = 0xc0;
    r = daikin_sensors_read();
    CHECK(r.flags == DAIKIN_SENS_TH && r.temp_x10 == -165 && r.humidity_pct == 100);
    hdc_frame[0] = hdc_frame[1] = 0;
    r = daikin_sensors_read();
    CHECK(!(r.flags & DAIKIN_SENS_TH) && r.temp_x10 == 0 && r.humidity_pct == 0);
    CHECK(s_health[HEALTH_TH].error == SENSOR_VALUE && strstr(logs, "HDC1080 error=value"));
    hdc_frame[0] = hdc_frame[1] = 255;
    r = daikin_sensors_read(); CHECK(!(r.flags & DAIKIN_SENS_TH) && r.temp_x10 == 0);
    hdc_frame[0] = 0xd0; hdc_frame[1] = 0; /* Above 85 C. */
    r = daikin_sensors_read(); CHECK(!(r.flags & DAIKIN_SENS_TH) && r.temp_x10 == 0); return 0;
}
static int test_hdc_three_transport_failures_recover(void)
{
    int16_t t = 0; uint8_t h = 0; int count; int64_t deadline;
    ready_hdc(); rx_error[HDC_ADDR] = ESP_ERR_TIMEOUT;
    CHECK(!hdc_read(&t, &h) && s_hdc_ready);
    CHECK(!hdc_read(&t, &h) && s_hdc_ready);
    CHECK(!hdc_read(&t, &h) && !s_hdc_ready);
    CHECK(s_health[HEALTH_TH].streak == 3 && strstr(logs, "HDC1080 error=transport"));
    deadline = s_hdc_retry_us; count = tx_calls[HDC_ADDR];
    now_us = deadline - 1; CHECK(!hdc_read(&t, &h) && tx_calls[HDC_ADDR] == count);
    now_us = deadline; rx_error[HDC_ADDR] = ESP_OK;
    hdc_frame[0] = 0x64; hdc_frame[1] = 0xd0; hdc_frame[2] = 0x80;
    CHECK(hdc_read(&t, &h) && s_hdc_ready && t == 190 && h == 72);
    CHECK(strstr(logs, "HDC1080 recovered after 3 failures")); return 0;
}
static int test_cm_rejection_reasons_and_clearing(void)
{
    daikin_readings_t r; int mode;
    for (mode = 0; mode < 6; ++mode) {
        reset_state(); ready_hdc(); now_us = CM_WARMUP_US;
        hdc_frame[0] = 0x64; hdc_frame[1] = 0xd0;
        add_error[1][PM_ADDR] = ESP_FAIL;
        if (mode == 0) uart_count = 7;
        if (mode == 1) uart_frame[1] = 4;
        if (mode == 2) uart_frame[7] ^= 1;
        if (mode == 3) uart_write_count = 3;
        if (mode == 4) uart_count = 0;
        if (mode == 5) uart_count = -1;
        r = daikin_sensors_read();
        fprintf(stderr, "cm rejected mode=%d flags=%u co2=%u temp=%d humidity=%u\n",
                mode, r.flags, r.co2_ppm, r.temp_x10, r.humidity_pct);
        CHECK(!(r.flags & (DAIKIN_SENS_CO2 | DAIKIN_SENS_CO2_WARMUP)) && r.co2_ppm == 0);
        CHECK(strstr(logs, mode == 0 ? "CM1106 error=short frame" : mode == 1 ? "CM1106 error=header" :
                            mode == 2 ? "CM1106 error=checksum" : mode == 4 ? "CM1106 error=timeout" :
                            "CM1106 error=transport"));
    }
    return 0;
}
static int test_cm_warmup_boundary(void)
{
    daikin_readings_t r; add_error[1][PM_ADDR] = ESP_FAIL;
    probe_error[0][HDC_ADDR] = probe_error[1][HDC_ADDR] = ESP_ERR_NOT_FOUND;
    now_us = CM_WARMUP_US - 1; r = daikin_sensors_read();
    CHECK(r.flags == DAIKIN_SENS_CO2_WARMUP && r.co2_ppm == 1234);
    now_us = CM_WARMUP_US; r = daikin_sensors_read();
    CHECK(r.flags == DAIKIN_SENS_CO2 && r.co2_ppm == 1234); return 0;
}
static int test_initial_boot_all_missing_then_recover(void)
{
    daikin_readings_t r = {0}; int i, gpio_before;
    s_th_bus.handle = s_pm_bus.handle = NULL; s_th_bus.bitbang = true;
    stuck_sda = 1; create_error[0] = create_error[1] = ESP_ERR_NO_MEM;
    uart_install_error = ESP_ERR_NO_MEM;
    CHECK(!daikin_sensors_init());
    CHECK(!s_th_bus.bitbang && !s_pm_bus.bitbang);
    gpio_before = gpio_config_calls + gpio_set_calls + gpio_get_calls;
    for (i = 0; i < 100; ++i) {
        r = daikin_sensors_read(); daikin_sgp30_sample(&r);
        CHECK(!(r.flags & (DAIKIN_SENS_TH | DAIKIN_SENS_PM25 | DAIKIN_SENS_CO2 | DAIKIN_SENS_TVOC)));
        CHECK(!r.temp_x10 && !r.humidity_pct && !r.pm25_ug_m3 && !r.co2_ppm && !r.tvoc_ppb);
    }
    CHECK(bus_create_calls[0] == 1 && bus_create_calls[1] == 1 && uart_install_calls == 1);
    CHECK(gpio_before == gpio_config_calls + gpio_set_calls + gpio_get_calls);
    now_us += RETRY_US; create_error[0] = create_error[1] = ESP_OK; uart_install_error = ESP_OK;
    stuck_sda = 0; hdc_frame[0] = 0x64; hdc_frame[1] = 0xd0; hdc_frame[2] = 0x80;
    pm_frame[5] = 0x01; pm_frame[6] = 0x23;
    r = daikin_sensors_read(); daikin_sgp30_sample(&r);
    CHECK((r.flags & (DAIKIN_SENS_TH | DAIKIN_SENS_PM25 | DAIKIN_SENS_TVOC_WARMUP)) ==
          (DAIKIN_SENS_TH | DAIKIN_SENS_PM25 | DAIKIN_SENS_TVOC_WARMUP));
    CHECK(r.temp_x10 == 190 && r.humidity_pct == 72 && r.pm25_ug_m3 == 0x123 && r.co2_ppm == 1234);
    CHECK(s_sgp_initialized_us && s_uart_ready && s_hdc_ready);
    CHECK(gpio_before == gpio_config_calls + gpio_set_calls + gpio_get_calls); return 0;
}
static int test_sgp_three_crc_failures_reinitialize(void)
{
    daikin_readings_t r = {0}; ready_sgp(); sgp_result[5] ^= 1;
    daikin_sgp30_sample(&r); daikin_sgp30_sample(&r); daikin_sgp30_sample(&r);
    CHECK(!s_sgp_initialized_us && s_health[HEALTH_TVOC].streak == 3);
    CHECK(s_health[HEALTH_TVOC].error == SENSOR_CHECKSUM && !r.tvoc_ppb);
    now_us = s_sgp_retry_us; sgp_result[5] ^= 1; daikin_sgp30_sample(&r);
    CHECK(s_sgp_initialized_us && r.flags == DAIKIN_SENS_TVOC_WARMUP);
    CHECK(strstr(logs, "SGP30 recovered after 3 failures")); return 0;
}
static int test_health_reason_rate_limit_and_recovery(void)
{
    int i;
    health_update(HEALTH_PM, SENSOR_HEADER, 0);
    CHECK(warning_logs == 1 && strstr(logs, "PM2105 error=header detail=0 streak=1 total=1"));
    for (i = 0; i < 20; ++i) health_update(HEALTH_PM, SENSOR_HEADER, 0);
    CHECK(warning_logs == 1 && s_health[HEALTH_PM].failures == 21 && s_health[HEALTH_PM].streak == 21);
    now_us += HEALTH_LOG_US; health_update(HEALTH_PM, SENSOR_STATUS, 127);
    CHECK(warning_logs == 2 && strstr(logs, "error=unknown status detail=127"));
    health_update(HEALTH_PM, SENSOR_OK, 0);
    CHECK(info_logs == 1 && strstr(logs, "PM2105 recovered after 22 failures"));
    CHECK(s_health[HEALTH_PM].streak == 0 && s_health[HEALTH_PM].failures == 22);
    health_update(HEALTH_PM, SENSOR_OK, 0); CHECK(info_logs == 1);
    health_update(HEALTH_PM, SENSOR_TRANSPORT, ESP_ERR_TIMEOUT); CHECK(warning_logs == 3);
    health_log(); CHECK(strstr(logs, "failures th=0 co2=0 pm=23 tvoc=0 compensation=0")); return 0;
}

static int test_magnus_humidity_multi_temperature(void)
{
    const uint16_t raws[] = {16384, 20000, 25808, 30000, 35000, 40000};
    const int16_t temps[] = {-48, 44, 190, 295, 421, 547};
    const uint8_t hums[] = {78, 75, 72, 70, 68, 66};
    daikin_readings_t r; int i;
    ready_hdc(); now_us = CM_WARMUP_US; s_last_hour_us = now_us;
    add_error[1][PM_ADDR] = ESP_FAIL; uart_install_error = ESP_FAIL;
    for (i = 0; i < 6; ++i) {
        hdc_frame[0] = raws[i] >> 8; hdc_frame[1] = raws[i] & 255;
        hdc_frame[2] = 0x80; hdc_frame[3] = 0;
        r = daikin_sensors_read();
        CHECK((r.flags & DAIKIN_SENS_TH) && r.temp_x10 == temps[i] && r.humidity_pct == hums[i]);
    }
    CHECK(daikin_sensors_set_temp_offset(0));
    hdc_frame[0] = 25808 >> 8; hdc_frame[1] = 25808 & 255;
    r = daikin_sensors_read();
    CHECK(r.temp_x10 == 250 && r.humidity_pct == 50);
    return 0;
}
static int test_cm1106_calibrate_success(void)
{
    now_us = CM_WARMUP_US;
    CHECK(daikin_cm1106_calibrate() == DAIKIN_CAL_OK);
    CHECK(uart_write_size == 6);
    CHECK(uart_request[0] == 0x11 && uart_request[1] == 0x03 && uart_request[2] == 0x03);
    CHECK(uart_request[3] == 0x01 && uart_request[4] == 0xa4 && uart_request[5] == 0x44);
    CHECK(uart_request[5] == cm_crc(uart_request, 5) && uart_flush_calls == 1);
    CHECK(strstr(logs, "CO2 calibrated to 420 ppm"));
    return 0;
}
static int test_cm1106_calibrate_warmup_rejected(void)
{
    now_us = CM_WARMUP_US - 1;
    CHECK(daikin_cm1106_calibrate() == DAIKIN_CAL_WARMUP);
    CHECK(uart_write_calls == 0 && uart_read_calls == 0);
    CHECK(strstr(logs, "CO2 calibration rejected: warmup"));
    return 0;
}
static int test_cm1106_calibrate_response_failures(void)
{
    const daikin_cal_result_t expect[] = {
        DAIKIN_CAL_TRANSPORT, DAIKIN_CAL_TRANSPORT, DAIKIN_CAL_RESPONSE,
        DAIKIN_CAL_RESPONSE, DAIKIN_CAL_TRANSPORT };
    int mode;
    for (mode = 0; mode < 5; ++mode) {
        reset_state(); now_us = CM_WARMUP_US;
        if (mode == 0) uart_cal_count = 3;
        if (mode == 1) uart_cal_count = 0;
        if (mode == 2) uart_cal_frame[3] ^= 1;
        if (mode == 3) uart_cal_frame[0] = 0x17;
        if (mode == 4) uart_write_count = 3;
        CHECK(daikin_cm1106_calibrate() == expect[mode]);
        CHECK(strstr(logs, "CO2 calibration failed"));
    }
    return 0;
}
static int test_co2_auto_cal_trigger(void)
{
    daikin_readings_t r;
    uart_frame[3] = 0x01; uart_frame[4] = 0xa4; uart_frame[7] = cm_crc(uart_frame, 7);
    now_us = CO2_AUTO_SKIP_US; s_last_hour_us = now_us;
    r = daikin_sensors_read();
    CHECK(r.co2_ppm == 420 && (r.flags & DAIKIN_SENS_CO2));
    CHECK(s_co2_streak_start_us != 0 && s_last_auto_cal_us == 0 && uart_write_size == 4);
    now_us += CO2_AUTO_WINDOW_US;
    r = daikin_sensors_read();
    CHECK(s_last_auto_cal_us == now_us && uart_write_size == 6);
    CHECK(strstr(logs, "CO2 auto calibration triggered: 420 ppm"));
    CHECK(strstr(logs, "CO2 calibrated to 420 ppm"));
    CHECK(strstr(logs, "CO2 auto calibration result=0"));
    return 0;
}
static int test_co2_auto_cal_reset_on_out_of_range(void)
{
    uart_frame[3] = 0x01; uart_frame[4] = 0xa4; uart_frame[7] = cm_crc(uart_frame, 7);
    now_us = CO2_AUTO_SKIP_US; s_last_hour_us = now_us;
    (void)daikin_sensors_read(); CHECK(s_co2_streak_start_us != 0);
    now_us += 1000000000; /* +1000 s, still inside the 30 min window */
    uart_frame[3] = 0x01; uart_frame[4] = 0xf4; uart_frame[7] = cm_crc(uart_frame, 7); /* 500 ppm */
    (void)daikin_sensors_read();
    CHECK(s_co2_streak_start_us == 0);
    uart_frame[3] = 0x01; uart_frame[4] = 0xa4; uart_frame[7] = cm_crc(uart_frame, 7);
    now_us += CO2_AUTO_WINDOW_US;
    (void)daikin_sensors_read();
    CHECK(s_last_auto_cal_us == 0 && s_co2_streak_start_us != 0);
    return 0;
}
static int test_co2_auto_cal_rate_limit(void)
{
    int64_t first_cal;
    uart_frame[3] = 0x01; uart_frame[4] = 0xa4; uart_frame[7] = cm_crc(uart_frame, 7);
    now_us = CO2_AUTO_SKIP_US; s_last_hour_us = now_us;
    (void)daikin_sensors_read(); CHECK(s_co2_streak_start_us != 0);
    now_us += CO2_AUTO_WINDOW_US; (void)daikin_sensors_read();
    first_cal = s_last_auto_cal_us; CHECK(first_cal != 0);
    now_us += CO2_AUTO_WINDOW_US; (void)daikin_sensors_read(); /* restart streak */
    now_us += CO2_AUTO_WINDOW_US; (void)daikin_sensors_read(); /* window met, rate-limited */
    CHECK(s_last_auto_cal_us == first_cal && s_co2_streak_start_us != 0);
    now_us = first_cal + CO2_AUTO_LIMIT_US; (void)daikin_sensors_read();
    CHECK(s_last_auto_cal_us == now_us && s_last_auto_cal_us != first_cal);
    CHECK(strstr(logs, "CO2 auto calibration triggered"));
    return 0;
}
static int test_baseline_save_after_12h(void)
{
    ready_sgp(); s_nvs_ready = true; s_nvs = 1;
    s_uptime_hours = 11; s_last_hour_us = now_us;
    now_us += HOUR_US;
    (void)daikin_sensors_read();
    CHECK(s_uptime_hours == 12 && s_base_valid);
    CHECK(s_base_co2 == 0x1234 && s_base_tvoc == 0x5678);
    CHECK(nvs_has("run_hours") && nvs_value("run_hours") == 12);
    CHECK(nvs_has("base_co2") && nvs_value("base_co2") == 0x1234);
    CHECK(nvs_has("base_tvoc") && nvs_value("base_tvoc") == 0x5678);
    CHECK(nvs_has("base_valid") && nvs_value("base_valid") == 1);
    CHECK(strstr(logs, "SGP30 baseline saved: co2=4660 tvoc=22136 hours=12"));
    return 0;
}
static int test_baseline_not_saved_before_12h(void)
{
    int rx_before;
    ready_sgp(); s_nvs_ready = true; s_nvs = 1;
    s_uptime_hours = 5; s_last_hour_us = now_us;
    now_us += HOUR_US; rx_before = rx_calls[SGP_ADDR];
    (void)daikin_sensors_read();
    CHECK(s_uptime_hours == 6 && !s_base_valid);
    CHECK(nvs_has("run_hours") && nvs_value("run_hours") == 6 && !nvs_has("base_valid"));
    CHECK(rx_calls[SGP_ADDR] == rx_before);
    return 0;
}
static int test_baseline_restore_on_boot(void)
{
    daikin_readings_t r = {0};
    nvs_put("base_valid", 1); nvs_put("base_co2", 0x1234); nvs_put("base_tvoc", 0x5678);
    nvs_put("temp_off", 30); nvs_put("run_hours", 20);
    CHECK(daikin_sensors_init());
    CHECK(s_nvs_ready && s_base_valid && s_temp_offset_x10 == 30 && s_uptime_hours == 20);
    CHECK(daikin_sensors_get_temp_offset() == 30 && !s_base_restored);
    daikin_sgp30_sample(&r);
    CHECK(s_base_restored && last_tx_size[SGP_ADDR] == 8);
    CHECK(last_tx[SGP_ADDR][0] == 0x20 && last_tx[SGP_ADDR][1] == 0x1e);
    CHECK(last_tx[SGP_ADDR][2] == 0x12 && last_tx[SGP_ADDR][3] == 0x34);
    CHECK(last_tx[SGP_ADDR][4] == sgp_crc(last_tx[SGP_ADDR] + 2));
    CHECK(last_tx[SGP_ADDR][5] == 0x56 && last_tx[SGP_ADDR][6] == 0x78);
    CHECK(last_tx[SGP_ADDR][7] == sgp_crc(last_tx[SGP_ADDR] + 5));
    CHECK(strstr(logs, "SGP30 baseline restored: co2=4660 tvoc=22136"));
    CHECK(strstr(logs, "temp offset loaded: 3.0 C"));
    return 0;
}
static int test_temp_offset_set_persist_and_invalid(void)
{
    s_nvs_ready = true; s_nvs = 1;
    CHECK(daikin_sensors_set_temp_offset(75));
    CHECK(daikin_sensors_get_temp_offset() == 75 && nvs_value("temp_off") == 75);
    CHECK(daikin_sensors_set_temp_offset(0));
    CHECK(daikin_sensors_get_temp_offset() == 0 && nvs_value("temp_off") == 0);
    CHECK(daikin_sensors_set_temp_offset(100));
    CHECK(nvs_value("temp_off") == 100);
    CHECK(!daikin_sensors_set_temp_offset(101) && !daikin_sensors_set_temp_offset(-1));
    CHECK(daikin_sensors_get_temp_offset() == 100 && nvs_commit_calls == 3);
    CHECK(strstr(logs, "temp offset set: 7.5 C"));
    return 0;
}
static int test_temp_offset_load_validation(void)
{
    nvs_put("temp_off", 100);
    CHECK(daikin_sensors_init());
    CHECK(s_temp_offset_x10 == 100);
    reset_state();
    nvs_put("temp_off", 101);
    CHECK(daikin_sensors_init());
    CHECK(s_temp_offset_x10 == TEMP_OFFSET_DEFAULT_X10);
    return 0;
}
static int test_nvs_failure_graceful(void)
{
    nvs_flash_init_error = ESP_FAIL;
    CHECK(daikin_sensors_init());
    CHECK(!s_nvs_ready && nvs_open_calls == 0);
    CHECK(strstr(logs, "NVS init failed") && strstr(logs, "factory NVS untouched"));
    CHECK(daikin_sensors_set_temp_offset(50));
    CHECK(daikin_sensors_get_temp_offset() == 50 && nvs_set_calls == 0);
    reset_state();
    nvs_open_error = ESP_FAIL;
    CHECK(daikin_sensors_init());
    CHECK(!s_nvs_ready && nvs_flash_init_calls == 1);
    CHECK(strstr(logs, "NVS open daikin_cal failed"));
    return 0;
}

struct test_case { const char *name; int (*run)(void); };
#define CASE(name) {#name, test_##name}
static const struct test_case cases[] = {
    CASE(compiler_c99_math), CASE(sgp_crc_vector), CASE(cm_checksum_and_valid_frame),
    CASE(sgp_first_word_crc_failure), CASE(sgp_second_word_crc_failure),
    CASE(sgp_tvoc_second_word), CASE(sgp_zero_is_valid), CASE(sgp_warmup_exact_15_seconds),
    CASE(sgp_three_failures_reinitialize), CASE(sgp_initial_probe_recovers_bounded),
    CASE(sgp_feature_crc_rejected), CASE(sgp_feature_invalid_rejected),
    CASE(humidity_unknown_zero_forced), CASE(humidity_failure_does_not_cache),
    CASE(humidity_25c_50pct_encoding), CASE(humidity_forced_after_reinitialize),
    CASE(pm_measuring_03), CASE(pm_valid_80_big_endian_bytes_5_6), CASE(pm_zero_is_valid),
    CASE(pm_malformed_header), CASE(pm_transport_truncated_response), CASE(pm_closed_fault_and_unknown_status),
    CASE(probe_timeout_is_15ms_not_ticks), CASE(hdc_initially_missing_recovers_bounded),
    CASE(hdc_bus_creation_retry), CASE(sgp_bus_creation_retry),
    CASE(uart_install_unavailable_recovers_bounded), CASE(uart_partial_setup_cleanup_and_retry),
    CASE(pm_initial_device_retry), CASE(pm_initial_bus_retry), CASE(pm_absent_on_wire_bounded_retry),
    CASE(pm_healthy_five_second_polling), CASE(pm_backoff_other_sensors_continue),
    CASE(pm_bitbang_absent_bounded_retry), CASE(boot_bitbang_hdc_primary), CASE(boot_bitbang_hdc_fallback),
    CASE(hardware_bus_ownership), CASE(hardware_owned_init_no_bitbang),
    CASE(stuck_sda_read_write_bounded), CASE(stuck_scl_timeout_read_write_bounded),
    CASE(bitbang_byte_order_ack_nack), CASE(bitbang_full_read_write),
    CASE(hdc_negative_temperature_and_invalid_clearing), CASE(hdc_three_transport_failures_recover),
    CASE(cm_rejection_reasons_and_clearing), CASE(cm_warmup_boundary),
    CASE(initial_boot_all_missing_then_recover), CASE(sgp_three_crc_failures_reinitialize),
    CASE(health_reason_rate_limit_and_recovery),
    CASE(magnus_humidity_multi_temperature), CASE(cm1106_calibrate_success),
    CASE(cm1106_calibrate_warmup_rejected), CASE(cm1106_calibrate_response_failures),
    CASE(co2_auto_cal_trigger), CASE(co2_auto_cal_reset_on_out_of_range),
    CASE(co2_auto_cal_rate_limit), CASE(baseline_save_after_12h),
    CASE(baseline_not_saved_before_12h), CASE(baseline_restore_on_boot),
    CASE(temp_offset_set_persist_and_invalid), CASE(temp_offset_load_validation),
    CASE(nvs_failure_graceful),
};
int main(int argc, char **argv)
{
    size_t i; int result;
    if (argc == 2 && !strcmp(argv[1], "--list")) {
        for (i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i) puts(cases[i].name);
        return 0;
    }
    if (argc != 2) return 2;
    for (i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i) if (!strcmp(argv[1], cases[i].name)) {
        reset_state(); result = cases[i].run();
        if (result) fprintf(stderr, "Captured firmware logs:\n%s", logs);
        else printf("PASS %s\n", cases[i].name);
        return result;
    }
    fprintf(stderr, "Unknown test: %s\n", argv[1]); return 2;
}
'''

HEADERS = (
    "esp_err.h", "driver/gpio.h", "driver/i2c_master.h", "driver/uart.h",
    "esp_log.h", "esp_rom_sys.h", "esp_timer.h", "freertos/FreeRTOS.h", "freertos/task.h",
    "nvs.h", "nvs_flash.h",
)


class SensorRegression(unittest.TestCase):
    executable = None


def make_test(case):
    def test(self):
        # Fresh process resets function-local statics too. A hung peripheral is a failure.
        result = subprocess.run([str(self.executable), case], capture_output=True,
                                text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("PASS " + case, result.stdout)
    return test


def main():
    firmware = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=firmware / "main" / "sensors.c")
    parser.add_argument("--compiler", type=Path,
                        default=firmware.parent / "host-test-tools" / "tcc" / "i386-win32-tcc.exe")
    parser.add_argument("--case", action="append", help="Run only named C cases (repeatable)")
    args = parser.parse_args()
    source = args.source.resolve(strict=True)
    compiler = args.compiler.resolve()
    if not compiler.is_file():
        located = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
        if not located:
            parser.error("No host compiler. Supply --compiler or install isolated TinyCC at " + str(compiler))
        compiler = Path(located).resolve()
    source_hash = hashlib.sha256(source.read_bytes()).hexdigest()
    print("Production source:", source, flush=True)
    print("Source SHA256:", source_hash, flush=True)
    print("Compiler:", compiler, flush=True)
    with tempfile.TemporaryDirectory(prefix="daikin-sensors-host-") as temporary:
        folder = Path(temporary)
        (folder / "host_sdk.h").write_text(SDK, encoding="utf-8")
        for header in HEADERS:
            path = folder / header
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('#include "host_sdk.h"\n', encoding="utf-8")
        harness = folder / "sensors_host.c"
        harness.write_text(HARNESS.replace("SENSORS_SOURCE", source.as_posix()), encoding="utf-8")
        executable = folder / ("sensors_host.exe" if os.name == "nt" else "sensors_host")
        command = [str(compiler), "-std=c99", "-Wall", "-Werror", "-I" + str(folder),
                   str(harness), "-o", str(executable)]
        if os.name == "nt" and "tcc" in compiler.name.lower():
            # TinyCC's old msvcrt import list lacks C99 float math.
            math_imports = folder / "ucrtbase.def"
            exports = "fminf\n" if "i386" in compiler.name.lower() else "expf\nfminf\n"
            math_imports.write_text("LIBRARY ucrtbase.dll\nEXPORTS\n" + exports, encoding="ascii")
            command.append(str(math_imports))
        elif "tcc" not in compiler.name.lower():
            command.append("-lm")
        print("Compile:", subprocess.list2cmdline(command), flush=True)
        compiled = subprocess.run(command, capture_output=True, text=True, timeout=30)
        if compiled.returncode:
            print(compiled.stdout + compiled.stderr, file=sys.stderr)
            return 2
        if compiled.stdout or compiled.stderr:
            print(compiled.stdout + compiled.stderr, flush=True)
        listing = subprocess.run([str(executable), "--list"], capture_output=True,
                                 text=True, check=True, timeout=5)
        cases = listing.stdout.splitlines()
        if args.case:
            missing = set(args.case) - set(cases)
            if missing:
                parser.error("Unknown cases: " + ", ".join(sorted(missing)))
            cases = args.case
        SensorRegression.executable = executable
        for case in cases:
            setattr(SensorRegression, "test_" + case, make_test(case))
        suite = unittest.defaultTestLoader.loadTestsFromTestCase(SensorRegression)
        result = unittest.TextTestRunner(verbosity=2).run(suite)
        if hashlib.sha256(source.read_bytes()).hexdigest() != source_hash:
            print("ERROR: production source changed during the run; rerun against the latest file.", file=sys.stderr)
            return 2
        return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
