"""Compile live application C with deterministic mocks, not real BLE/RTOS hardware."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest


REPO = Path(__file__).resolve().parent.parent
APP_MAIN = REPO / "main" / "app_main.c"
CC_OVERRIDE: str | None = None


MOCK_HEADER = r'''
#ifndef BLE_HOST_MOCKS_H
#define BLE_HOST_MOCKS_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <setjmp.h>
#include "sensors.h"

/* Deliberately minimal, explicit SDK substitutes, not a NimBLE emulator. */
typedef int esp_err_t;
#define ESP_OK 0
#define MALLOC_CAP_8BIT 1
#define BLE_HS_CONN_HANDLE_NONE UINT16_MAX
#define BLE_HS_FOREVER INT32_MAX
#define BLE_NPL_OK 0
#define BLE_HS_EAGAIN 1
#define BLE_HS_EALREADY 2
#define BLE_HS_EINVAL 3
#define BLE_HS_ENOMEM 4
#define BLE_HS_ENOMEM_EVT 5
#define BLE_HS_EBUSY 6
#define BLE_HS_EOS 7
#define BLE_HS_ECONTROLLER 8
#define BLE_HS_ETIMEOUT 9
#define BLE_HS_ETIMEOUT_HCI 10
#define BLE_HS_ENOADDR 11
#define BLE_HS_EPREEMPTED 12
#define BLE_HS_HCI_ERR(x) (0x100 + (x))
#define BLE_ERR_MEM_CAPACITY 0x07
#define BLE_ERR_CMD_DISALLOWED 0x0c
#define BLE_ERR_CTLR_BUSY 0x3a
#define BLE_ERR_REM_USER_CONN_TERM 0x13
#define BLE_ATT_ERR_WRITE_NOT_PERMITTED 3
#define BLE_ATT_ERR_INSUFFICIENT_RES 17
#define BLE_ATT_ERR_READ_NOT_PERMITTED 2
#define BLE_ATT_ERR_REQ_NOT_SUPPORTED 6
#define BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN 13
#define BLE_ATT_ERR_UNLIKELY 14
#define BLE_GATT_ACCESS_OP_READ_CHR 1
#define BLE_GATT_ACCESS_OP_WRITE_CHR 2
#define BLE_GATT_CHR_F_READ 1
#define BLE_GATT_CHR_F_NOTIFY 2
#define BLE_GATT_CHR_F_WRITE 4
#define BLE_GATT_SVC_TYPE_PRIMARY 1
#define BLE_HS_ADV_F_DISC_GEN 2
#define BLE_HS_ADV_F_BREDR_UNSUP 4
#define BLE_GAP_CONN_MODE_UND 1
#define BLE_GAP_DISC_MODE_GEN 2
#define BLE_GAP_EVENT_CONNECT 1
#define BLE_GAP_EVENT_DISCONNECT 2
#define BLE_GAP_EVENT_ADV_COMPLETE 3
#define BLE_GAP_EVENT_SUBSCRIBE 4
#define BLE_GAP_EVENT_NOTIFY_TX 5

typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
static void mock_enter(portMUX_TYPE *lock);
static void mock_exit(portMUX_TYPE *lock);
#define portENTER_CRITICAL(lock) mock_enter(lock)
#define portEXIT_CRITICAL(lock) mock_exit(lock)
static void mock_log(const char *tag, const char *fmt, ...);
#define ESP_LOGI(tag, ...) mock_log(tag, __VA_ARGS__)
#define ESP_LOGW(tag, ...) mock_log(tag, __VA_ARGS__)
#define ESP_LOGE(tag, ...) mock_log(tag, __VA_ARGS__)
static void mock_error_check(int rc);
#define ESP_ERROR_CHECK(expr) mock_error_check(expr)

/* FreeRTOS worker primitives, mocked to run the OTA worker synchronously:
 * xSemaphoreTake drives one queued work item when the host task blocks on it. */
#define configMAX_PRIORITIES 25
typedef void *QueueHandle_t;
typedef void *SemaphoreHandle_t;
typedef void *TaskHandle_t;
typedef int BaseType_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define portMAX_DELAY 0xFFFFFFFFu
static QueueHandle_t xQueueCreate(unsigned int length, unsigned int item_size);
static BaseType_t xQueueSend(QueueHandle_t queue, const void *item, uint32_t ticks);
static BaseType_t xQueueReceive(QueueHandle_t queue, void *out, uint32_t ticks);
static SemaphoreHandle_t xSemaphoreCreateBinary(void);
static BaseType_t xSemaphoreGive(SemaphoreHandle_t sem);
static BaseType_t xSemaphoreTake(SemaphoreHandle_t sem, uint32_t ticks);
static BaseType_t xTaskCreate(void (*fn)(void *), const char *name, uint32_t stack,
                              void *arg, uint32_t priority, TaskHandle_t *out);

typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
static TickType_t xTaskGetTickCount(void);
static void xTaskDelayUntil(TickType_t *last_wake, TickType_t period);
static unsigned int uxTaskGetStackHighWaterMark(void *task);
static int64_t esp_timer_get_time(void);
typedef struct mock_timer *esp_timer_handle_t;
typedef struct {
    void (*callback)(void *);
    void *arg;
    const char *name;
    bool skip_unhandled_events;
} esp_timer_create_args_t;
static esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer);
static esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t period);
static esp_err_t esp_timer_delete(esp_timer_handle_t timer);
static size_t heap_caps_get_free_size(unsigned int caps);
static size_t heap_caps_get_minimum_free_size(unsigned int caps);
static esp_err_t esp_task_wdt_add(void *task);
static esp_err_t esp_task_wdt_reset(void);
typedef struct { const char *label; uint32_t address; uint32_t size; } esp_partition_t;
static const esp_partition_t *esp_ota_get_running_partition(void);
typedef uint32_t esp_ota_handle_t;
#define OTA_SIZE_UNKNOWN 0xFFFFFFFFu
#define OTA_WITH_SEQUENTIAL_WRITES 0xFFFFFFFEu
#define ESP_ERR_NVS_NOT_FOUND 0x1102
#define NVS_READWRITE 1
typedef uint32_t nvs_handle_t;
static const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *from);
static int esp_ota_begin(const esp_partition_t *part, uint32_t size, esp_ota_handle_t *handle);
static int esp_ota_write(esp_ota_handle_t handle, const void *data, uint32_t len);
static int esp_ota_end(esp_ota_handle_t handle);
static int esp_ota_abort(esp_ota_handle_t handle);
static int esp_ota_set_boot_partition(const esp_partition_t *part);
static void esp_restart(void);
static int nvs_flash_init(void);
static int nvs_open(const char *ns, unsigned int mode, nvs_handle_t *handle);
static int nvs_get_u8(nvs_handle_t handle, const char *key, uint8_t *out);
static int nvs_set_u8(nvs_handle_t handle, const char *key, uint8_t value);
static int nvs_commit(nvs_handle_t handle);
typedef int psa_status_t;
typedef uint32_t psa_algorithm_t;
#define PSA_SUCCESS 0
#define PSA_ALG_SHA_256 ((psa_algorithm_t)0x02000002)
typedef struct {
    uint32_t state[8];
    uint64_t total;
    uint8_t block[64];
    unsigned int used;
    int active;
} psa_hash_operation_t;
static psa_status_t psa_hash_setup(psa_hash_operation_t *op, psa_algorithm_t alg);
static psa_status_t psa_hash_update(psa_hash_operation_t *op, const uint8_t *data, size_t len);
static psa_status_t psa_hash_finish(psa_hash_operation_t *op, uint8_t *hash, size_t size, size_t *len);
static psa_status_t psa_hash_abort(psa_hash_operation_t *op);

enum { GPIO_NUM_4 = 4, GPIO_NUM_25 = 25, GPIO_NUM_32 = 32, GPIO_NUM_33 = 33 };
#define GPIO_MODE_OUTPUT 2
typedef struct { uint64_t pin_bit_mask; int mode; } gpio_config_t;
static esp_err_t gpio_config(const gpio_config_t *config);
static esp_err_t gpio_set_level(int pin, uint32_t level);

typedef struct { uint8_t type; } ble_uuid_t;
typedef struct { ble_uuid_t u; uint8_t value[16]; } ble_uuid128_t;
#define BLE_UUID128_INIT(...) { .u = { 128 }, .value = { __VA_ARGS__ } }
struct os_mbuf { uint8_t data[512]; unsigned int len; };
#define OS_MBUF_PKTLEN(om) ((om)->len)
struct ble_gatt_access_ctxt { uint8_t op; struct os_mbuf *om; };
struct ble_gatt_chr_def {
    const ble_uuid_t *uuid;
    int (*access_cb)(uint16_t, uint16_t, struct ble_gatt_access_ctxt *, void *);
    unsigned int flags;
    uint16_t *val_handle;
};
struct ble_gatt_svc_def {
    int type;
    const ble_uuid_t *uuid;
    const struct ble_gatt_chr_def *characteristics;
};
struct ble_hs_adv_fields {
    uint8_t flags;
    const ble_uuid128_t *uuids128;
    uint8_t num_uuids128, uuids128_is_complete;
    const uint8_t *name;
    uint8_t name_len, name_is_complete;
};
struct ble_gap_adv_params { uint8_t conn_mode, disc_mode; };
struct ble_gap_event {
    int type;
    union {
        struct { int status; uint16_t conn_handle; } connect;
        struct { struct { uint16_t conn_handle; } conn; int reason; } disconnect;
        struct {
            uint16_t conn_handle, attr_handle;
            uint8_t cur_notify, reason;
        } subscribe;
        struct {
            uint16_t conn_handle, attr_handle;
            int status;
            bool indication;
        } notify_tx;
    };
};
struct mock_hs_cfg {
    void (*reset_cb)(int);
    void (*sync_cb)(void);
    int sm_bonding;
};
static struct mock_hs_cfg ble_hs_cfg;
static int os_mbuf_append(struct os_mbuf *om, const void *data, uint16_t len);
static int os_mbuf_copydata(const struct os_mbuf *om, int off, int len, void *dst);
static int ble_hs_synced(void);
static int ble_hs_util_ensure_addr(int prefer_public);
static int ble_hs_id_infer_auto(int privacy, uint8_t *addr_type);
static int ble_gap_adv_active(void);
static int ble_gap_adv_set_fields(const struct ble_hs_adv_fields *fields);
static int ble_gap_adv_rsp_set_fields(const struct ble_hs_adv_fields *fields);
static int ble_gap_adv_start(uint8_t type, const void *peer, int32_t duration,
                             const struct ble_gap_adv_params *params,
                             int (*cb)(struct ble_gap_event *, void *), void *arg);
static int ble_gap_terminate(uint16_t conn_handle, uint8_t reason);
static void ble_gatts_chr_updated(uint16_t handle);
static void ble_svc_gap_init(void);
static void ble_svc_gatt_init(void);
static int ble_svc_gap_device_name_set(const char *name);
static int ble_gatts_count_cfg(const struct ble_gatt_svc_def *services);
static int ble_gatts_add_svcs(const struct ble_gatt_svc_def *services);

struct ble_npl_event {
    void (*fn)(struct ble_npl_event *);
    void *arg;
    bool queued;
};
struct ble_npl_eventq { struct ble_npl_event *items[64]; unsigned int count; };
struct ble_npl_callout {
    struct ble_npl_event ev;
    struct ble_npl_eventq *queue;
    bool initialized, armed;
    int64_t due_us;
};
static int ble_npl_callout_init(struct ble_npl_callout *co, struct ble_npl_eventq *q,
                               void (*fn)(struct ble_npl_event *), void *arg);
static int ble_npl_callout_reset(struct ble_npl_callout *co, uint32_t ticks);
static void ble_npl_callout_stop(struct ble_npl_callout *co);
static uint32_t ble_npl_time_ms_to_ticks32(uint32_t ms);
static void ble_npl_event_init(struct ble_npl_event *ev,
                              void (*fn)(struct ble_npl_event *), void *arg);
static void ble_npl_eventq_put(struct ble_npl_eventq *q, struct ble_npl_event *ev);
static struct ble_npl_eventq *nimble_port_get_dflt_eventq(void);
static int nimble_port_init(void);
static void nimble_port_run(void);
static void nimble_port_freertos_init(void (*fn)(void *));
static void nimble_port_freertos_deinit(void);
#endif
'''


C_TESTS = r'''
/* Sharing the production translation unit exposes its static functions to tests. */
enum mock_op {
    OP_ADDR, OP_INFER, OP_ADV_FIELDS, OP_ADV_RSP, OP_ADV_START,
    OP_CALLOUT_RESET, OP_MBUF_APPEND, OP_TERMINATE, OP_NAME,
    OP_COUNT_CFG, OP_ADD_SVCS, OP_NIMBLE_INIT, OP_WDT_ADD, OP_WDT_RESET,
    OP_GPIO_CONFIG, OP_TIMER_CREATE, OP_TIMER_START, OP_TIMER_DELETE, OP_COUNT
};
enum { APP_EXIT_LOOP = 1, APP_EXIT_ERROR = 2, APP_EXIT_RESTART = 3 };
struct mock_timer {
    esp_timer_create_args_t args;
    int64_t period_us, due_us;
};
struct mock_runtime {
    int64_t now_us;
    int lock_depth, unsafe_sdk_calls;
    bool hs_synced, adv_active, app_running;
    int result[OP_COUNT];
    unsigned int calls[OP_COUNT];
    struct ble_npl_eventq queue;
    unsigned int callout_init_calls, callout_init_fail_at;
    unsigned int event_init_calls, adv_stops, notify_stops;
    uint32_t reset_delays[64];
    struct ble_npl_callout *reset_callouts[64];
    unsigned int reset_count;
    unsigned int host_starts, host_runs, host_deinits;
    unsigned int gap_inits, gatt_inits, sensor_inits;
    bool sensor_init_result;
    uint16_t terminated_handle;
    uint8_t terminate_reason;
    unsigned int updates, sent, allocation_failures;
    uint8_t frames[32][AIR_FRAME_SIZE];
    uint16_t sent_connections[32];
    unsigned int published_count;
    uint16_t published_sequences[32];
    unsigned int samples, sensor_reads, app_sample_limit, delays;
    int64_t sample_duration_us;
    int64_t sample_starts[32];
    TickType_t delay_bases[32], delay_targets[32];
    daikin_readings_t sensor_values;
    gpio_config_t gpio_config;
    uint64_t gpio_high_pins;
    struct mock_timer timer;
    int esp_check_error;
    daikin_cal_result_t cal_result;
    int cal_calls, offset_calls;
    int16_t offset_value, offset_last;
    bool offset_result;
    /* OTA / anti-brick mocks */
    esp_partition_t partitions[2];
    unsigned int running_slot;
    int ota_begin_result, ota_write_result, ota_end_result, ota_abort_result, ota_boot_result;
    unsigned int ota_begin_calls, ota_write_calls, ota_end_calls, ota_abort_calls, ota_boot_calls;
    unsigned int ota_write_fail_at;
    uint32_t ota_begin_size;
    const esp_partition_t *ota_begin_part, *ota_boot_part;
    esp_ota_handle_t ota_next_handle;
    uint32_t ota_written;
    uint8_t ota_image[65536];
    unsigned int restarts;
    int nvs_init_result, nvs_open_result, nvs_get_result, nvs_set_result, nvs_commit_result;
    unsigned int nvs_init_calls, nvs_open_calls, nvs_get_calls, nvs_set_calls, nvs_commit_calls;
    struct { char key[16]; uint8_t value; bool set; } nvs_entries[16];
    unsigned int nvs_count;
    int hash_setup_result, hash_update_result, hash_finish_result;
    unsigned int hash_setup_calls, hash_update_calls, hash_finish_calls, hash_abort_calls;
    unsigned int ota_status_updates;
    uint8_t ota_status_frames[32][OTA_STATUS_LEN];
};
static struct mock_runtime m;
static jmp_buf app_exit;

static int mock_sdk_call(enum mock_op op);

static esp_err_t gpio_config(const gpio_config_t *config)
{
    m.gpio_config = *config;
    return mock_sdk_call(OP_GPIO_CONFIG);
}

static esp_err_t gpio_set_level(int pin, uint32_t level)
{
    if (m.lock_depth != 0) ++m.unsafe_sdk_calls;
    if (level) m.gpio_high_pins |= 1ULL << pin;
    else m.gpio_high_pins &= ~(1ULL << pin);
    return ESP_OK;
}

static esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer)
{
    int rc = mock_sdk_call(OP_TIMER_CREATE);
    if (rc == ESP_OK) {
        m.timer.args = *args;
        *timer = &m.timer;
    }
    return rc;
}

static esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t period)
{
    int rc = mock_sdk_call(OP_TIMER_START);
    if (rc == ESP_OK) {
        timer->period_us = (int64_t)period;
        timer->due_us = m.now_us + timer->period_us;
    }
    return rc;
}

static esp_err_t esp_timer_delete(esp_timer_handle_t timer)
{
    *timer = (struct mock_timer){ 0 };
    return mock_sdk_call(OP_TIMER_DELETE);
}

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #expr); \
        return 1; \
    } \
} while (0)
#define CHECK_EQ(actual, expected) do { \
    int64_t mock_actual_ = (int64_t)(actual); \
    int64_t mock_expected_ = (int64_t)(expected); \
    if (mock_actual_ != mock_expected_) { \
        fprintf(stderr, "%s:%d: %s = %lld, expected %lld (%s)\n", \
                __FILE__, __LINE__, #actual, (long long)mock_actual_, \
                (long long)mock_expected_, #expected); \
        return 1; \
    } \
} while (0)

static int mock_sdk_call(enum mock_op op)
{
    ++m.calls[op];
    if (m.lock_depth != 0) ++m.unsafe_sdk_calls;
    return m.result[op];
}
static void mock_enter(portMUX_TYPE *lock) { (void)lock; ++m.lock_depth; }
static void mock_exit(portMUX_TYPE *lock) { (void)lock; --m.lock_depth; }
static void mock_log(const char *tag, const char *fmt, ...)
{
    /* Evaluate production arguments, but do not treat log text as a test oracle. */
    (void)tag; (void)fmt;
}
static void mock_error_check(int rc)
{
    if (rc == ESP_OK) return;
    m.esp_check_error = rc;
    if (m.app_running) longjmp(app_exit, APP_EXIT_ERROR);
    fprintf(stderr, "unexpected ESP_ERROR_CHECK(%d)\n", rc);
    exit(99);
}
static int64_t esp_timer_get_time(void) { return m.now_us; }
static TickType_t xTaskGetTickCount(void) { return (TickType_t)(m.now_us / 1000); }
static unsigned int uxTaskGetStackHighWaterMark(void *task) { (void)task; return 2048; }
static size_t heap_caps_get_free_size(unsigned int caps) { (void)caps; return 8192; }
static size_t heap_caps_get_minimum_free_size(unsigned int caps) { (void)caps; return 4096; }
static esp_err_t esp_task_wdt_add(void *task) { (void)task; return mock_sdk_call(OP_WDT_ADD); }
static esp_err_t esp_task_wdt_reset(void) { return mock_sdk_call(OP_WDT_RESET); }
static const esp_partition_t *esp_ota_get_running_partition(void)
{
    return &m.partitions[m.running_slot];
}
static const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *from)
{
    unsigned int slot = from ? (from == &m.partitions[1] ? 1u : 0u) : m.running_slot;
    return &m.partitions[slot ^ 1u];
}
static int esp_ota_begin(const esp_partition_t *part, uint32_t size, esp_ota_handle_t *handle)
{
    ++m.ota_begin_calls;
    m.ota_begin_part = part;
    m.ota_begin_size = size;
    if (m.ota_begin_result != ESP_OK) return m.ota_begin_result;
    m.ota_written = 0;
    *handle = ++m.ota_next_handle;
    return ESP_OK;
}
static int esp_ota_write(esp_ota_handle_t handle, const void *data, uint32_t len)
{
    (void)handle;
    ++m.ota_write_calls;
    if (m.ota_write_result != ESP_OK) return m.ota_write_result;
    if (m.ota_write_fail_at && m.ota_write_calls == m.ota_write_fail_at) return -1;
    if (m.ota_written + len > sizeof(m.ota_image)) { fprintf(stderr, "mock OTA image overflow\n"); exit(99); }
    memcpy(m.ota_image + m.ota_written, data, len);
    m.ota_written += len;
    return ESP_OK;
}
static int esp_ota_end(esp_ota_handle_t handle)
{
    (void)handle;
    ++m.ota_end_calls;
    return m.ota_end_result;
}
static int esp_ota_abort(esp_ota_handle_t handle)
{
    (void)handle;
    ++m.ota_abort_calls;
    return m.ota_abort_result;
}
static int esp_ota_set_boot_partition(const esp_partition_t *part)
{
    ++m.ota_boot_calls;
    m.ota_boot_part = part;
    return m.ota_boot_result;
}
static void esp_restart(void)
{
    ++m.restarts;
    if (m.app_running) longjmp(app_exit, APP_EXIT_RESTART);
}

static int nvs_flash_init(void) { ++m.nvs_init_calls; return m.nvs_init_result; }
static int nvs_open(const char *ns, unsigned int mode, nvs_handle_t *handle)
{
    (void)mode;
    ++m.nvs_open_calls;
    if (strcmp(ns, "daikin_cal") != 0) return ESP_ERR_NVS_NOT_FOUND;
    if (m.nvs_open_result != ESP_OK) return m.nvs_open_result;
    *handle = 1;
    return ESP_OK;
}
static int nvs_get_u8(nvs_handle_t handle, const char *key, uint8_t *out)
{
    (void)handle;
    ++m.nvs_get_calls;
    if (m.nvs_get_result != ESP_OK) return m.nvs_get_result;
    for (unsigned int i = 0; i < m.nvs_count; ++i) {
        if (m.nvs_entries[i].set && strcmp(m.nvs_entries[i].key, key) == 0) {
            *out = m.nvs_entries[i].value;
            return ESP_OK;
        }
    }
    return ESP_ERR_NVS_NOT_FOUND;
}
static int nvs_set_u8(nvs_handle_t handle, const char *key, uint8_t value)
{
    (void)handle;
    ++m.nvs_set_calls;
    if (m.nvs_set_result != ESP_OK) return m.nvs_set_result;
    for (unsigned int i = 0; i < m.nvs_count; ++i) {
        if (strcmp(m.nvs_entries[i].key, key) == 0) {
            m.nvs_entries[i].value = value;
            m.nvs_entries[i].set = true;
            return ESP_OK;
        }
    }
    if (m.nvs_count >= 16) { fprintf(stderr, "mock NVS overflow\n"); exit(99); }
    snprintf(m.nvs_entries[m.nvs_count].key, sizeof(m.nvs_entries[0].key), "%s", key);
    m.nvs_entries[m.nvs_count].value = value;
    m.nvs_entries[m.nvs_count].set = true;
    ++m.nvs_count;
    return ESP_OK;
}
static int nvs_commit(nvs_handle_t handle) { (void)handle; ++m.nvs_commit_calls; return m.nvs_commit_result; }
static uint8_t mock_nvs_value(const char *key, int fallback)
{
    for (unsigned int i = 0; i < m.nvs_count; ++i) {
        if (m.nvs_entries[i].set && strcmp(m.nvs_entries[i].key, key) == 0) return m.nvs_entries[i].value;
    }
    return (uint8_t)fallback;
}
static void mock_nvs_seed(const char *key, uint8_t value)
{
    /* Seed without counting as a production set call. */
    for (unsigned int i = 0; i < m.nvs_count; ++i) {
        if (strcmp(m.nvs_entries[i].key, key) == 0) { m.nvs_entries[i].value = value; m.nvs_entries[i].set = true; return; }
    }
    snprintf(m.nvs_entries[m.nvs_count].key, sizeof(m.nvs_entries[0].key), "%s", key);
    m.nvs_entries[m.nvs_count].value = value;
    m.nvs_entries[m.nvs_count].set = true;
    ++m.nvs_count;
}

/* Real SHA-256 so the mock digest is independently correct (verified against the
 * standard "abc" vector in a dedicated case); production streaming is exercised. */
static const uint32_t mock_sha_k[64] = {
    0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
    0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
    0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
    0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
    0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
    0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
    0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
    0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
};
static uint32_t mock_rotr(uint32_t x, unsigned int n) { return (x >> n) | (x << (32 - n)); }
static void mock_sha_block(psa_hash_operation_t *op, const uint8_t *p)
{
    uint32_t w[64];
    for (unsigned int i = 0; i < 16; ++i)
        w[i] = ((uint32_t)p[i*4] << 24) | ((uint32_t)p[i*4+1] << 16) | ((uint32_t)p[i*4+2] << 8) | p[i*4+3];
    for (unsigned int i = 16; i < 64; ++i) {
        uint32_t s0 = mock_rotr(w[i-15],7) ^ mock_rotr(w[i-15],18) ^ (w[i-15] >> 3);
        uint32_t s1 = mock_rotr(w[i-2],17) ^ mock_rotr(w[i-2],19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a=op->state[0],b=op->state[1],c=op->state[2],d=op->state[3];
    uint32_t e=op->state[4],f=op->state[5],g=op->state[6],h=op->state[7];
    for (unsigned int i = 0; i < 64; ++i) {
        uint32_t S1 = mock_rotr(e,6) ^ mock_rotr(e,11) ^ mock_rotr(e,25);
        uint32_t ch = (e & f) ^ (~e & g);
        uint32_t t1 = h + S1 + ch + mock_sha_k[i] + w[i];
        uint32_t S0 = mock_rotr(a,2) ^ mock_rotr(a,13) ^ mock_rotr(a,22);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + maj;
        h=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
    }
    op->state[0]+=a; op->state[1]+=b; op->state[2]+=c; op->state[3]+=d;
    op->state[4]+=e; op->state[5]+=f; op->state[6]+=g; op->state[7]+=h;
}
static psa_status_t psa_hash_setup(psa_hash_operation_t *op, psa_algorithm_t alg)
{
    ++m.hash_setup_calls;
    if (m.hash_setup_result != PSA_SUCCESS) return m.hash_setup_result;
    if (alg != PSA_ALG_SHA_256) return -134;
    static const uint32_t init[8] = {
        0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19
    };
    memcpy(op->state, init, sizeof(init));
    op->total = 0; op->used = 0; op->active = 1;
    return PSA_SUCCESS;
}
static psa_status_t psa_hash_update(psa_hash_operation_t *op, const uint8_t *data, size_t len)
{
    ++m.hash_update_calls;
    if (m.hash_update_result != PSA_SUCCESS) return m.hash_update_result;
    if (!op->active) return -134;
    op->total += len;
    while (len) {
        unsigned int take = 64 - op->used;
        if (take > len) take = (unsigned int)len;
        memcpy(op->block + op->used, data, take);
        op->used += take; data += take; len -= take;
        if (op->used == 64) { mock_sha_block(op, op->block); op->used = 0; }
    }
    return PSA_SUCCESS;
}
static psa_status_t psa_hash_finish(psa_hash_operation_t *op, uint8_t *hash, size_t size, size_t *len)
{
    ++m.hash_finish_calls;
    if (m.hash_finish_result != PSA_SUCCESS) return m.hash_finish_result;
    if (!op->active || size < 32) return -134;
    uint64_t bits = op->total * 8;
    uint8_t pad = 0x80;
    psa_hash_update(op, &pad, 1);
    uint8_t zero = 0;
    while (op->used != 56) psa_hash_update(op, &zero, 1);
    uint8_t tail[8];
    for (unsigned int i = 0; i < 8; ++i) tail[i] = (uint8_t)(bits >> (56 - i*8));
    /* Append length without inflating the byte count used for padding. */
    memcpy(op->block + 56, tail, 8);
    mock_sha_block(op, op->block);
    op->used = 0;
    for (unsigned int i = 0; i < 8; ++i) {
        hash[i*4] = (uint8_t)(op->state[i] >> 24);
        hash[i*4+1] = (uint8_t)(op->state[i] >> 16);
        hash[i*4+2] = (uint8_t)(op->state[i] >> 8);
        hash[i*4+3] = (uint8_t)op->state[i];
    }
    *len = 32;
    op->active = 0;
    return PSA_SUCCESS;
}
static psa_status_t psa_hash_abort(psa_hash_operation_t *op)
{
    ++m.hash_abort_calls;
    op->active = 0;
    return PSA_SUCCESS;
}

static int ble_npl_callout_init(struct ble_npl_callout *co, struct ble_npl_eventq *q,
                               void (*fn)(struct ble_npl_event *), void *arg)
{
    ++m.callout_init_calls;
    if (m.callout_init_fail_at == m.callout_init_calls) return -1;
    memset(co, 0, sizeof(*co));
    co->initialized = true;
    co->queue = q;
    co->ev.fn = fn;
    co->ev.arg = arg;
    return BLE_NPL_OK;
}
static int ble_npl_callout_reset(struct ble_npl_callout *co, uint32_t ticks)
{
    int rc = mock_sdk_call(OP_CALLOUT_RESET);
    if (m.reset_count < 64) {
        m.reset_delays[m.reset_count] = ticks;
        m.reset_callouts[m.reset_count++] = co;
    }
    if (rc != 0) return rc;
    if (!co->initialized) return -1;
    co->armed = true;
    co->due_us = m.now_us + (int64_t)ticks * 1000;
    return BLE_NPL_OK;
}
static void ble_npl_callout_stop(struct ble_npl_callout *co)
{
    if (co == &s_adv_retry) ++m.adv_stops;
    if (co == &s_notify_retry) ++m.notify_stops;
    co->armed = false;
    /* A timer event that has already entered the host queue stays queued. */
}
static uint32_t ble_npl_time_ms_to_ticks32(uint32_t ms) { return ms; }
static void ble_npl_event_init(struct ble_npl_event *ev,
                              void (*fn)(struct ble_npl_event *), void *arg)
{
    ++m.event_init_calls;
    memset(ev, 0, sizeof(*ev));
    ev->fn = fn;
    ev->arg = arg;
}
static void ble_npl_eventq_put(struct ble_npl_eventq *q, struct ble_npl_event *ev)
{
    if (ev == &s_publish_event && m.published_count < 32) {
        m.published_sequences[m.published_count++] = s_snapshot.sequence;
    }
    if (ev->queued) return; /* NimBLE events are queue-coalesced, not duplicated. */
    if (q->count >= 64) { fprintf(stderr, "mock queue overflow\n"); exit(99); }
    q->items[q->count++] = ev;
    ev->queued = true;
}
static void mock_expire_callout(struct ble_npl_callout *co)
{
    if (co->armed && m.now_us >= co->due_us) {
        co->armed = false;
        ble_npl_eventq_put(co->queue, &co->ev);
    }
}
static void mock_dispatch(void)
{
    unsigned int steps = 0;
    while (m.queue.count != 0) {
        struct ble_npl_event *ev = m.queue.items[0];
        memmove(m.queue.items, m.queue.items + 1,
                (--m.queue.count) * sizeof(m.queue.items[0]));
        ev->queued = false;
        if (++steps > 128 || ev->fn == NULL) {
            fprintf(stderr, "invalid or unbounded mock event dispatch\n"); exit(99);
        }
        ev->fn(ev);
    }
}
static void mock_advance_to(int64_t when)
{
    while (m.timer.period_us && m.timer.due_us <= when) {
        if (m.now_us < m.timer.due_us) m.now_us = m.timer.due_us;
        m.timer.due_us = m.now_us + m.timer.period_us;
        m.timer.args.callback(m.timer.args.arg);
    }
    m.now_us = when;
    mock_expire_callout(&s_adv_retry);
    mock_expire_callout(&s_notify_retry);
    mock_expire_callout(&s_ota_reboot);
    mock_dispatch();
}
static void xTaskDelayUntil(TickType_t *last_wake, TickType_t period)
{
    TickType_t target = *last_wake + period;
    if (m.delays >= 32) { fprintf(stderr, "unbounded mock app loop\n"); exit(99); }
    m.delay_bases[m.delays] = *last_wake;
    m.delay_targets[m.delays++] = target;
    *last_wake = target;
    int32_t remaining = (int32_t)(target - xTaskGetTickCount());
    mock_advance_to(m.now_us + (remaining > 0 ? (int64_t)remaining * 1000 : 0));
    if (m.app_running && m.samples >= m.app_sample_limit)
        longjmp(app_exit, APP_EXIT_LOOP);
}
static struct ble_npl_eventq *nimble_port_get_dflt_eventq(void) { return &m.queue; }
static int nimble_port_init(void) { return mock_sdk_call(OP_NIMBLE_INIT); }
static void nimble_port_run(void) { ++m.host_runs; }
static void nimble_port_freertos_init(void (*fn)(void *))
{
    (void)fn; ++m.host_starts; /* No real thread or automatic controller sync. */
}
static void nimble_port_freertos_deinit(void) { ++m.host_deinits; }

/* Sensor values are fixtures only. No sensor-driver behavior is emulated/tested. */
bool daikin_sensors_init(void) { ++m.sensor_inits; return m.sensor_init_result; }
daikin_readings_t daikin_sensors_read(void) { ++m.sensor_reads; return m.sensor_values; }
void daikin_sgp30_sample(daikin_readings_t *readings)
{
    if (m.samples >= 32) { fprintf(stderr, "unbounded mock sampling\n"); exit(99); }
    m.sample_starts[m.samples++] = m.now_us;
    readings->flags |= DAIKIN_SENS_TVOC;
    readings->tvoc_ppb = 0x9abc;
    m.now_us += m.sample_duration_us;
}
daikin_cal_result_t daikin_cm1106_calibrate(void) { ++m.cal_calls; return m.cal_result; }
bool daikin_sensors_set_temp_offset(int16_t offset)
{
    ++m.offset_calls; m.offset_last = offset;
    if (offset < 0 || offset > 100 || !m.offset_result) return false;
    m.offset_value = offset; return true;
}
int16_t daikin_sensors_get_temp_offset(void) { return m.offset_value; }

static int os_mbuf_append(struct os_mbuf *om, const void *data, uint16_t len)
{
    int rc = mock_sdk_call(OP_MBUF_APPEND);
    if (rc != 0) return rc;
    if (om->len + len > sizeof(om->data)) return BLE_HS_ENOMEM;
    memcpy(om->data + om->len, data, len);
    om->len += len;
    return 0;
}
static int os_mbuf_copydata(const struct os_mbuf *om, int off, int len, void *dst)
{
    if (off < 0 || len < 0 || (unsigned int)(off + len) > om->len) return -1;
    memcpy(dst, om->data + off, (size_t)len);
    return 0;
}
static int ble_hs_synced(void) { return m.hs_synced; }
static int ble_hs_util_ensure_addr(int prefer_public)
{
    (void)prefer_public; return mock_sdk_call(OP_ADDR);
}
static int ble_hs_id_infer_auto(int privacy, uint8_t *addr_type)
{
    (void)privacy;
    int rc = mock_sdk_call(OP_INFER);
    if (rc == 0) *addr_type = 1;
    return rc;
}
static int ble_gap_adv_active(void) { return m.adv_active; }
static int ble_gap_adv_set_fields(const struct ble_hs_adv_fields *fields)
{
    if (fields->num_uuids128 != 1 || fields->uuids128 != &AIR_SERVICE ||
        !fields->uuids128_is_complete) return BLE_HS_EINVAL;
    return mock_sdk_call(OP_ADV_FIELDS);
}
static int ble_gap_adv_rsp_set_fields(const struct ble_hs_adv_fields *fields)
{
    if (!fields->name_is_complete || fields->name_len != strlen(DEVICE_NAME) ||
        memcmp(fields->name, DEVICE_NAME, fields->name_len) != 0) return BLE_HS_EINVAL;
    return mock_sdk_call(OP_ADV_RSP);
}
static int ble_gap_adv_start(uint8_t type, const void *peer, int32_t duration,
                             const struct ble_gap_adv_params *params,
                             int (*cb)(struct ble_gap_event *, void *), void *arg)
{
    (void)type; (void)peer; (void)arg;
    if (duration != BLE_HS_FOREVER || params->conn_mode != BLE_GAP_CONN_MODE_UND ||
        params->disc_mode != BLE_GAP_DISC_MODE_GEN || cb != on_gap_event)
        return BLE_HS_EINVAL;
    int rc = mock_sdk_call(OP_ADV_START);
    if (rc == 0) m.adv_active = true;
    return rc;
}
static int ble_gap_terminate(uint16_t conn_handle, uint8_t reason)
{
    m.terminated_handle = conn_handle;
    m.terminate_reason = reason;
    /* Actual completion is a separate, explicitly injected DISCONNECT event. */
    return mock_sdk_call(OP_TERMINATE);
}
static void mock_tx(uint16_t conn, int status, uint16_t attr, bool indication)
{
    struct ble_gap_event ev = { .type = BLE_GAP_EVENT_NOTIFY_TX };
    ev.notify_tx.conn_handle = conn;
    ev.notify_tx.attr_handle = attr;
    ev.notify_tx.status = status;
    ev.notify_tx.indication = indication;
    on_gap_event(&ev, NULL);
}
static void ble_gatts_chr_updated(uint16_t handle)
{
    ++m.updates;
    if (m.lock_depth != 0) ++m.unsafe_sdk_calls;
    /* Production must guard subscriptions; internal reads pass connection NONE. */
    if (m.allocation_failures > 0) {
        --m.allocation_failures;
        mock_tx(s_ble.conn_handle, BLE_HS_ENOMEM, handle, false);
        return;
    }
    struct os_mbuf om = { 0 };
    struct ble_gatt_access_ctxt ctx = { BLE_GATT_ACCESS_OP_READ_CHR, &om };
    if (handle == s_ota_status_handle) {
        int rc = ota_status_access(BLE_HS_CONN_HANDLE_NONE, handle, &ctx, NULL);
        if (rc != 0 || om.len != OTA_STATUS_LEN || m.ota_status_updates >= 32) {
            fprintf(stderr, "invalid mock OTA status notification\n"); exit(99);
        }
        memcpy(m.ota_status_frames[m.ota_status_updates++], om.data, OTA_STATUS_LEN);
        return;
    }
    int rc = air_read_access(BLE_HS_CONN_HANDLE_NONE, handle, &ctx, NULL);
    if (rc != 0) {
        mock_tx(s_ble.conn_handle, BLE_HS_ENOMEM, handle, false);
        return;
    }
    if (om.len != AIR_FRAME_SIZE || m.sent >= 32) {
        fprintf(stderr, "invalid mock notification frame\n"); exit(99);
    }
    memcpy(m.frames[m.sent], om.data, AIR_FRAME_SIZE);
    m.sent_connections[m.sent++] = s_ble.conn_handle;
}
static void ble_svc_gap_init(void) { ++m.gap_inits; }
static void ble_svc_gatt_init(void) { ++m.gatt_inits; }
static int ble_svc_gap_device_name_set(const char *name)
{
    if (strcmp(name, DEVICE_NAME) != 0) return BLE_HS_EINVAL;
    return mock_sdk_call(OP_NAME);
}
static int ble_gatts_count_cfg(const struct ble_gatt_svc_def *services)
{
    if (services != AIR_SERVICES) return BLE_HS_EINVAL;
    return mock_sdk_call(OP_COUNT_CFG);
}
static int ble_gatts_add_svcs(const struct ble_gatt_svc_def *services)
{
    int rc = mock_sdk_call(OP_ADD_SVCS);
    if (rc == 0) {
        *services[0].characteristics[0].val_handle = 42;
        *services[0].characteristics[5].val_handle = 43;
    }
    return rc;
}

static daikin_readings_t mock_values(void)
{
    daikin_readings_t readings = {
        .flags = DAIKIN_SENS_TH | DAIKIN_SENS_CO2 | DAIKIN_SENS_PM25 | DAIKIN_SENS_TVOC,
        .temp_x10 = -1234, .humidity_pct = 87,
        .co2_ppm = 0x1234, .pm25_ug_m3 = 0x5678, .tvoc_ppb = 0x9abc,
    };
    return readings;
}
static struct { void *item; bool full; } mock_ota_queue;
static int mock_ota_sem_count;
static unsigned int mock_ota_worker_steps;

static QueueHandle_t xQueueCreate(unsigned int length, unsigned int item_size)
{
    (void)length; (void)item_size;
    mock_ota_queue.item = NULL;
    mock_ota_queue.full = false;
    return (QueueHandle_t)&mock_ota_queue;
}
static BaseType_t xQueueSend(QueueHandle_t queue, const void *item, uint32_t ticks)
{
    (void)queue; (void)ticks;
    memcpy(&mock_ota_queue.item, item, sizeof(void *));
    mock_ota_queue.full = true;
    return pdPASS;
}
static BaseType_t xQueueReceive(QueueHandle_t queue, void *out, uint32_t ticks)
{
    (void)queue; (void)ticks;
    if (!mock_ota_queue.full) return pdFALSE;
    memcpy(out, &mock_ota_queue.item, sizeof(void *));
    mock_ota_queue.full = false;
    return pdTRUE;
}
static SemaphoreHandle_t xSemaphoreCreateBinary(void)
{
    mock_ota_sem_count = 0;
    return (SemaphoreHandle_t)&mock_ota_sem_count;
}
static BaseType_t xSemaphoreGive(SemaphoreHandle_t sem)
{
    (void)sem;
    ++mock_ota_sem_count;
    return pdPASS;
}
static BaseType_t xSemaphoreTake(SemaphoreHandle_t sem, uint32_t ticks)
{
    (void)sem; (void)ticks;
    if (mock_ota_sem_count == 0) {
        /* The host task blocks here until the worker completes the queued flash
         * request; run that single step synchronously to model the completion. */
        ota_worker_process();
        ++mock_ota_worker_steps;
    }
    if (mock_ota_sem_count > 0) { --mock_ota_sem_count; return pdPASS; }
    return pdFALSE;
}
static BaseType_t xTaskCreate(void (*fn)(void *), const char *name, uint32_t stack,
                              void *arg, uint32_t priority, TaskHandle_t *out)
{
    (void)fn; (void)name; (void)stack; (void)arg; (void)priority;
    if (out) *out = (TaskHandle_t)&mock_ota_queue;
    return pdPASS;
}

static void mock_reset(void)
{
    memset(&m, 0, sizeof(m));
    m.now_us = 1000000;
    m.hs_synced = true;
    m.sensor_init_result = true;
    m.app_sample_limit = 1;
    m.sensor_values = mock_values();
    m.cal_result = DAIKIN_CAL_OK;
    m.offset_result = true;
    m.offset_value = 60;
    m.partitions[0] = (esp_partition_t){ "ota_0", 0x10000, 0x180000 };
    m.partitions[1] = (esp_partition_t){ "ota_1", 0x190000, 0x180000 };
    m.running_slot = 1;
    s_snapshot = (air_snapshot_t){ .readings.flags = DAIKIN_SENS_CO2_WARMUP };
    s_ble = (air_ble_state_t){ .conn_handle = BLE_HS_CONN_HANDLE_NONE };
    s_readings_handle = 42;
    s_ota_status_handle = 43;
    memset(&s_ota, 0, sizeof(s_ota));
    memset(&s_ota_hash, 0, sizeof(s_ota_hash));
    s_ota_hash_active = false;
    s_ota_reboot_due_us = 0;
    s_ota_nvs_ready = false;
    s_ota_confirm_pending = false;
    s_ota_health_start_us = 0;
    s_ota_health_seq = 0;
    s_ota_health_seq_us = 0;
    s_addr_type = 0;
    s_addr_ready = false;
    s_adv_attempts = s_notify_attempts = 0;
    s_adv_retry_due_us = s_notify_retry_due_us = s_notify_log_us = 0;
    memset(&ble_hs_cfg, 0, sizeof(ble_hs_cfg));
    ble_npl_callout_init(&s_adv_retry, &m.queue, on_adv_retry, NULL);
    ble_npl_callout_init(&s_notify_retry, &m.queue, on_notify_retry, NULL);
    ble_npl_callout_init(&s_ota_reboot, &m.queue, on_ota_reboot, NULL);
    ble_npl_event_init(&s_publish_event, on_publish, NULL);
    m.callout_init_calls = m.event_init_calls = 0;
    mock_ota_worker_steps = 0;
    ota_worker_init();
}
static void mock_prepare_app(void)
{
    mock_reset();
    memset(&s_adv_retry, 0, sizeof(s_adv_retry));
    memset(&s_notify_retry, 0, sizeof(s_notify_retry));
    memset(&s_ota_reboot, 0, sizeof(s_ota_reboot));
    memset(&s_publish_event, 0, sizeof(s_publish_event));
}
static int mock_run_app(void)
{
    int reason = setjmp(app_exit);
    if (reason == 0) {
        m.app_running = true;
        app_main();
    }
    m.app_running = false;
    return reason;
}
static void mock_connected(uint16_t conn)
{
    m.adv_active = false;
    s_ble.synced = true;
    struct ble_gap_event ev = { .type = BLE_GAP_EVENT_CONNECT };
    ev.connect.conn_handle = conn;
    on_gap_event(&ev, NULL);
}
static void mock_subscribed(uint16_t conn, uint16_t attr, bool subscribed)
{
    struct ble_gap_event ev = { .type = BLE_GAP_EVENT_SUBSCRIBE };
    ev.subscribe.conn_handle = conn;
    ev.subscribe.attr_handle = attr;
    ev.subscribe.cur_notify = subscribed;
    on_gap_event(&ev, NULL);
}
static void mock_disconnected(uint16_t conn)
{
    m.adv_active = false;
    struct ble_gap_event ev = { .type = BLE_GAP_EVENT_DISCONNECT };
    ev.disconnect.conn.conn_handle = conn;
    ev.disconnect.reason = BLE_ERR_REM_USER_CONN_TERM;
    on_gap_event(&ev, NULL);
}
static void mock_snapshot(uint16_t seq)
{
    s_snapshot.readings = mock_values();
    s_snapshot.sequence = seq;
    s_snapshot.updated_us = m.now_us;
}
static int mock_read(uint16_t conn, struct os_mbuf *om)
{
    struct ble_gatt_access_ctxt ctx = { BLE_GATT_ACCESS_OP_READ_CHR, om };
    return air_read_access(conn, s_readings_handle, &ctx, NULL);
}

static int test_encode_exact_frame(void)
{
    CHECK_EQ(AIR_FRAME_SIZE, 14);
    air_snapshot_t snap = { .readings = mock_values(), .updated_us = m.now_us,
                            .sequence = 0xffee };
    uint8_t guarded[16];
    memset(guarded, 0xa5, sizeof(guarded));
    encode_snapshot(guarded + 1, &snap, m.now_us);
    const uint8_t expected[14] = {
        2, 0x47, 0xee, 0xff, 0x34, 0x12, 0x78, 0x56,
        0x2e, 0xfb, 87, 0, 0xbc, 0x9a
    };
    CHECK(memcmp(guarded + 1, expected, sizeof(expected)) == 0);
    CHECK_EQ(guarded[0], 0xa5);
    CHECK_EQ(guarded[15], 0xa5);
    snap.readings.temp_x10 = INT16_MIN;
    encode_snapshot(guarded + 1, &snap, m.now_us);
    CHECK_EQ(guarded[9], 0);
    CHECK_EQ(guarded[10], 0x80);
    snap.readings.temp_x10 = -1;
    encode_snapshot(guarded + 1, &snap, m.now_us);
    CHECK_EQ(guarded[9], 0xff);
    CHECK_EQ(guarded[10], 0xff);
    return 0;
}
static int test_encode_invalid_zero(void)
{
    const uint8_t valid_bits[] = {
        0, DAIKIN_SENS_TH, DAIKIN_SENS_CO2, DAIKIN_SENS_PM25, DAIKIN_SENS_TVOC
    };
    const uint8_t status = DAIKIN_SENS_PM_MEASURING | DAIKIN_SENS_CO2_WARMUP |
                           DAIKIN_SENS_TVOC_WARMUP;
    for (unsigned int i = 0; i < sizeof(valid_bits); ++i) {
        air_snapshot_t snap = { .readings = mock_values(), .updated_us = m.now_us,
                                .sequence = 0x1234 };
        snap.readings.flags = status | valid_bits[i];
        uint8_t frame[14];
        encode_snapshot(frame, &snap, m.now_us);
        CHECK_EQ(frame[0], 2);
        CHECK_EQ(frame[1], status | valid_bits[i]);
        CHECK_EQ(frame[2], 0x34);
        CHECK_EQ(frame[3], 0x12);
        CHECK_EQ(frame[4], valid_bits[i] & DAIKIN_SENS_CO2 ? 0x34 : 0);
        CHECK_EQ(frame[5], valid_bits[i] & DAIKIN_SENS_CO2 ? 0x12 : 0);
        CHECK_EQ(frame[6], valid_bits[i] & DAIKIN_SENS_PM25 ? 0x78 : 0);
        CHECK_EQ(frame[7], valid_bits[i] & DAIKIN_SENS_PM25 ? 0x56 : 0);
        CHECK_EQ(frame[8], valid_bits[i] & DAIKIN_SENS_TH ? 0x2e : 0);
        CHECK_EQ(frame[9], valid_bits[i] & DAIKIN_SENS_TH ? 0xfb : 0);
        CHECK_EQ(frame[10], valid_bits[i] & DAIKIN_SENS_TH ? 87 : 0);
        CHECK_EQ(frame[11], 0);
        CHECK_EQ(frame[12], valid_bits[i] & DAIKIN_SENS_TVOC ? 0xbc : 0);
        CHECK_EQ(frame[13], valid_bits[i] & DAIKIN_SENS_TVOC ? 0x9a : 0);
    }
    return 0;
}
static int test_encode_stale_boundary(void)
{
    CHECK_EQ(STALE_AFTER_US, 15000000);
    air_snapshot_t snap = { .readings = mock_values(), .updated_us = m.now_us,
                            .sequence = 0x1234 };
    uint8_t frame[14];
    encode_snapshot(frame, &snap, snap.updated_us + 14999999);
    CHECK_EQ(frame[1], 0x47);
    CHECK_EQ(frame[4], 0x34);
    const int64_t ages[] = { 15000000, 15000001, INT64_C(1000000000000) };
    for (unsigned int i = 0; i < sizeof(ages) / sizeof(ages[0]); ++i) {
        encode_snapshot(frame, &snap, snap.updated_us + ages[i]);
        CHECK_EQ(frame[1], 0x20);
        CHECK_EQ(frame[2], 0x34);
        CHECK_EQ(frame[3], 0x12);
        for (unsigned int j = 4; j < 14; ++j) CHECK_EQ(frame[j], 0);
    }
    return 0;
}
static int test_encode_stale_preserves_status(void)
{
    /* Wire compatibility: clear validity, retain warmup/measuring, add stale. */
    const uint8_t status = DAIKIN_SENS_PM_MEASURING | DAIKIN_SENS_CO2_WARMUP |
                           DAIKIN_SENS_TVOC_WARMUP;
    air_snapshot_t snap = { .readings = mock_values(), .updated_us = m.now_us };
    snap.readings.flags |= status;
    uint8_t frame[14];
    encode_snapshot(frame, &snap, snap.updated_us + 15000000);
    CHECK_EQ(frame[1], status | 0x20);
    for (unsigned int j = 4; j < 14; ++j) CHECK_EQ(frame[j], 0);
    return 0;
}
static int test_sequence_wrap_runtime(void)
{
    mock_prepare_app();
    s_snapshot.sequence = UINT16_MAX - 1;
    m.app_sample_limit = 6; /* Production publication on tick 0 and tick 5. */
    CHECK_EQ(mock_run_app(), APP_EXIT_LOOP);
    CHECK_EQ(m.samples, 6);
    CHECK_EQ(m.sensor_reads, 2);
    CHECK_EQ(m.published_count, 2);
    CHECK_EQ(m.published_sequences[0], UINT16_MAX);
    CHECK_EQ(m.published_sequences[1], 0);
    CHECK_EQ(s_snapshot.sequence, 0);
    CHECK_EQ(m.gpio_high_pins, (1ULL << 4) | (1ULL << 32) | (1ULL << 33));
    uint8_t frame[14];
    encode_snapshot(frame, &s_snapshot, s_snapshot.updated_us);
    CHECK_EQ(frame[2], 0);
    CHECK_EQ(frame[3], 0);
    CHECK_EQ(frame[12], 0xbc);
    CHECK_EQ(frame[13], 0x9a);
    CHECK_EQ(m.calls[OP_WDT_RESET], 6);
    CHECK_EQ(m.host_starts, 1);
    CHECK(ble_hs_cfg.sync_cb == on_ble_sync);
    CHECK(ble_hs_cfg.reset_cb == on_ble_reset);
    CHECK_EQ(ble_hs_cfg.sm_bonding, 0);
    return 0;
}
static int test_read_only_real_central(void)
{
    mock_connected(7);
    mock_snapshot(99);
    int64_t connected_at = s_ble.last_read_us;
    m.now_us += 2000000;
    struct os_mbuf om = { 0 };
    CHECK_EQ(mock_read(BLE_HS_CONN_HANDLE_NONE, &om), 0);
    CHECK_EQ(om.len, 14);
    CHECK_EQ(om.data[2], 99);
    CHECK_EQ(s_ble.last_read_us, connected_at);
    om.len = 0;
    CHECK_EQ(mock_read(8, &om), 0);
    CHECK_EQ(s_ble.last_read_us, connected_at);
    om.len = 0;
    CHECK_EQ(mock_read(7, &om), 0);
    CHECK_EQ(s_ble.last_read_us, m.now_us);
    s_ble.conn_handle = BLE_HS_CONN_HANDLE_NONE;
    s_ble.last_read_us = 0;
    om.len = 0;
    CHECK_EQ(mock_read(BLE_HS_CONN_HANDLE_NONE, &om), 0);
    CHECK_EQ(s_ble.last_read_us, 0);
    return 0;
}
static int test_read_resource_and_operation_errors(void)
{
    mock_connected(7);
    int64_t last_read = s_ble.last_read_us;
    m.now_us += 1000;
    struct os_mbuf om = { 0 };
    struct ble_gatt_access_ctxt ctx = { 99, &om };
    CHECK_EQ(air_read_access(7, 42, &ctx, NULL), BLE_ATT_ERR_WRITE_NOT_PERMITTED);
    CHECK_EQ(s_ble.last_read_us, last_read);
    CHECK_EQ(m.calls[OP_MBUF_APPEND], 0);
    m.result[OP_MBUF_APPEND] = BLE_HS_ENOMEM;
    CHECK_EQ(mock_read(7, &om), BLE_ATT_ERR_INSUFFICIENT_RES);
    CHECK_EQ(om.len, 0);
    CHECK_EQ(s_ble.last_read_us, m.now_us); /* Real request, despite resource error. */
    m.result[OP_MBUF_APPEND] = 0;
    CHECK_EQ(mock_read(7, &om), 0);
    CHECK_EQ(om.len, 14);
    return 0;
}
static int test_ab_tvoc_characteristic(void)
{
    mock_connected(7);
    mock_snapshot(1);
    m.now_us += 1000;
    const struct ble_gatt_chr_def *chr = &AIR_CHARACTERISTICS[1];
    CHECK(chr->uuid == &AIR_TVOC_AB.u);
    CHECK_EQ(chr->flags, BLE_GATT_CHR_F_READ);
    struct os_mbuf om = { 0 };
    struct ble_gatt_access_ctxt ctx = { BLE_GATT_ACCESS_OP_READ_CHR, &om };
    const uint16_t raw[] = { 0, 12, 3333, 3334, UINT16_MAX };
    const uint16_t scaled[] = { 0, 36, 9999, 10000, 10000 };
    for (unsigned int i = 0; i < sizeof(raw) / sizeof(*raw); ++i) {
        s_snapshot.readings.tvoc_ppb = raw[i];
        om.len = 0;
        CHECK_EQ(chr->access_cb(7, 0, &ctx, NULL), 0);
        CHECK_EQ(om.len, 2);
        CHECK_EQ(om.data[0] | (om.data[1] << 8), scaled[i]);
    }
    CHECK_EQ(s_ble.last_read_us, m.now_us);
    om.len = 0;
    CHECK_EQ(mock_read(7, &om), 0);
    CHECK_EQ(om.len, 14);
    CHECK_EQ(om.data[12] | (om.data[13] << 8), UINT16_MAX);
    s_snapshot.readings.flags = DAIKIN_SENS_TVOC_WARMUP;
    om.len = 0;
    CHECK_EQ(chr->access_cb(7, 0, &ctx, NULL), 0);
    CHECK_EQ(om.data[0] | (om.data[1] << 8), UINT16_MAX);
    s_snapshot.readings.flags = DAIKIN_SENS_TVOC;
    m.now_us = s_snapshot.updated_us + STALE_AFTER_US;
    om.len = 0;
    CHECK_EQ(chr->access_cb(7, 0, &ctx, NULL), 0);
    CHECK_EQ(om.data[0] | (om.data[1] << 8), UINT16_MAX);
    return 0;
}

static void indicator_sample(uint8_t flags, uint16_t co2, uint16_t pm25, uint16_t tvoc)
{
    s_snapshot.readings = (daikin_readings_t){ .flags = flags, .co2_ppm = co2,
                                              .pm25_ug_m3 = pm25, .tvoc_ppb = tvoc };
    s_snapshot.updated_us = m.now_us;
}

static int test_indicator_outputs(void)
{
    const uint64_t co2 = 1ULL << 4;
    const uint64_t tvoc = 1ULL << 32;
    const uint64_t pm25 = 1ULL << 33;
    const uint64_t status = 1ULL << 25;
    start_air_indicators();
    CHECK_EQ(m.gpio_config.pin_bit_mask, co2 | tvoc | pm25 | status);
    CHECK_EQ(m.gpio_config.mode, GPIO_MODE_OUTPUT);
    CHECK_EQ(m.gpio_high_pins, 0);
    CHECK_EQ(m.timer.period_us, 250000);
    CHECK(m.timer.args.skip_unhandled_events);

    indicator_sample(DAIKIN_SENS_CO2 | DAIKIN_SENS_TVOC | DAIKIN_SENS_PM25, 1001, 151, 1001);
    const uint64_t expected[] = {
        co2 | tvoc, co2 | tvoc | pm25, co2 | tvoc, co2 | pm25,
        co2, co2 | pm25, co2, co2 | tvoc | pm25, co2 | tvoc
    };
    for (unsigned int i = 0; i < sizeof(expected) / sizeof(*expected); ++i) {
        mock_advance_to(m.now_us + 250000);
        CHECK_EQ(m.gpio_high_pins, expected[i]);
    }
    int64_t phase_origin = s_snapshot.updated_us;
    for (unsigned int i = 0; i < 8; ++i) {
        m.now_us = phase_origin + (17 + i) * 250000LL + (i % 2 ? 40000 : -40000);
        m.timer.args.callback(m.timer.args.arg);
        CHECK_EQ(m.gpio_high_pins, expected[i]);
    }
    return 0;
}

static int test_indicator_hysteresis(void)
{
    start_air_indicators();
    const air_indicator_state_t *state = m.timer.args.arg;
    const struct { uint16_t co2, pm25, tvoc; air_level_t level; } samples[] = {
        { 1000, 50, 333, AIR_LEVEL_NORMAL }, { 1001, 51, 334, AIR_LEVEL_STEADY },
        { 1500, 75, 1000, AIR_LEVEL_STEADY }, { 1501, 76, 1001, AIR_LEVEL_SLOW },
        { 2000, 150, 2000, AIR_LEVEL_SLOW }, { 2001, 151, 2001, AIR_LEVEL_FAST },
        { 1951, 146, 1967, AIR_LEVEL_FAST }, { 1950, 145, 1966, AIR_LEVEL_SLOW },
        { 1451, 71, 967, AIR_LEVEL_SLOW }, { 1450, 70, 966, AIR_LEVEL_STEADY },
        { 951, 46, 301, AIR_LEVEL_STEADY }, { 950, 45, 300, AIR_LEVEL_NORMAL },
        { 2001, 151, 2001, AIR_LEVEL_FAST }, { 600, 0, 0, AIR_LEVEL_NORMAL },
    };
    for (unsigned int i = 0; i < sizeof(samples) / sizeof(*samples); ++i) {
        indicator_sample(DAIKIN_SENS_CO2 | DAIKIN_SENS_TVOC | DAIKIN_SENS_PM25,
                         samples[i].co2, samples[i].pm25, samples[i].tvoc);
        mock_advance_to(m.now_us + 250000);
        CHECK_EQ(state->co2, samples[i].level);
        CHECK_EQ(state->pm25, samples[i].level);
        CHECK_EQ(state->tvoc, samples[i].level);
        CHECK_EQ(!!(m.gpio_high_pins & (1ULL << 25)), samples[i].level == AIR_LEVEL_NORMAL);
    }
    return 0;
}

static int test_indicator_validity(void)
{
    const uint8_t gases_valid = DAIKIN_SENS_CO2 | DAIKIN_SENS_TVOC;
    const uint8_t all_valid = gases_valid | DAIKIN_SENS_PM25;
    start_air_indicators();
    indicator_sample(DAIKIN_SENS_CO2_WARMUP | DAIKIN_SENS_TVOC_WARMUP | DAIKIN_SENS_PM_MEASURING,
                     2001, 151, 2001);
    mock_advance_to(m.now_us + 250000);
    CHECK_EQ(m.gpio_high_pins, 0);

    int64_t pm_sample_us = m.now_us;
    indicator_sample(all_valid, 600, 51, 0);
    mock_advance_to(m.now_us + 250000);
    CHECK_EQ(m.gpio_high_pins, 1ULL << 33);
    for (int i = 1; i <= 2; ++i) {
        mock_advance_to(pm_sample_us + i * 5000000LL);
        indicator_sample(gases_valid | DAIKIN_SENS_PM_MEASURING, 600, 0, 0);
    }
    mock_advance_to(pm_sample_us + 14750000);
    CHECK_EQ(m.gpio_high_pins, 1ULL << 33);
    mock_advance_to(pm_sample_us + 15000000);
    CHECK_EQ(m.gpio_high_pins, 0);

    indicator_sample(all_valid, 600, 0, 0);
    mock_advance_to(m.now_us + 250000);
    CHECK_EQ(m.gpio_high_pins, 1ULL << 25);
    indicator_sample(gases_valid, 1001, 0, 0);
    mock_advance_to(m.now_us + 250000);
    CHECK_EQ(m.gpio_high_pins, 1ULL << 4);
    indicator_sample(gases_valid | DAIKIN_SENS_PM_MEASURING, 600, 0, 0);
    mock_advance_to(m.now_us + 250000);
    CHECK_EQ(m.gpio_high_pins, 0);

    indicator_sample(all_valid, 1001, 51, 334);
    mock_advance_to(s_snapshot.updated_us + 14750000);
    CHECK_EQ(m.gpio_high_pins, (1ULL << 4) | (1ULL << 32) | (1ULL << 33));
    mock_advance_to(s_snapshot.updated_us + 15000000);
    CHECK_EQ(m.gpio_high_pins, 0);
    return 0;
}

static int test_indicator_setup_failure(void)
{
    for (enum mock_op op = OP_GPIO_CONFIG; op <= OP_TIMER_START; ++op) {
        mock_prepare_app();
        m.result[op] = BLE_HS_ENOMEM;
        CHECK_EQ(mock_run_app(), APP_EXIT_LOOP);
        CHECK_EQ(m.calls[op], 1);
        CHECK_EQ(m.calls[OP_TIMER_DELETE], op == OP_TIMER_START);
        CHECK_EQ(m.timer.period_us, 0);
        CHECK_EQ(m.gpio_high_pins, 0);
        CHECK_EQ(m.published_count, 1);
        CHECK_EQ(m.host_starts, 1);
    }
    return 0;
}

static int test_indicator_ota_blink(void)
{
    const uint64_t status = 1ULL << 25;
    const uint64_t grading = (1ULL << 4) | (1ULL << 32) | (1ULL << 33);
    start_air_indicators();
    const air_indicator_state_t *state = m.timer.args.arg;
    int64_t origin = state->phase_origin_us;
    /* All metrics valid and normal: the status LED is normally steady-on. */
    indicator_sample(DAIKIN_SENS_CO2 | DAIKIN_SENS_TVOC | DAIKIN_SENS_PM25, 600, 0, 0);
    m.now_us = origin;
    m.timer.args.callback(m.timer.args.arg);
    CHECK_EQ(m.gpio_high_pins, status);

    /* BEGIN accepted (RECEIVING): status LED blinks ~1 Hz (500 ms on/off), grading
     * LEDs stay untouched. Phase i spans 250 ms; on for phases 0,1,4,5. */
    s_ota.state = OTA_STATE_RECEIVING;
    const bool on[] = { true, true, false, false, true, true, false, false };
    for (unsigned int i = 0; i < 8; ++i) {
        m.now_us = origin + i * 250000LL;
        m.timer.args.callback(m.timer.args.arg);
        CHECK_EQ(!!(m.gpio_high_pins & status), on[i]);
        CHECK_EQ(m.gpio_high_pins & grading, 0);
    }
    /* COMMIT verification (VERIFYING) keeps blinking. */
    s_ota.state = OTA_STATE_VERIFYING;
    m.now_us = origin;
    m.timer.args.callback(m.timer.args.arg);
    CHECK(m.gpio_high_pins & status);
    m.now_us = origin + 2 * 250000LL;
    m.timer.args.callback(m.timer.args.arg);
    CHECK(!(m.gpio_high_pins & status));

    /* Session over (IDLE/ERROR/REBOOTING): restore steady-on all-clear even on a
     * phase that would be dark while blinking. */
    const ota_state_t ended[] = { OTA_STATE_IDLE, OTA_STATE_ERROR, OTA_STATE_REBOOTING };
    for (unsigned int i = 0; i < sizeof(ended) / sizeof(*ended); ++i) {
        s_ota.state = ended[i];
        m.now_us = origin + 2 * 250000LL;
        m.timer.args.callback(m.timer.args.arg);
        CHECK_EQ(m.gpio_high_pins, status);
    }
    return 0;
}

static int test_adv_transient_recovery(void)
{
    const enum mock_op operations[] = { OP_ADDR, OP_INFER, OP_ADV_FIELDS, OP_ADV_RSP, OP_ADV_START };
    for (unsigned int i = 0; i < sizeof(operations) / sizeof(operations[0]); ++i) {
        mock_reset();
        s_ble.synced = true;
        m.result[operations[i]] = BLE_HS_ENOMEM;
        start_advertising();
        CHECK(!s_ble.advertising);
        CHECK(s_adv_retry.armed);
        CHECK_EQ(s_adv_attempts, 1);
        CHECK_EQ(m.reset_delays[0], 250);
        CHECK_EQ(s_adv_retry_due_us, m.now_us + 250000);
        unsigned int calls = m.calls[operations[i]];
        mock_advance_to(s_adv_retry_due_us - 1);
        CHECK_EQ(m.calls[operations[i]], calls);
        m.result[operations[i]] = 0;
        mock_advance_to(s_adv_retry_due_us);
        CHECK(s_ble.advertising);
        CHECK(m.adv_active);
        CHECK_EQ(m.calls[operations[i]], calls + 1);
        CHECK_EQ(s_adv_attempts, 0);
        CHECK_EQ(s_adv_retry_due_us, 0);
        CHECK(!s_adv_retry.armed);
    }
    return 0;
}
static int test_adv_exponential_limit(void)
{
    s_ble.synced = true;
    m.result[OP_ADV_START] = BLE_HS_EBUSY;
    start_advertising();
    const uint32_t expected[] = { 250, 500, 1000, 2000, 4000, 8000 };
    for (unsigned int i = 0; i < 6; ++i) {
        CHECK_EQ(m.reset_delays[i], expected[i]);
        CHECK_EQ(s_adv_attempts, i + 1);
        CHECK(s_adv_retry.armed);
        mock_advance_to(s_adv_retry_due_us);
    }
    CHECK_EQ(m.calls[OP_ADV_START], 7);
    CHECK_EQ(m.reset_count, 6);
    CHECK_EQ(s_adv_attempts, 6);
    CHECK_EQ(s_adv_retry_due_us, 0);
    CHECK(!s_adv_retry.armed);
    mock_advance_to(m.now_us + 100000000);
    CHECK_EQ(m.calls[OP_ADV_START], 7);
    return 0;
}
static int test_adv_permanent_no_retry(void)
{
    const enum mock_op operations[] = { OP_ADDR, OP_INFER, OP_ADV_FIELDS, OP_ADV_RSP, OP_ADV_START };
    for (unsigned int i = 0; i < sizeof(operations) / sizeof(operations[0]); ++i) {
        mock_reset();
        s_ble.synced = true;
        m.result[operations[i]] = BLE_HS_EINVAL;
        start_advertising();
        CHECK_EQ(m.calls[operations[i]], 1);
        CHECK_EQ(m.reset_count, 0);
        CHECK_EQ(s_adv_attempts, 0);
        CHECK_EQ(s_adv_retry_due_us, 0);
        CHECK(!s_adv_retry.armed);
        CHECK(!m.adv_active);
        mock_advance_to(m.now_us + 100000000);
        CHECK_EQ(m.calls[operations[i]], 1);
    }
    return 0;
}
static int test_adv_state_guards(void)
{
    start_advertising(); /* Software not synced. */
    CHECK_EQ(m.calls[OP_ADDR], 0);
    s_ble.synced = true;
    m.hs_synced = false;
    start_advertising();
    CHECK_EQ(m.calls[OP_ADDR], 0);
    m.hs_synced = true;
    mock_connected(7);
    start_advertising();
    CHECK_EQ(m.calls[OP_ADV_START], 0);
    s_ble.conn_handle = BLE_HS_CONN_HANDLE_NONE;
    m.adv_active = true;
    s_adv_attempts = 3;
    arm_callout(&s_adv_retry, 250, &s_adv_retry_due_us);
    start_advertising();
    CHECK(s_ble.advertising);
    CHECK_EQ(m.calls[OP_ADV_START], 0);
    CHECK_EQ(s_adv_attempts, 0);
    CHECK(!s_adv_retry.armed);
    CHECK_EQ(s_adv_retry_due_us, 0);
    return 0;
}
static int test_adv_retry_rechecks_guards(void)
{
    for (unsigned int guard = 0; guard < 4; ++guard) {
        mock_reset();
        s_ble.synced = true;
        m.result[OP_ADV_START] = BLE_HS_EAGAIN;
        start_advertising();
        int64_t due = s_adv_retry_due_us;
        if (guard == 0) s_ble.synced = false;
        if (guard == 1) m.hs_synced = false;
        if (guard == 2) s_ble.conn_handle = 7;
        if (guard == 3) m.adv_active = true;
        mock_advance_to(due);
        CHECK_EQ(m.calls[OP_ADV_START], 1);
        CHECK_EQ(s_adv_retry_due_us, 0);
        CHECK(!s_adv_retry.armed);
    }
    return 0;
}
static int test_adv_gap_restart_paths(void)
{
    s_ble.synced = true;
    start_advertising();
    struct ble_gap_event failed = { .type = BLE_GAP_EVENT_CONNECT };
    failed.connect.status = BLE_HS_EBUSY;
    m.adv_active = false;
    on_gap_event(&failed, NULL);
    CHECK_EQ(m.calls[OP_ADV_START], 2);
    CHECK_EQ(s_ble.conn_handle, BLE_HS_CONN_HANDLE_NONE);
    struct ble_gap_event complete = { .type = BLE_GAP_EVENT_ADV_COMPLETE };
    m.adv_active = false;
    on_gap_event(&complete, NULL);
    CHECK_EQ(m.calls[OP_ADV_START], 3);
    mock_connected(7);
    CHECK(!s_ble.advertising);
    CHECK_EQ(s_ble.conn_handle, 7);
    mock_disconnected(7);
    CHECK_EQ(s_ble.conn_handle, BLE_HS_CONN_HANDLE_NONE);
    CHECK(s_ble.advertising);
    CHECK_EQ(m.calls[OP_ADV_START], 4);
    return 0;
}
static int test_reset_sync_and_queued_retry(void)
{
    s_ble.synced = true;
    m.result[OP_ADV_START] = BLE_HS_EBUSY;
    start_advertising();
    m.now_us = s_adv_retry_due_us;
    mock_expire_callout(&s_adv_retry); /* Expired, but host has not handled it. */
    CHECK_EQ(m.queue.count, 1);
    m.hs_synced = false;
    on_ble_reset(123);
    CHECK(!s_ble.synced);
    CHECK(!s_ble.advertising);
    CHECK(!s_addr_ready);
    CHECK_EQ(s_ble.conn_handle, BLE_HS_CONN_HANDLE_NONE);
    CHECK_EQ(s_adv_attempts, 0);
    CHECK_EQ(s_adv_retry_due_us, 0);
    mock_dispatch();
    CHECK_EQ(m.calls[OP_ADV_START], 1);
    m.hs_synced = true;
    on_ble_sync();
    CHECK_EQ(m.calls[OP_ADDR], 2);
    CHECK_EQ(m.calls[OP_ADV_START], 2);
    CHECK_EQ(m.reset_delays[1], 250); /* Reset backoff starts at base again. */
    m.result[OP_ADV_START] = 0;
    mock_advance_to(s_adv_retry_due_us);
    CHECK(s_ble.advertising);
    CHECK(s_addr_ready);
    CHECK_EQ(s_adv_attempts, 0);
    return 0;
}
static int test_adv_obsolete_queued_event(void)
{
    s_ble.synced = true;
    m.result[OP_ADV_START] = BLE_HS_EBUSY;
    start_advertising();
    m.now_us = s_adv_retry_due_us;
    mock_expire_callout(&s_adv_retry);
    cancel_adv_retry();
    start_advertising(); /* Re-arm a later deadline while old callback is queued. */
    int64_t new_due = s_adv_retry_due_us;
    CHECK(new_due > m.now_us);
    mock_dispatch();
    CHECK_EQ(m.calls[OP_ADV_START], 2);
    CHECK_EQ(s_adv_retry_due_us, new_due);
    m.result[OP_ADV_START] = 0;
    mock_advance_to(new_due);
    CHECK_EQ(m.calls[OP_ADV_START], 3);
    CHECK(s_ble.advertising);
    return 0;
}
static int test_callout_schedule_failure(void)
{
    s_ble.synced = true;
    m.result[OP_ADV_START] = BLE_HS_ENOMEM;
    m.result[OP_CALLOUT_RESET] = -1;
    start_advertising();
    CHECK_EQ(s_adv_retry_due_us, 0);
    CHECK(!s_adv_retry.armed);
    mock_advance_to(m.now_us + 10000000);
    CHECK_EQ(m.calls[OP_ADV_START], 1);
    mock_connected(7);
    mock_subscribed(7, 42, true);
    mock_tx(7, BLE_HS_ENOMEM, 42, false);
    CHECK_EQ(s_notify_retry_due_us, 0);
    CHECK(!s_notify_retry.armed);
    mock_advance_to(m.now_us + 10000000);
    CHECK_EQ(m.updates, 0);
    return 0;
}
static int test_transient_error_classification(void)
{
    const int transient[] = {
        BLE_HS_EAGAIN, BLE_HS_EALREADY, BLE_HS_ENOMEM, BLE_HS_ENOMEM_EVT,
        BLE_HS_EBUSY, BLE_HS_EOS, BLE_HS_ECONTROLLER, BLE_HS_ETIMEOUT,
        BLE_HS_ETIMEOUT_HCI, BLE_HS_ENOADDR, BLE_HS_EPREEMPTED,
        BLE_HS_HCI_ERR(BLE_ERR_MEM_CAPACITY), BLE_HS_HCI_ERR(BLE_ERR_CMD_DISALLOWED),
        BLE_HS_HCI_ERR(BLE_ERR_CTLR_BUSY)
    };
    for (unsigned int i = 0; i < sizeof(transient) / sizeof(transient[0]); ++i) {
        CHECK(ble_error_is_transient(transient[i]));
        mock_reset();
        s_ble.synced = true;
        m.result[OP_ADV_START] = transient[i];
        start_advertising();
        CHECK(s_adv_retry.armed);
        mock_connected(7);
        mock_subscribed(7, 42, true);
        mock_tx(7, transient[i], 42, false);
        CHECK(s_notify_retry.armed);
    }
    CHECK(!ble_error_is_transient(0));
    CHECK(!ble_error_is_transient(BLE_HS_EINVAL));
    CHECK(!ble_error_is_transient(9999));
    return 0;
}
static int test_notify_two_retries_latest_snapshot(void)
{
    mock_connected(7);
    mock_subscribed(7, 42, true);
    mock_snapshot(100);
    int64_t last_read = s_ble.last_read_us;
    on_publish(NULL);
    CHECK_EQ(m.sent, 1);
    CHECK_EQ(m.frames[0][2], 100);
    mock_tx(7, BLE_HS_ENOMEM, 42, false);
    CHECK_EQ(m.reset_delays[0], 250);
    int64_t due = s_notify_retry_due_us;
    mock_tx(7, BLE_HS_EBUSY, 42, false); /* Duplicate failure cannot add a timer. */
    CHECK_EQ(m.reset_count, 1);
    mock_advance_to(due - 1);
    CHECK_EQ(m.updates, 1);
    mock_snapshot(101);
    mock_advance_to(due);
    CHECK_EQ(m.sent, 2);
    CHECK_EQ(m.frames[1][2], 101);
    mock_tx(7, BLE_HS_ENOMEM, 42, false);
    CHECK_EQ(m.reset_delays[1], 500);
    mock_snapshot(102);
    mock_advance_to(s_notify_retry_due_us);
    CHECK_EQ(m.sent, 3);
    CHECK_EQ(m.frames[2][2], 102);
    mock_tx(7, BLE_HS_ENOMEM, 42, false);
    CHECK_EQ(m.reset_count, 2);
    CHECK_EQ(s_notify_attempts, 2);
    CHECK_EQ(s_ble.notify_retries, 2);
    CHECK_EQ(s_ble.notify_failures, 4);
    CHECK_EQ(s_notify_retry_due_us, 0);
    mock_advance_to(m.now_us + 10000000);
    CHECK_EQ(m.updates, 3);
    CHECK_EQ(s_ble.last_read_us, last_read); /* Internal NONE never extends idle. */
    for (unsigned int i = 0; i < m.sent; ++i) {
        CHECK_EQ(m.sent_connections[i], 7);
        CHECK_EQ(m.frames[i][11], 0);
    }
    return 0;
}
static int test_notify_permanent_filtered_and_success(void)
{
    mock_connected(7);
    mock_subscribed(7, 42, true);
    mock_tx(7, BLE_HS_ENOMEM, 43, false);
    mock_tx(7, BLE_HS_ENOMEM, 42, true);
    CHECK_EQ(s_ble.notify_failures, 0);
    mock_tx(8, BLE_HS_ENOMEM, 42, false);
    CHECK_EQ(m.reset_count, 0);
    mock_tx(7, BLE_HS_EINVAL, 42, false);
    CHECK_EQ(m.reset_count, 0);
    mock_tx(7, BLE_HS_ENOMEM, 42, false);
    CHECK(s_notify_retry.armed);
    int64_t due = s_notify_retry_due_us;
    mock_tx(7, 0, 42, false);
    CHECK_EQ(s_notify_retry_due_us, 0);
    CHECK(!s_notify_retry.armed);
    mock_advance_to(due);
    CHECK_EQ(m.updates, 0);
    return 0;
}
static int test_notify_unsubscribed_disconnected_guards(void)
{
    mock_connected(7);
    mock_snapshot(1);
    on_publish(NULL);
    mock_tx(7, BLE_HS_ENOMEM, 42, false);
    CHECK_EQ(m.updates, 0);
    CHECK_EQ(m.reset_count, 0);
    mock_subscribed(8, 42, true);
    mock_subscribed(7, 43, true);
    CHECK(!s_ble.subscribed);
    mock_subscribed(7, 42, true);
    mock_tx(7, BLE_HS_ENOMEM, 42, false);
    int64_t due = s_notify_retry_due_us;
    mock_subscribed(7, 42, false);
    mock_advance_to(due);
    on_publish(NULL);
    CHECK_EQ(m.updates, 0);
    mock_subscribed(7, 42, true);
    mock_tx(7, BLE_HS_ENOMEM, 42, false);
    due = s_notify_retry_due_us;
    mock_disconnected(7);
    CHECK(!s_ble.subscribed);
    CHECK_EQ(s_ble.last_read_us, 0);
    mock_advance_to(due);
    on_publish(NULL);
    mock_tx(7, BLE_HS_ENOMEM, 42, false);
    CHECK_EQ(m.updates, 0);
    CHECK_EQ(s_notify_retry_due_us, 0);
    return 0;
}
static int test_notify_rechecks_sync_and_termination(void)
{
    for (unsigned int guard = 0; guard < 4; ++guard) {
        mock_reset();
        mock_connected(7);
        mock_subscribed(7, 42, true);
        mock_tx(7, BLE_HS_ENOMEM, 42, false);
        int64_t due = s_notify_retry_due_us;
        if (guard == 0) s_ble.synced = false;
        if (guard == 1) m.hs_synced = false;
        if (guard == 2) s_ble.terminating = true;
        if (guard == 3) s_ble.conn_handle = BLE_HS_CONN_HANDLE_NONE;
        mock_advance_to(due);
        CHECK_EQ(m.updates, 0);
        CHECK_EQ(s_ble.notify_retries, 0);
        on_publish(NULL);
        CHECK_EQ(m.updates, 0);
    }
    return 0;
}
static int test_notify_canceled_queued_events(void)
{
    for (unsigned int cancellation = 0; cancellation < 3; ++cancellation) {
        mock_reset();
        mock_connected(7);
        mock_subscribed(7, 42, true);
        mock_tx(7, BLE_HS_ENOMEM, 42, false);
        m.now_us = s_notify_retry_due_us;
        mock_expire_callout(&s_notify_retry);
        CHECK_EQ(m.queue.count, 1);
        if (cancellation == 0) mock_subscribed(7, 42, false);
        if (cancellation == 1) mock_disconnected(7);
        if (cancellation == 2) {
            m.hs_synced = false;
            on_ble_reset(123);
            CHECK(!s_ble.subscribed);
            CHECK(!s_ble.terminating);
            CHECK_EQ(s_ble.conn_handle, BLE_HS_CONN_HANDLE_NONE);
        }
        mock_dispatch();
        CHECK_EQ(m.updates, 0);
        CHECK_EQ(s_notify_retry_due_us, 0);
        CHECK_EQ(s_notify_attempts, 0);
    }
    return 0;
}
static int test_notify_new_publication_supersedes_retry(void)
{
    mock_connected(7);
    mock_subscribed(7, 42, true);
    mock_snapshot(1);
    on_publish(NULL);
    mock_tx(7, BLE_HS_ENOMEM, 42, false);
    m.now_us = s_notify_retry_due_us;
    mock_expire_callout(&s_notify_retry);
    mock_snapshot(2);
    on_publish(NULL);
    CHECK_EQ(m.updates, 2);
    CHECK_EQ(m.frames[1][2], 2);
    CHECK_EQ(s_notify_attempts, 0);
    mock_tx(7, BLE_HS_ENOMEM, 42, false);
    int64_t new_due = s_notify_retry_due_us;
    mock_dispatch(); /* Obsolete event must not send before the new deadline. */
    CHECK_EQ(m.updates, 2);
    CHECK_EQ(s_notify_retry_due_us, new_due);
    mock_snapshot(3);
    mock_advance_to(new_due);
    CHECK_EQ(m.updates, 3);
    CHECK_EQ(m.frames[2][2], 3);
    return 0;
}
static int test_notify_allocation_failure_bounded(void)
{
    mock_connected(7);
    mock_subscribed(7, 42, true);
    m.allocation_failures = 10;
    on_publish(NULL);
    CHECK_EQ(m.updates, 1);
    mock_advance_to(s_notify_retry_due_us);
    mock_advance_to(s_notify_retry_due_us);
    CHECK_EQ(m.updates, 3);
    CHECK_EQ(m.sent, 0);
    CHECK_EQ(s_ble.notify_failures, 3);
    CHECK_EQ(s_ble.notify_retries, 2);
    CHECK_EQ(s_notify_retry_due_us, 0);
    CHECK(!s_notify_retry.armed);
    m.allocation_failures = 0;
    mock_snapshot(55);
    on_publish(NULL); /* Next publication gets a fresh retry budget. */
    CHECK_EQ(m.sent, 1);
    CHECK_EQ(m.frames[0][2], 55);
    CHECK_EQ(s_notify_attempts, 0);
    return 0;
}
static int test_idle_boundary_releases(void)
{
    CHECK_EQ(CONNECTION_IDLE_US, 120000000);
    mock_connected(7);
    int64_t connected_at = m.now_us;
    m.now_us = connected_at + 119999999;
    on_publish(NULL);
    CHECK_EQ(m.calls[OP_TERMINATE], 0);
    struct os_mbuf om = { 0 };
    CHECK_EQ(mock_read(BLE_HS_CONN_HANDLE_NONE, &om), 0);
    CHECK_EQ(s_ble.last_read_us, connected_at);
    m.now_us = connected_at + 120000000;
    on_publish(NULL);
    CHECK_EQ(m.calls[OP_TERMINATE], 1);
    CHECK_EQ(m.terminated_handle, 7);
    CHECK_EQ(m.terminate_reason, BLE_ERR_REM_USER_CONN_TERM);
    CHECK(s_ble.terminating);
    on_publish(NULL);
    CHECK_EQ(m.calls[OP_TERMINATE], 1);
    CHECK_EQ(m.updates, 0);
    mock_disconnected(7);
    CHECK_EQ(s_ble.conn_handle, BLE_HS_CONN_HANDLE_NONE);
    CHECK(!s_ble.terminating);
    CHECK(s_ble.advertising);
    return 0;
}
static int test_idle_regular_read_retained(void)
{
    mock_connected(7);
    for (unsigned int i = 0; i < 3; ++i) {
        m.now_us += 119000000;
        on_publish(NULL);
        CHECK_EQ(m.calls[OP_TERMINATE], 0);
        struct os_mbuf om = { 0 };
        CHECK_EQ(mock_read(7, &om), 0);
    }
    m.now_us += 119999999;
    on_publish(NULL);
    CHECK_EQ(m.calls[OP_TERMINATE], 0);
    ++m.now_us;
    on_publish(NULL);
    CHECK_EQ(m.calls[OP_TERMINATE], 1);
    return 0;
}
static int test_idle_subscribed_retained(void)
{
    mock_connected(7);
    mock_subscribed(7, 42, true);
    m.now_us += INT64_C(600000000);
    on_publish(NULL);
    CHECK_EQ(m.calls[OP_TERMINATE], 0);
    CHECK(!s_ble.terminating);
    CHECK_EQ(m.updates, 1);
    mock_subscribed(7, 42, false);
    CHECK_EQ(s_ble.last_read_us, m.now_us); /* Fresh grace after unsubscribe. */
    on_publish(NULL);
    CHECK_EQ(m.calls[OP_TERMINATE], 0);
    m.now_us += CONNECTION_IDLE_US - 1;
    on_publish(NULL);
    CHECK_EQ(m.calls[OP_TERMINATE], 0);
    ++m.now_us;
    on_publish(NULL);
    CHECK_EQ(m.calls[OP_TERMINATE], 1);
    CHECK_EQ(m.updates, 1);
    return 0;
}
static int test_idle_terminate_failure_and_sync_guards(void)
{
    mock_connected(7);
    m.now_us += CONNECTION_IDLE_US;
    s_ble.synced = false;
    check_idle_connection();
    CHECK_EQ(m.calls[OP_TERMINATE], 0);
    s_ble.synced = true;
    m.hs_synced = false;
    check_idle_connection();
    CHECK_EQ(m.calls[OP_TERMINATE], 0);
    m.hs_synced = true;
    m.result[OP_TERMINATE] = BLE_HS_EBUSY;
    check_idle_connection();
    CHECK_EQ(m.calls[OP_TERMINATE], 1);
    CHECK(!s_ble.terminating);
    m.result[OP_TERMINATE] = 0;
    check_idle_connection();
    CHECK_EQ(m.calls[OP_TERMINATE], 2);
    CHECK(s_ble.terminating);
    return 0;
}
static int test_partial_initialization_fail_closed(void)
{
    for (unsigned int failure = 1; failure <= 3; ++failure) {
        mock_prepare_app();
        m.callout_init_fail_at = failure;
        CHECK_EQ(mock_run_app(), 0);
        CHECK_EQ(m.callout_init_calls, failure);
        CHECK_EQ(m.event_init_calls, 0);
        CHECK_EQ(m.gap_inits, 0);
        CHECK_EQ(m.host_starts, 0);
        CHECK_EQ(m.calls[OP_WDT_ADD], 0);
        CHECK_EQ(m.samples, 0);
        CHECK_EQ(s_adv_retry.initialized, failure >= 2);
        CHECK_EQ(s_notify_retry.initialized, failure >= 3);
        CHECK(!s_ota_reboot.initialized);
    }
    const enum mock_op stages[] = { OP_NAME, OP_COUNT_CFG, OP_ADD_SVCS };
    for (unsigned int i = 0; i < sizeof(stages) / sizeof(stages[0]); ++i) {
        mock_prepare_app();
        m.result[stages[i]] = BLE_HS_ENOMEM;
        CHECK_EQ(mock_run_app(), 0);
        CHECK_EQ(m.callout_init_calls, 3);
        CHECK_EQ(m.event_init_calls, 1);
        CHECK_EQ(m.calls[OP_NAME], 1);
        CHECK_EQ(m.calls[OP_COUNT_CFG], i >= 1 ? 1 : 0);
        CHECK_EQ(m.calls[OP_ADD_SVCS], i >= 2 ? 1 : 0);
        CHECK_EQ(m.host_starts, 0);
        CHECK_EQ(m.calls[OP_WDT_ADD], 0);
        CHECK_EQ(m.samples, 0);
        CHECK(!s_adv_retry.armed);
        CHECK(!s_notify_retry.armed);
    }
    /* Fail-closed startup is covered; resource teardown is not. */
    return 0;
}
static int test_sdk_checked_failures(void)
{
    mock_prepare_app();
    m.result[OP_NIMBLE_INIT] = -23;
    CHECK_EQ(mock_run_app(), APP_EXIT_ERROR);
    CHECK_EQ(m.esp_check_error, -23);
    CHECK_EQ(m.callout_init_calls, 0);
    CHECK_EQ(m.host_starts, 0);
    mock_prepare_app();
    m.result[OP_WDT_ADD] = -24;
    CHECK_EQ(mock_run_app(), APP_EXIT_ERROR);
    CHECK_EQ(m.esp_check_error, -24);
    CHECK_EQ(m.host_starts, 1);
    CHECK_EQ(m.samples, 0);
    mock_prepare_app();
    m.result[OP_WDT_RESET] = -25;
    CHECK_EQ(mock_run_app(), APP_EXIT_ERROR);
    CHECK_EQ(m.esp_check_error, -25);
    CHECK_EQ(m.samples, 1);
    CHECK_EQ(m.delays, 0);
    return 0;
}
static int test_missed_deadline_drops_catchup(void)
{
    const int64_t durations[] = { 1000000, 2500000 };
    for (unsigned int i = 0; i < sizeof(durations) / sizeof(durations[0]); ++i) {
        mock_prepare_app();
        m.app_sample_limit = 3;
        m.sample_duration_us = durations[i];
        CHECK_EQ(mock_run_app(), APP_EXIT_LOOP);
        CHECK_EQ(m.samples, 3);
        CHECK_EQ(m.delays, 3);
        CHECK_EQ(m.calls[OP_WDT_RESET], 3);
        for (unsigned int j = 0; j < 3; ++j) {
            CHECK_EQ(m.delay_bases[j], (m.sample_starts[j] + durations[i]) / 1000);
            CHECK_EQ(m.delay_targets[j], m.delay_bases[j] + 1000);
            if (j != 0)
                CHECK_EQ(m.sample_starts[j] - m.sample_starts[j - 1], durations[i] + 1000000);
        }
    }
    return 0;
}
static int test_normal_sampling_cadence(void)
{
    mock_prepare_app();
    m.app_sample_limit = 6;
    m.sample_duration_us = 10000;
    CHECK_EQ(mock_run_app(), APP_EXIT_LOOP);
    CHECK_EQ(m.samples, 6);
    CHECK_EQ(m.sensor_reads, 2);
    CHECK_EQ(m.published_count, 2);
    for (unsigned int i = 1; i < 6; ++i)
        CHECK_EQ(m.sample_starts[i] - m.sample_starts[i - 1], 1000000);
    return 0;
}

static int mock_control_write(const uint8_t *data, uint16_t len)
{
    struct os_mbuf om = { 0 };
    if (len) memcpy(om.data, data, len);
    om.len = len;
    struct ble_gatt_access_ctxt ctx = { BLE_GATT_ACCESS_OP_WRITE_CHR, &om };
    return air_control_access(7, 0, &ctx, NULL);
}

/* ---- OTA test helpers ---- */
static int mock_ota_control_write(const uint8_t *data, uint16_t len)
{
    struct os_mbuf om = { 0 };
    if (len) memcpy(om.data, data, len);
    om.len = len;
    struct ble_gatt_access_ctxt ctx = { BLE_GATT_ACCESS_OP_WRITE_CHR, &om };
    return ota_control_access(7, 0, &ctx, NULL);
}
static int mock_ota_data_write(const uint8_t *data, uint16_t len)
{
    struct os_mbuf om = { 0 };
    if (len) memcpy(om.data, data, len);
    om.len = len;
    struct ble_gatt_access_ctxt ctx = { BLE_GATT_ACCESS_OP_WRITE_CHR, &om };
    return ota_data_access(7, 0, &ctx, NULL);
}
static int mock_ota_status_read(uint16_t conn, struct os_mbuf *om)
{
    struct ble_gatt_access_ctxt ctx = { BLE_GATT_ACCESS_OP_READ_CHR, om };
    return ota_status_access(conn, s_ota_status_handle, &ctx, NULL);
}
static void mock_sha256(const uint8_t *data, uint32_t len, uint8_t out[32])
{
    psa_hash_operation_t op;
    memset(&op, 0, sizeof(op));
    size_t out_len = 0;
    psa_hash_setup(&op, PSA_ALG_SHA_256);
    psa_hash_update(&op, data, len);
    psa_hash_finish(&op, out, 32, &out_len);
}
static void mock_image(uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; ++i) buf[i] = (uint8_t)(i * 7u + 3u);
}
static int mock_ota_begin(uint32_t size, const uint8_t sha[32])
{
    uint8_t buf[OTA_BEGIN_LEN];
    buf[0] = 0x01;
    buf[1] = (uint8_t)size; buf[2] = (uint8_t)(size >> 8);
    buf[3] = (uint8_t)(size >> 16); buf[4] = (uint8_t)(size >> 24);
    memcpy(buf + 5, sha, 32);
    return mock_ota_control_write(buf, OTA_BEGIN_LEN);
}
static int mock_ota_stream(const uint8_t *image, uint32_t len, uint16_t chunk)
{
    uint32_t off = 0;
    while (off < len) {
        uint16_t n = (uint16_t)(len - off);
        if (n > chunk) n = chunk;
        int rc = mock_ota_data_write(image + off, n);
        if (rc != 0) return rc;
        off += n;
    }
    return 0;
}
static int mock_ota_commit(void)
{
    const uint8_t cmd[] = { 0x02 };
    return mock_ota_control_write(cmd, 1);
}
static int mock_ota_abort(void)
{
    const uint8_t cmd[] = { 0x03 };
    return mock_ota_control_write(cmd, 1);
}
static uint8_t mock_status_field(struct os_mbuf *om, unsigned int index)
{
    return om->data[index];
}
static uint32_t mock_status_received(struct os_mbuf *om)
{
    return (uint32_t)om->data[1] | ((uint32_t)om->data[2] << 8) |
           ((uint32_t)om->data[3] << 16) | ((uint32_t)om->data[4] << 24);
}

static int test_ota_characteristic_definition(void)
{
    const struct ble_gatt_chr_def *ctl = &AIR_CHARACTERISTICS[3];
    const struct ble_gatt_chr_def *dat = &AIR_CHARACTERISTICS[4];
    const struct ble_gatt_chr_def *sta = &AIR_CHARACTERISTICS[5];
    CHECK(ctl->uuid == &OTA_CONTROL.u);
    CHECK(ctl->access_cb == ota_control_access);
    CHECK_EQ(ctl->flags, BLE_GATT_CHR_F_WRITE);
    CHECK(ctl->val_handle == NULL);
    CHECK(dat->uuid == &OTA_DATA.u);
    CHECK(dat->access_cb == ota_data_access);
    CHECK_EQ(dat->flags, BLE_GATT_CHR_F_WRITE);
    CHECK(sta->uuid == &OTA_STATUS.u);
    CHECK(sta->access_cb == ota_status_access);
    CHECK_EQ(sta->flags, BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY);
    CHECK(sta->val_handle == &s_ota_status_handle);
    CHECK(AIR_CHARACTERISTICS[6].uuid == NULL);
    CHECK(AIR_SERVICES[0].uuid == &AIR_SERVICE.u);
    const uint8_t u7[16] = { 0x13,0x22,0x3f,0x17,0xff,0x81,0xa1,0x8c,0x35,0x4e,0x86,0xbb,0xb7,0x6b,0x96,0xc5 };
    const uint8_t u8[16] = { 0x13,0x22,0x3f,0x17,0xff,0x81,0xa1,0x8c,0x35,0x4e,0x86,0xbb,0xb8,0x6b,0x96,0xc5 };
    const uint8_t u9[16] = { 0x13,0x22,0x3f,0x17,0xff,0x81,0xa1,0x8c,0x35,0x4e,0x86,0xbb,0xb9,0x6b,0x96,0xc5 };
    CHECK(memcmp(OTA_CONTROL.value, u7, 16) == 0);
    CHECK(memcmp(OTA_DATA.value, u8, 16) == 0);
    CHECK(memcmp(OTA_STATUS.value, u9, 16) == 0);
    return 0;
}

static int test_ota_sha_mock_vector(void)
{
    uint8_t digest[32];
    mock_sha256((const uint8_t *)"abc", 3, digest);
    const uint8_t abc[32] = {
        0xba,0x78,0x16,0xbf,0x8f,0x01,0xcf,0xea,0x41,0x41,0x40,0xde,0x5d,0xae,0x22,0x23,
        0xb0,0x03,0x61,0xa3,0x96,0x17,0x7a,0x9c,0xb4,0x10,0xff,0x61,0xf2,0x00,0x15,0xad };
    CHECK(memcmp(digest, abc, 32) == 0);
    mock_sha256((const uint8_t *)"", 0, digest);
    const uint8_t empty[32] = {
        0xe3,0xb0,0xc4,0x42,0x98,0xfc,0x1c,0x14,0x9a,0xfb,0xf4,0xc8,0x99,0x6f,0xb9,0x24,
        0x27,0xae,0x41,0xe4,0x64,0x9b,0x93,0x4c,0xa4,0x95,0x99,0x1b,0x78,0x52,0xb8,0x55 };
    CHECK(memcmp(digest, empty, 32) == 0);
    /* Multi-block streaming must equal one-shot. */
    uint8_t big[1000];
    mock_image(big, sizeof(big));
    uint8_t whole[32], streamed[32];
    mock_sha256(big, sizeof(big), whole);
    psa_hash_operation_t op;
    memset(&op, 0, sizeof(op));
    size_t out_len = 0;
    psa_hash_setup(&op, PSA_ALG_SHA_256);
    for (unsigned int i = 0; i < 1000; i += 8) psa_hash_update(&op, big + i, 8);
    psa_hash_finish(&op, streamed, 32, &out_len);
    CHECK(memcmp(whole, streamed, 32) == 0);
    return 0;
}

static int test_ota_begin_validation(void)
{
    mock_connected(7);
    uint8_t sha[32];
    mock_sha256((const uint8_t *)"x", 1, sha);
    const uint8_t empty[] = { 0 };
    CHECK_EQ(mock_ota_control_write(empty, 0), BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    uint8_t short36[36]; memset(short36, 0, sizeof(short36)); short36[0] = 0x01;
    CHECK_EQ(mock_ota_control_write(short36, 36), BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    uint8_t long38[38]; memset(long38, 0, sizeof(long38)); long38[0] = 0x01;
    CHECK_EQ(mock_ota_control_write(long38, 38), BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    /* size 0 -> 0x06, error SIZE */
    CHECK_EQ(mock_ota_begin(0, sha), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    struct os_mbuf om = { 0 };
    CHECK_EQ(mock_ota_status_read(7, &om), 0);
    CHECK_EQ(mock_status_field(&om, 0), OTA_STATE_ERROR);
    CHECK_EQ(mock_status_field(&om, 5), OTA_ERR_SIZE);
    CHECK_EQ(m.ota_begin_calls, 0);
    /* size > capacity -> 0x06 */
    CHECK_EQ(mock_ota_begin(0x180001, sha), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    CHECK_EQ(m.ota_begin_calls, 0);
    /* size == capacity -> accepted, incremental erase, target ota_0 (running ota_1) */
    CHECK_EQ(mock_ota_begin(0x180000, sha), 0);
    CHECK_EQ(m.ota_begin_calls, 1);
    CHECK_EQ(m.ota_begin_size, OTA_WITH_SEQUENTIAL_WRITES);
    CHECK(m.ota_begin_part == &m.partitions[0]);
    CHECK_EQ(s_ota.state, OTA_STATE_RECEIVING);
    /* busy BEGIN -> 0x06, no second session */
    CHECK_EQ(mock_ota_begin(100, sha), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    CHECK_EQ(m.ota_begin_calls, 1);
    CHECK_EQ(mock_ota_abort(), 0);
    /* begin API failure -> 0x0E error OTA_API */
    m.ota_begin_result = -1;
    CHECK_EQ(mock_ota_begin(100, sha), BLE_ATT_ERR_UNLIKELY);
    om.len = 0;
    CHECK_EQ(mock_ota_status_read(7, &om), 0);
    CHECK_EQ(mock_status_field(&om, 5), OTA_ERR_OTA_API);
    m.ota_begin_result = 0;
    /* unknown command -> 0x06; read op -> 0x02 */
    const uint8_t unk[] = { 0x04 };
    CHECK_EQ(mock_ota_control_write(unk, 1), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    struct os_mbuf rom = { 0 };
    struct ble_gatt_access_ctxt rctx = { BLE_GATT_ACCESS_OP_READ_CHR, &rom };
    CHECK_EQ(ota_control_access(7, 0, &rctx, NULL), BLE_ATT_ERR_READ_NOT_PERMITTED);
    return 0;
}

static int test_ota_begin_sequential_commit_declared(void)
{
    mock_connected(7);
    s_ota_nvs_ready = true;
    uint8_t image[5000], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    /* BEGIN passes the incremental-erase sentinel: not OTA_SIZE_UNKNOWN (which would
     * pre-erase the whole partition) and not the declared size. */
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(m.ota_begin_size, OTA_WITH_SEQUENTIAL_WRITES);
    CHECK(m.ota_begin_size != OTA_SIZE_UNKNOWN);
    CHECK(m.ota_begin_size != sizeof(image));
    /* Declared size is retained for COMMIT even though it no longer drives erase. */
    CHECK_EQ(s_ota.declared, sizeof(image));
    /* Short stream: COMMIT rejects on declared size, independent of erase mode. */
    CHECK_EQ(mock_ota_stream(image, sizeof(image) - 1, 253), 0);
    CHECK_EQ(mock_ota_commit(), BLE_ATT_ERR_UNLIKELY);
    CHECK_EQ(s_ota.last_error, OTA_ERR_SIZE);
    CHECK_EQ(m.ota_boot_calls, 0);
    /* Fresh BEGIN from ERROR still uses sequential erase and keeps the declared size;
     * a full stream now commits successfully. */
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(m.ota_begin_size, OTA_WITH_SEQUENTIAL_WRITES);
    CHECK_EQ(s_ota.declared, sizeof(image));
    CHECK_EQ(mock_ota_stream(image, sizeof(image), 253), 0);
    CHECK_EQ(mock_ota_commit(), 0);
    CHECK_EQ(s_ota.state, OTA_STATE_REBOOTING);
    CHECK_EQ(m.ota_written, sizeof(image));
    CHECK_EQ(m.ota_boot_calls, 1);
    return 0;
}

static int test_ota_data_flow(void)
{
    mock_connected(7);
    uint8_t image[600], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    /* data without session -> 0x06 */
    CHECK_EQ(mock_ota_data_write(image, 10), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    /* empty data -> 0x0D */
    CHECK_EQ(mock_ota_data_write(image, 0), BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    CHECK_EQ(mock_ota_stream(image, sizeof(image), 253), 0);
    CHECK_EQ(s_ota.received, 600);
    CHECK_EQ(m.ota_written, 600);
    CHECK(memcmp(m.ota_image, image, 600) == 0);
    struct os_mbuf om = { 0 };
    CHECK_EQ(mock_ota_status_read(7, &om), 0);
    CHECK_EQ(mock_status_received(&om), 600);
    CHECK_EQ(mock_status_field(&om, 0), OTA_STATE_RECEIVING);
    CHECK_EQ(mock_status_field(&om, 6), 0);
    CHECK_EQ(mock_status_field(&om, 7), 0);
    /* overflow beyond declared -> 0x06, received unchanged */
    CHECK_EQ(mock_ota_data_write(image, 1), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    CHECK_EQ(s_ota.received, 600);
    CHECK_EQ(mock_ota_abort(), 0);
    /* flash write failure aborts session */
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    m.ota_write_calls = 0;
    m.ota_abort_calls = 0;
    m.ota_write_fail_at = 2;
    CHECK_EQ(mock_ota_data_write(image, 253), 0);
    CHECK_EQ(mock_ota_data_write(image, 253), BLE_ATT_ERR_UNLIKELY);
    CHECK_EQ(s_ota.state, OTA_STATE_ERROR);
    CHECK_EQ(s_ota.last_error, OTA_ERR_FLASH);
    CHECK_EQ(m.ota_abort_calls, 1);
    m.ota_write_fail_at = 0;
    CHECK_EQ(mock_ota_data_write(image, 10), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    /* read op on data -> 0x02 */
    struct os_mbuf rom = { 0 };
    struct ble_gatt_access_ctxt rctx = { BLE_GATT_ACCESS_OP_READ_CHR, &rom };
    CHECK_EQ(ota_data_access(7, 0, &rctx, NULL), BLE_ATT_ERR_READ_NOT_PERMITTED);
    return 0;
}

static int test_ota_progress_notify(void)
{
    mock_connected(7);
    mock_subscribed(7, s_ota_status_handle, true);
    static uint8_t image[40000];
    uint8_t sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    unsigned int after_begin = m.ota_status_updates;
    CHECK_EQ(after_begin, 1); /* state change notify */
    CHECK_EQ(mock_ota_stream(image, sizeof(image), 253), 0);
    /* progress notifies at each 16 KiB boundary */
    CHECK(m.ota_status_updates >= after_begin + 2);
    bool saw_progress = false;
    for (unsigned int i = 0; i < m.ota_status_updates; ++i) {
        CHECK_EQ(m.ota_status_frames[i][6], 0);
        CHECK_EQ(m.ota_status_frames[i][7], 0);
        uint32_t rec = (uint32_t)m.ota_status_frames[i][1] | ((uint32_t)m.ota_status_frames[i][2] << 8) |
                       ((uint32_t)m.ota_status_frames[i][3] << 16) | ((uint32_t)m.ota_status_frames[i][4] << 24);
        if (rec >= 32768 && m.ota_status_frames[i][0] == OTA_STATE_RECEIVING) saw_progress = true;
    }
    CHECK(saw_progress);
    /* unsubscribed client gets no notify */
    mock_subscribed(7, s_ota_status_handle, false);
    unsigned int before = m.ota_status_updates;
    CHECK_EQ(mock_ota_abort(), 0);
    CHECK_EQ(m.ota_status_updates, before);
    return 0;
}

static int test_ota_commit_success(void)
{
    mock_connected(7);
    s_ota_nvs_ready = true;
    uint8_t image[1000], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(mock_ota_stream(image, sizeof(image), 253), 0);
    CHECK_EQ(mock_ota_commit(), 0);
    CHECK_EQ(s_ota.state, OTA_STATE_REBOOTING);
    CHECK_EQ(s_ota.last_error, OTA_ERR_NONE);
    CHECK_EQ(m.ota_end_calls, 1);
    CHECK_EQ(m.ota_boot_calls, 1);
    CHECK(m.ota_boot_part == &m.partitions[0]);
    CHECK_EQ(m.ota_abort_calls, 0);
    CHECK_EQ(m.ota_written, 1000);
    CHECK(memcmp(m.ota_image, image, 1000) == 0);
    CHECK_EQ(mock_nvs_value("ota_pending", 0), 1);
    CHECK_EQ(mock_nvs_value("ota_tries", 99), 0);
    /* reboot scheduled 2 s out, not immediate */
    CHECK_EQ(m.restarts, 0);
    bool armed = false;
    for (unsigned int i = 0; i < m.reset_count; ++i)
        if (m.reset_callouts[i] == &s_ota_reboot && m.reset_delays[i] == 2000) armed = true;
    CHECK(armed);
    mock_advance_to(m.now_us + 1999000);
    CHECK_EQ(m.restarts, 0);
    mock_advance_to(m.now_us + 1000);
    CHECK_EQ(m.restarts, 1);
    return 0;
}

static int test_ota_commit_sha_mismatch(void)
{
    mock_connected(7);
    s_ota_nvs_ready = true;
    uint8_t image[512], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    sha[0] ^= 0xff;
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(mock_ota_stream(image, sizeof(image), 253), 0);
    CHECK_EQ(mock_ota_commit(), BLE_ATT_ERR_UNLIKELY);
    CHECK_EQ(s_ota.state, OTA_STATE_ERROR);
    CHECK_EQ(s_ota.last_error, OTA_ERR_SHA);
    CHECK_EQ(m.ota_abort_calls, 1);
    CHECK_EQ(m.ota_boot_calls, 0);
    CHECK_EQ(m.ota_end_calls, 0);
    CHECK_EQ(mock_nvs_value("ota_pending", 0), 0);
    CHECK_EQ(m.restarts, 0);
    return 0;
}

static int test_ota_commit_size_mismatch(void)
{
    mock_connected(7);
    s_ota_nvs_ready = true;
    uint8_t image[1000], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    /* commit in idle -> 0x06 */
    CHECK_EQ(mock_ota_commit(), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(mock_ota_stream(image, 500, 253), 0);
    CHECK_EQ(mock_ota_commit(), BLE_ATT_ERR_UNLIKELY);
    CHECK_EQ(s_ota.last_error, OTA_ERR_SIZE);
    CHECK_EQ(s_ota.state, OTA_STATE_ERROR);
    CHECK_EQ(m.ota_abort_calls, 1);
    CHECK_EQ(m.ota_boot_calls, 0);
    /* commit length != 1 -> 0x0D */
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    const uint8_t bad[] = { 0x02, 0x00 };
    CHECK_EQ(mock_ota_control_write(bad, 2), BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    return 0;
}

static int test_ota_commit_end_failure(void)
{
    mock_connected(7);
    s_ota_nvs_ready = true;
    uint8_t image[300], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(mock_ota_stream(image, sizeof(image), 253), 0);
    m.ota_end_result = -1;
    CHECK_EQ(mock_ota_commit(), BLE_ATT_ERR_UNLIKELY);
    CHECK_EQ(s_ota.last_error, OTA_ERR_OTA_API);
    CHECK_EQ(s_ota.state, OTA_STATE_ERROR);
    CHECK_EQ(m.ota_end_calls, 1);
    CHECK_EQ(m.ota_boot_calls, 0);
    /* esp_ota_end consumes the handle even on failure: no abort call */
    CHECK_EQ(m.ota_abort_calls, 0);
    return 0;
}

static int test_ota_commit_boot_failure(void)
{
    mock_connected(7);
    s_ota_nvs_ready = true;
    uint8_t image[300], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(mock_ota_stream(image, sizeof(image), 253), 0);
    m.ota_boot_result = -1;
    CHECK_EQ(mock_ota_commit(), BLE_ATT_ERR_UNLIKELY);
    CHECK_EQ(s_ota.last_error, OTA_ERR_OTA_API);
    CHECK_EQ(m.ota_end_calls, 1);
    CHECK_EQ(m.ota_boot_calls, 1);
    CHECK_EQ(mock_nvs_value("ota_pending", 0), 0);
    return 0;
}

static int test_ota_commit_nvs_failure(void)
{
    mock_connected(7);
    uint8_t image[300], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    /* NVS not ready -> commit rejected before boot switch */
    s_ota_nvs_ready = false;
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(mock_ota_stream(image, sizeof(image), 253), 0);
    CHECK_EQ(mock_ota_commit(), BLE_ATT_ERR_UNLIKELY);
    CHECK_EQ(s_ota.last_error, OTA_ERR_FLASH);
    CHECK_EQ(m.ota_boot_calls, 0);
    /* NVS commit failure after boot switch -> revert boot to running */
    s_ota_nvs_ready = true;
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(mock_ota_stream(image, sizeof(image), 253), 0);
    m.nvs_commit_result = -1;
    CHECK_EQ(mock_ota_commit(), BLE_ATT_ERR_UNLIKELY);
    CHECK_EQ(s_ota.last_error, OTA_ERR_FLASH);
    CHECK_EQ(s_ota.state, OTA_STATE_ERROR);
    CHECK_EQ(m.ota_boot_calls, 2);
    CHECK(m.ota_boot_part == &m.partitions[m.running_slot]);
    CHECK_EQ(m.restarts, 0);
    return 0;
}

static int test_ota_abort_command(void)
{
    mock_connected(7);
    uint8_t image[400], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    /* abort in idle -> 0x06 */
    CHECK_EQ(mock_ota_abort(), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(mock_ota_stream(image, 100, 253), 0);
    CHECK_EQ(mock_ota_abort(), 0);
    CHECK_EQ(s_ota.state, OTA_STATE_IDLE);
    CHECK_EQ(s_ota.last_error, OTA_ERR_ABORTED);
    CHECK_EQ(m.ota_abort_calls, 1);
    CHECK_EQ(m.ota_boot_calls, 0);
    /* data after abort -> 0x06 */
    CHECK_EQ(mock_ota_data_write(image, 10), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    /* abort length != 1 -> 0x0D */
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    const uint8_t bad[] = { 0x03, 0x00 };
    CHECK_EQ(mock_ota_control_write(bad, 2), BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    CHECK_EQ(mock_ota_abort(), 0);
    return 0;
}

static int test_ota_disconnect_aborts(void)
{
    mock_connected(7);
    uint8_t image[400], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(mock_ota_stream(image, 100, 253), 0);
    mock_disconnected(7);
    CHECK_EQ(s_ota.state, OTA_STATE_IDLE);
    CHECK_EQ(s_ota.last_error, OTA_ERR_ABORTED);
    CHECK_EQ(m.ota_abort_calls, 1);
    /* host reset also aborts a receiving session */
    mock_connected(7);
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    on_ble_reset(0);
    CHECK_EQ(s_ota.state, OTA_STATE_IDLE);
    CHECK_EQ(m.ota_abort_calls, 2);
    /* disconnect after commit must NOT cancel the reboot */
    s_ota_nvs_ready = true;
    mock_connected(7);
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(mock_ota_stream(image, sizeof(image), 253), 0);
    CHECK_EQ(mock_ota_commit(), 0);
    unsigned int aborts = m.ota_abort_calls;
    mock_disconnected(7);
    CHECK_EQ(m.ota_abort_calls, aborts);
    CHECK_EQ(s_ota.state, OTA_STATE_REBOOTING);
    mock_advance_to(m.now_us + 2000000);
    CHECK_EQ(m.restarts, 1);
    return 0;
}

static int test_ota_status_read(void)
{
    mock_connected(7);
    struct os_mbuf om = { 0 };
    CHECK_EQ(mock_ota_status_read(7, &om), 0);
    CHECK_EQ(om.len, OTA_STATUS_LEN);
    CHECK_EQ(mock_status_field(&om, 0), OTA_STATE_IDLE);
    CHECK_EQ(mock_status_received(&om), 0);
    CHECK_EQ(mock_status_field(&om, 5), OTA_ERR_NONE);
    /* write op on status -> 0x03 */
    struct os_mbuf wom = { 0 };
    struct ble_gatt_access_ctxt wctx = { BLE_GATT_ACCESS_OP_WRITE_CHR, &wom };
    CHECK_EQ(ota_status_access(7, 0, &wctx, NULL), BLE_ATT_ERR_WRITE_NOT_PERMITTED);
    /* internal NONE read does not keep idle peer alive */
    int64_t last = s_ble.last_read_us;
    m.now_us += 1000;
    om.len = 0;
    CHECK_EQ(mock_ota_status_read(BLE_HS_CONN_HANDLE_NONE, &om), 0);
    CHECK_EQ(s_ble.last_read_us, last);
    om.len = 0;
    CHECK_EQ(mock_ota_status_read(7, &om), 0);
    CHECK_EQ(s_ble.last_read_us, m.now_us);
    return 0;
}

static int test_ota_worker_queue_flow(void)
{
    mock_connected(7);
    s_ota_nvs_ready = true;
    uint8_t image[600], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    unsigned int steps0 = mock_ota_worker_steps;
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    /* BEGIN flash ran in the worker: one enqueue-complete cycle before return. */
    CHECK_EQ(mock_ota_worker_steps, steps0 + 1);
    CHECK_EQ(m.ota_begin_calls, 1);
    CHECK_EQ(s_ota.state, OTA_STATE_RECEIVING);
    /* Each chunk is one queued request completed before the ATT write response. */
    CHECK_EQ(mock_ota_data_write(image, 253), 0);
    CHECK_EQ(mock_ota_worker_steps, steps0 + 2);
    CHECK_EQ(m.ota_written, 253);
    CHECK_EQ(s_ota.received, 253);
    CHECK_EQ(mock_ota_stream(image + 253, sizeof(image) - 253, 253), 0);
    CHECK_EQ(s_ota.received, 600);
    CHECK_EQ(m.ota_written, 600);
    CHECK(memcmp(m.ota_image, image, 600) == 0);
    /* COMMIT completes in the worker before the host arms the reboot callout. */
    unsigned int before_commit = mock_ota_worker_steps;
    CHECK_EQ(mock_ota_commit(), 0);
    CHECK_EQ(mock_ota_worker_steps, before_commit + 1);
    CHECK_EQ(s_ota.state, OTA_STATE_REBOOTING);
    CHECK_EQ(m.ota_end_calls, 1);
    CHECK_EQ(m.ota_boot_calls, 1);
    CHECK_EQ(m.ota_abort_calls, 0);
    return 0;
}

static int test_ota_worker_failure_propagates(void)
{
    mock_connected(7);
    uint8_t image[600], sha[32];
    mock_image(image, sizeof(image));
    mock_sha256(image, sizeof(image), sha);
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    m.ota_write_calls = 0;
    m.ota_abort_calls = 0;
    m.ota_write_fail_at = 2;
    unsigned int steps0 = mock_ota_worker_steps;
    CHECK_EQ(mock_ota_data_write(image, 253), 0);
    /* The failing chunk still completes a worker cycle; the flash error is carried
     * back through the completion signal as ATT 0x0E and the session is aborted. */
    CHECK_EQ(mock_ota_data_write(image, 253), BLE_ATT_ERR_UNLIKELY);
    CHECK_EQ(mock_ota_worker_steps, steps0 + 2);
    CHECK_EQ(s_ota.state, OTA_STATE_ERROR);
    CHECK_EQ(s_ota.last_error, OTA_ERR_FLASH);
    CHECK_EQ(m.ota_abort_calls, 1);
    /* Queue is idle again: a fresh BEGIN enqueues and completes normally. */
    m.ota_write_fail_at = 0;
    CHECK_EQ(mock_ota_begin(sizeof(image), sha), 0);
    CHECK_EQ(s_ota.state, OTA_STATE_RECEIVING);
    CHECK_EQ(mock_ota_abort(), 0);
    CHECK_EQ(s_ota.state, OTA_STATE_IDLE);
    CHECK_EQ(s_ota.last_error, OTA_ERR_ABORTED);
    return 0;
}

static int test_ota_boot_guard_counts(void)
{
    /* pending=1 tries=0 -> increment to 1, no rollback, app runs */
    mock_prepare_app();
    mock_nvs_seed("ota_pending", 1);
    mock_nvs_seed("ota_tries", 0);
    CHECK_EQ(mock_run_app(), APP_EXIT_LOOP);
    CHECK_EQ(mock_nvs_value("ota_tries", 99), 1);
    CHECK_EQ(m.restarts, 0);
    CHECK_EQ(m.ota_boot_calls, 0);
    CHECK(s_ota_confirm_pending);
    /* tries=2 -> 3, still no rollback */
    mock_prepare_app();
    mock_nvs_seed("ota_pending", 1);
    mock_nvs_seed("ota_tries", 2);
    CHECK_EQ(mock_run_app(), APP_EXIT_LOOP);
    CHECK_EQ(mock_nvs_value("ota_tries", 99), 3);
    CHECK_EQ(m.restarts, 0);
    /* tries=3 -> 4 > 3 -> rollback to other slot and restart */
    mock_prepare_app();
    mock_nvs_seed("ota_pending", 1);
    mock_nvs_seed("ota_tries", 3);
    CHECK_EQ(mock_run_app(), APP_EXIT_RESTART);
    CHECK_EQ(mock_nvs_value("ota_tries", 99), 4);
    CHECK_EQ(m.restarts, 1);
    CHECK_EQ(m.ota_boot_calls, 1);
    CHECK(m.ota_boot_part == &m.partitions[0]);
    /* pending=0 -> untouched */
    mock_prepare_app();
    mock_nvs_seed("ota_pending", 0);
    CHECK_EQ(mock_run_app(), APP_EXIT_LOOP);
    CHECK_EQ(m.restarts, 0);
    CHECK(!s_ota_confirm_pending);
    /* NVS init failure -> anti-brick disabled, app still runs */
    mock_prepare_app();
    mock_nvs_seed("ota_pending", 1);
    mock_nvs_seed("ota_tries", 3);
    m.nvs_init_result = -1;
    CHECK_EQ(mock_run_app(), APP_EXIT_LOOP);
    CHECK_EQ(m.restarts, 0);
    CHECK_EQ(m.nvs_open_calls, 0);
    return 0;
}

static int test_ota_health_confirm(void)
{
    /* Healthy throughout: pending cleared only after 120 continuous seconds. */
    mock_reset();
    s_ota_nvs_ready = true;
    s_ota_confirm_pending = true;
    mock_nvs_seed("ota_pending", 1);
    mock_nvs_seed("ota_tries", 2);
    s_ble.synced = true;
    s_ble.advertising = true;
    int64_t base = m.now_us;
    for (int t = 0; t <= 130; ++t) {
        m.now_us = base + (int64_t)t * 1000000;
        if (t % 5 == 0) { ++s_snapshot.sequence; s_snapshot.updated_us = m.now_us; }
        ota_health_tick();
        if (t < 120) CHECK_EQ(mock_nvs_value("ota_pending", 0), 1);
    }
    CHECK_EQ(mock_nvs_value("ota_pending", 1), 0);
    CHECK_EQ(mock_nvs_value("ota_tries", 99), 0);
    CHECK(!s_ota_confirm_pending);

    /* BLE gap resets the window: not confirmed at 130 s, confirmed at 181 s. */
    mock_reset();
    s_ota_nvs_ready = true;
    s_ota_confirm_pending = true;
    mock_nvs_seed("ota_pending", 1);
    s_ble.synced = true;
    base = m.now_us;
    for (int t = 0; t <= 185; ++t) {
        m.now_us = base + (int64_t)t * 1000000;
        s_ble.advertising = !(t >= 50 && t < 60);
        if (t % 5 == 0) { ++s_snapshot.sequence; s_snapshot.updated_us = m.now_us; }
        ota_health_tick();
        if (t <= 130) CHECK_EQ(mock_nvs_value("ota_pending", 0), 1);
    }
    CHECK_EQ(mock_nvs_value("ota_pending", 1), 0);

    /* Stale frames (no new sequence) reset the window even with BLE up. */
    mock_reset();
    s_ota_nvs_ready = true;
    s_ota_confirm_pending = true;
    mock_nvs_seed("ota_pending", 1);
    s_ble.synced = true;
    s_ble.advertising = true;
    base = m.now_us;
    for (int t = 0; t <= 200; ++t) {
        m.now_us = base + (int64_t)t * 1000000;
        if (t < 50 && t % 5 == 0) { ++s_snapshot.sequence; s_snapshot.updated_us = m.now_us; }
        ota_health_tick();
        CHECK_EQ(mock_nvs_value("ota_pending", 0), 1);
    }
    CHECK(s_ota_confirm_pending);
    return 0;
}

static int test_control_characteristic_definition(void)
{
    const struct ble_gatt_chr_def *chr = &AIR_CHARACTERISTICS[2];
    CHECK(chr->uuid == &AIR_CONTROL.u);
    CHECK(chr->access_cb == air_control_access);
    CHECK_EQ(chr->flags, BLE_GATT_CHR_F_WRITE);
    CHECK(chr->val_handle == NULL);
    CHECK(AIR_CHARACTERISTICS[6].uuid == NULL);
    const uint8_t expect_uuid[16] = {
        0x13, 0x22, 0x3f, 0x17, 0xff, 0x81, 0xa1, 0x8c,
        0x35, 0x4e, 0x86, 0xbb, 0xb6, 0x6b, 0x96, 0xc5 };
    CHECK(memcmp(AIR_CONTROL.value, expect_uuid, 16) == 0);
    CHECK(AIR_CHARACTERISTICS[0].flags == (BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY));
    CHECK_EQ(AIR_CHARACTERISTICS[1].flags, BLE_GATT_CHR_F_READ);
    return 0;
}
static int test_control_calibrate_command(void)
{
    mock_connected(7);
    const uint8_t cmd[] = { 0x01 };
    m.cal_result = DAIKIN_CAL_OK;
    CHECK_EQ(mock_control_write(cmd, 1), 0);
    m.cal_result = DAIKIN_CAL_WARMUP;
    CHECK_EQ(mock_control_write(cmd, 1), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    m.cal_result = DAIKIN_CAL_TRANSPORT;
    CHECK_EQ(mock_control_write(cmd, 1), BLE_ATT_ERR_UNLIKELY);
    m.cal_result = DAIKIN_CAL_RESPONSE;
    CHECK_EQ(mock_control_write(cmd, 1), BLE_ATT_ERR_UNLIKELY);
    CHECK_EQ(m.cal_calls, 4);
    return 0;
}
static int test_control_offset_command(void)
{
    mock_connected(7);
    const uint8_t set75[] = { 0x02, 0x4b, 0x00 };
    CHECK_EQ(mock_control_write(set75, 3), 0);
    CHECK_EQ(m.offset_last, 75);
    CHECK_EQ(daikin_sensors_get_temp_offset(), 75);
    const uint8_t set0[] = { 0x02, 0x00, 0x00 };
    CHECK_EQ(mock_control_write(set0, 3), 0);
    CHECK_EQ(daikin_sensors_get_temp_offset(), 0);
    const uint8_t set100[] = { 0x02, 0x64, 0x00 };
    CHECK_EQ(mock_control_write(set100, 3), 0);
    CHECK_EQ(daikin_sensors_get_temp_offset(), 100);
    const uint8_t set101[] = { 0x02, 0x65, 0x00 };
    CHECK_EQ(mock_control_write(set101, 3), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    const uint8_t setneg[] = { 0x02, 0xff, 0xff };
    CHECK_EQ(mock_control_write(setneg, 3), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    const uint8_t set256[] = { 0x02, 0x00, 0x01 };
    CHECK_EQ(mock_control_write(set256, 3), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    CHECK_EQ(daikin_sensors_get_temp_offset(), 100);
    return 0;
}
static int test_control_invalid_inputs(void)
{
    mock_connected(7);
    const uint8_t empty[] = { 0 };
    CHECK_EQ(mock_control_write(empty, 0), BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    const uint8_t long4[] = { 0x01, 0, 0, 0 };
    CHECK_EQ(mock_control_write(long4, 4), BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    const uint8_t cal2[] = { 0x01, 0x00 };
    CHECK_EQ(mock_control_write(cal2, 2), BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    const uint8_t off2[] = { 0x02, 0x00 };
    CHECK_EQ(mock_control_write(off2, 2), BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    const uint8_t off1[] = { 0x02 };
    CHECK_EQ(mock_control_write(off1, 1), BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN);
    const uint8_t unk3[] = { 0x03 };
    CHECK_EQ(mock_control_write(unk3, 1), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    const uint8_t unk0[] = { 0x00 };
    CHECK_EQ(mock_control_write(unk0, 1), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    struct os_mbuf om = { 0 };
    struct ble_gatt_access_ctxt ctx = { BLE_GATT_ACCESS_OP_READ_CHR, &om };
    CHECK_EQ(air_control_access(7, 0, &ctx, NULL), BLE_ATT_ERR_READ_NOT_PERMITTED);
    CHECK_EQ(m.cal_calls, 0);
    CHECK_EQ(m.offset_calls, 0);
    return 0;
}
static int test_control_offset_persist_failure(void)
{
    mock_connected(7);
    m.offset_result = false;
    const uint8_t set50[] = { 0x02, 0x32, 0x00 };
    CHECK_EQ(mock_control_write(set50, 3), BLE_ATT_ERR_REQ_NOT_SUPPORTED);
    CHECK_EQ(m.offset_calls, 1);
    CHECK_EQ(daikin_sensors_get_temp_offset(), 60);
    return 0;
}

struct test_case { const char *name; int (*run)(void); };
#define TEST(name) { #name, test_##name }
static const struct test_case cases[] = {
    TEST(encode_exact_frame), TEST(encode_invalid_zero), TEST(encode_stale_boundary),
    TEST(encode_stale_preserves_status), TEST(sequence_wrap_runtime),
    TEST(read_only_real_central), TEST(read_resource_and_operation_errors),
    TEST(ab_tvoc_characteristic), TEST(indicator_outputs), TEST(indicator_hysteresis),
    TEST(indicator_validity), TEST(indicator_setup_failure), TEST(indicator_ota_blink),
    TEST(adv_transient_recovery), TEST(adv_exponential_limit), TEST(adv_permanent_no_retry),
    TEST(adv_state_guards), TEST(adv_retry_rechecks_guards), TEST(adv_gap_restart_paths),
    TEST(reset_sync_and_queued_retry), TEST(adv_obsolete_queued_event),
    TEST(callout_schedule_failure), TEST(transient_error_classification),
    TEST(notify_two_retries_latest_snapshot), TEST(notify_permanent_filtered_and_success),
    TEST(notify_unsubscribed_disconnected_guards), TEST(notify_rechecks_sync_and_termination),
    TEST(notify_canceled_queued_events), TEST(notify_new_publication_supersedes_retry),
    TEST(notify_allocation_failure_bounded), TEST(idle_boundary_releases),
    TEST(idle_regular_read_retained), TEST(idle_subscribed_retained),
    TEST(idle_terminate_failure_and_sync_guards), TEST(partial_initialization_fail_closed),
    TEST(sdk_checked_failures), TEST(missed_deadline_drops_catchup), TEST(normal_sampling_cadence),
    TEST(control_characteristic_definition), TEST(control_calibrate_command),
    TEST(control_offset_command), TEST(control_invalid_inputs), TEST(control_offset_persist_failure),
    TEST(ota_characteristic_definition), TEST(ota_sha_mock_vector), TEST(ota_begin_validation),
    TEST(ota_begin_sequential_commit_declared),
    TEST(ota_data_flow), TEST(ota_progress_notify), TEST(ota_commit_success),
    TEST(ota_commit_sha_mismatch), TEST(ota_commit_size_mismatch), TEST(ota_commit_end_failure),
    TEST(ota_commit_boot_failure), TEST(ota_commit_nvs_failure), TEST(ota_abort_command),
    TEST(ota_disconnect_aborts), TEST(ota_status_read), TEST(ota_worker_queue_flow),
    TEST(ota_worker_failure_propagates), TEST(ota_boot_guard_counts),
    TEST(ota_health_confirm)
};
int main(int argc, char **argv)
{
    unsigned int ran = 0, failed = 0;
    for (unsigned int i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        if (argc > 1 && strcmp(argv[1], cases[i].name) != 0) continue;
        mock_reset();
        int rc = cases[i].run();
        if (m.lock_depth != 0 || m.unsafe_sdk_calls != 0) {
            fprintf(stderr, "critical-section imbalance or SDK call under lock\n");
            rc = 1;
        }
        ++ran;
        if (rc != 0) ++failed;
        printf("%s %s\n", rc == 0 ? "PASS" : "FAIL", cases[i].name);
    }
    if (ran == 0) { fprintf(stderr, "unknown C test case\n"); return 2; }
    return failed == 0 ? 0 : 1;
}
'''


# Derive the runner's case names from its C table, never from a Python model of
# firmware behavior. Assertions and execution of production algorithms are C.
CASES = tuple(re.findall(r"TEST\((\w+)\)", C_TESTS.split("static const struct test_case cases[]", 1)[1]))


def locate_compiler(override: str | None = None) -> Path:
    explicit = override or os.environ.get("BLE_HOST_CC") or os.environ.get("CC")
    if explicit:
        candidate = Path(explicit).expanduser()
        if candidate.is_file():
            return candidate.resolve()
        found = shutil.which(explicit)
        if found:
            return Path(found).resolve()
        raise RuntimeError(f"C compiler not found: {explicit!r}; --cc accepts an executable path")

    tools = REPO.parent / "host-test-tools"
    candidates = [tools / "tcc" / "tcc.exe", tools / "tcc.exe", tools / "tcc" / "tcc"]
    if tools.is_dir():
        candidates.extend(sorted(tools.glob("**/tcc.exe")))
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    for name in ("tcc", "clang", "gcc"):
        found = shutil.which(name)
        if found:
            return Path(found).resolve()
    raise RuntimeError(
        f"No native C compiler found. Use --cc PATH or BLE_HOST_CC; "
        f"the independently provisioned shared tool directory is {tools}. "
        "This runner does not install compilers."
    )


class BLEHostRegressionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        compiler = locate_compiler(CC_OVERRIDE)
        cls.build = tempfile.TemporaryDirectory(prefix="daikin-ble-host-")
        cls.addClassCleanup(cls.build.cleanup)
        build_dir = Path(cls.build.name).resolve()
        include_dir = build_dir / "mock-sdk"
        include_dir.mkdir()
        (include_dir / "ble_host_mocks.h").write_text(MOCK_HEADER, encoding="utf-8")

        # Only SDK headers are mocked; production C and sensors.h remain live.
        source = APP_MAIN.read_text(encoding="utf-8")
        for header in re.findall(r'^\s*#include\s+"([^"\n]+)"', source, re.MULTILINE):
            if header == "sensors.h":
                continue
            target = include_dir / header
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text('#include "ble_host_mocks.h"\n', encoding="utf-8")

        tu = build_dir / "ble_host_tests.c"
        production_include = json.dumps(APP_MAIN.as_posix(), ensure_ascii=False)
        tu.write_text(
            '#include "ble_host_mocks.h"\n'
            f"#include {production_include}\n" + C_TESTS,
            encoding="utf-8",
        )
        cls.executable = build_dir / ("ble_host_tests.exe" if os.name == "nt" else "ble_host_tests")
        command = [
            str(compiler), "-std=c99", "-Wall", "-Wextra",
            "-I", str(include_dir), "-I", str(REPO / "main"),
            str(tu), "-o", str(cls.executable),
        ]
        compiled = subprocess.run(command, capture_output=True, text=True, errors="replace", timeout=60)
        if compiled.returncode != 0:
            raise RuntimeError(
                "Native compilation of unchanged app_main.c failed:\n"
                + compiled.stdout + compiled.stderr
            )
        print(
            f"Host C compiler: {compiler}\n"
            "Scope: mocked application runtime, not BLE controller/air-link testing.",
            flush=True,
        )
        if compiled.stderr.strip():
            print(compiled.stderr.strip(), flush=True)

    def run_c_case(self, case: str) -> None:
        result = subprocess.run(
            [str(self.executable), case], capture_output=True, text=True,
            errors="replace", timeout=20,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


def _make_test(case: str):
    def test(self: BLEHostRegressionTests) -> None:
        self.run_c_case(case)
    test.__name__ = f"test_{case}"
    return test


for _case in CASES:
    setattr(BLEHostRegressionTests, f"test_{_case}", _make_test(_case))


def main() -> int:
    global CC_OVERRIDE
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", help="Native C compiler executable (TinyCC, GCC or Clang)")
    parser.add_argument("--case", action="append", choices=CASES, help="Run only this C case; repeatable")
    parser.add_argument("--list", action="store_true", help="List cases without compiling")
    args = parser.parse_args()
    CC_OVERRIDE = args.cc
    if args.list:
        print("\n".join(CASES))
        return 0
    selected = args.case or CASES
    suite = unittest.TestSuite(BLEHostRegressionTests(f"test_{case}") for case in selected)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    raise SystemExit(main())
