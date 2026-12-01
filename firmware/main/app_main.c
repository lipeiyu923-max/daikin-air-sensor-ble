#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "psa/crypto.h"
#include "host/ble_att.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/ble.h"
#include "nimble/nimble_npl.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "sensors.h"

#define AIR_FRAME_VERSION 2
#define AIR_FRAME_SIZE 14
#define AIR_FRAME_STALE (1u << 5)
#define SGP30_PERIOD_MS 1000
#define PUBLISH_EVERY_SAMPLES 5
#define STALE_AFTER_US (3 * PUBLISH_EVERY_SAMPLES * SGP30_PERIOD_MS * 1000)
#define ADV_RETRY_LIMIT 6
#define ADV_RETRY_BASE_MS 250
#define ADV_RETRY_MAX_MS 8000
#define NOTIFY_RETRY_LIMIT 2
#define NOTIFY_RETRY_BASE_MS 250
#define NOTIFY_LOG_INTERVAL_US (10LL * 1000 * 1000)
#define CONNECTION_IDLE_US (120LL * 1000 * 1000)
#define STATUS_INTERVAL_US (60LL * 1000 * 1000)
#define INDICATOR_TICK_US 250000
#define AB_LED_CO2 GPIO_NUM_4
#define AB_LED_TVOC GPIO_NUM_32
#define AB_LED_PM25 GPIO_NUM_33
#define AB_LED_STATUS GPIO_NUM_25

#define OTA_BEGIN_LEN 37
#define OTA_SHA256_LEN 32
#define OTA_STATUS_LEN 8
#define OTA_DATA_SEGMENT 256
#define OTA_PROGRESS_NOTIFY_BYTES 16384
#define OTA_REBOOT_DELAY_MS 2000
#define OTA_HEALTH_CONFIRM_US (120LL * 1000 * 1000)
#define OTA_MAX_BOOT_TRIES 3
#define OTA_WORKER_STACK 4096
#define OTA_WORKER_PRIORITY (configMAX_PRIORITIES - 5)
#define OTA_WORK_DATA_MAX 512

static const char *TAG = "DAIKIN_AIR";
static const char DEVICE_NAME[] = "Daikin Air";

static const ble_uuid128_t AIR_SERVICE = BLE_UUID128_INIT(
    0x13, 0x22, 0x3f, 0x17, 0xff, 0x81, 0xa1, 0x8c,
    0x35, 0x4e, 0x86, 0xbb, 0xb3, 0x6b, 0x96, 0xc5);
static const ble_uuid128_t AIR_READINGS = BLE_UUID128_INIT(
    0x13, 0x22, 0x3f, 0x17, 0xff, 0x81, 0xa1, 0x8c,
    0x35, 0x4e, 0x86, 0xbb, 0xb4, 0x6b, 0x96, 0xc5);
static const ble_uuid128_t AIR_TVOC_AB = BLE_UUID128_INIT(
    0x13, 0x22, 0x3f, 0x17, 0xff, 0x81, 0xa1, 0x8c,
    0x35, 0x4e, 0x86, 0xbb, 0xb5, 0x6b, 0x96, 0xc5);
static const ble_uuid128_t AIR_CONTROL = BLE_UUID128_INIT(
    0x13, 0x22, 0x3f, 0x17, 0xff, 0x81, 0xa1, 0x8c,
    0x35, 0x4e, 0x86, 0xbb, 0xb6, 0x6b, 0x96, 0xc5);
static const ble_uuid128_t OTA_CONTROL = BLE_UUID128_INIT(
    0x13, 0x22, 0x3f, 0x17, 0xff, 0x81, 0xa1, 0x8c,
    0x35, 0x4e, 0x86, 0xbb, 0xb7, 0x6b, 0x96, 0xc5);
static const ble_uuid128_t OTA_DATA = BLE_UUID128_INIT(
    0x13, 0x22, 0x3f, 0x17, 0xff, 0x81, 0xa1, 0x8c,
    0x35, 0x4e, 0x86, 0xbb, 0xb8, 0x6b, 0x96, 0xc5);
static const ble_uuid128_t OTA_STATUS = BLE_UUID128_INIT(
    0x13, 0x22, 0x3f, 0x17, 0xff, 0x81, 0xa1, 0x8c,
    0x35, 0x4e, 0x86, 0xbb, 0xb9, 0x6b, 0x96, 0xc5);

typedef struct {
    daikin_readings_t readings;
    int64_t updated_us;
    uint16_t sequence;
} air_snapshot_t;

static portMUX_TYPE s_snapshot_lock = portMUX_INITIALIZER_UNLOCKED;
static air_snapshot_t s_snapshot = { .readings.flags = DAIKIN_SENS_CO2_WARMUP };
static uint16_t s_readings_handle;
static uint8_t s_addr_type;

typedef struct {
    uint16_t conn_handle;
    bool synced;
    bool advertising;
    bool subscribed;
    bool ota_subscribed;
    bool terminating;
    int64_t last_read_us;
    uint32_t notify_failures;
    uint32_t notify_retries;
} air_ble_state_t;

static portMUX_TYPE s_ble_lock = portMUX_INITIALIZER_UNLOCKED;
static air_ble_state_t s_ble = { .conn_handle = BLE_HS_CONN_HANDLE_NONE };

/* Retry state and BLE calls are confined to the NimBLE host event queue. */
static struct ble_npl_callout s_adv_retry;
static struct ble_npl_callout s_notify_retry;
static struct ble_npl_event s_publish_event;
static bool s_addr_ready;
static unsigned int s_adv_attempts;
static unsigned int s_notify_attempts;
static int64_t s_adv_retry_due_us;
static int64_t s_notify_retry_due_us;
static int64_t s_notify_log_us;

static air_ble_state_t get_ble_state(void)
{
    portENTER_CRITICAL(&s_ble_lock);
    air_ble_state_t state = s_ble;
    portEXIT_CRITICAL(&s_ble_lock);
    return state;
}

static void air_write_le16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8);
}

static void encode_snapshot(uint8_t out[AIR_FRAME_SIZE], const air_snapshot_t *snapshot,
                            int64_t now_us)
{
    const daikin_readings_t *v = &snapshot->readings;
    uint8_t flags = v->flags;
    if (now_us - snapshot->updated_us >= STALE_AFTER_US) {
        flags &= ~(DAIKIN_SENS_TH | DAIKIN_SENS_CO2 | DAIKIN_SENS_PM25 | DAIKIN_SENS_TVOC);
        flags |= AIR_FRAME_STALE;
    }

    out[0] = AIR_FRAME_VERSION;
    out[1] = flags;
    air_write_le16(out + 2, snapshot->sequence);
    air_write_le16(out + 4, flags & DAIKIN_SENS_CO2 ? v->co2_ppm : 0);
    air_write_le16(out + 6, flags & DAIKIN_SENS_PM25 ? v->pm25_ug_m3 : 0);
    air_write_le16(out + 8, flags & DAIKIN_SENS_TH ? (uint16_t)v->temp_x10 : 0);
    out[10] = flags & DAIKIN_SENS_TH ? v->humidity_pct : 0;
    out[11] = 0;
    air_write_le16(out + 12, flags & DAIKIN_SENS_TVOC ? v->tvoc_ppb : 0);
}

static air_snapshot_t get_air_snapshot(void)
{
    portENTER_CRITICAL(&s_snapshot_lock);
    air_snapshot_t snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_snapshot_lock);
    return snapshot;
}

static air_snapshot_t air_snapshot_for_read(uint16_t conn_handle)
{
    int64_t now_us = esp_timer_get_time();
    /* Internal notification reads use NONE and must not keep an idle peer alive. */
    portENTER_CRITICAL(&s_ble_lock);
    if (conn_handle != BLE_HS_CONN_HANDLE_NONE && conn_handle == s_ble.conn_handle) {
        s_ble.last_read_us = now_us;
    }
    portEXIT_CRITICAL(&s_ble_lock);
    return get_air_snapshot();
}

static int air_read_access(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)attr_handle;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }

    air_snapshot_t snapshot = air_snapshot_for_read(conn_handle);
    uint8_t frame[AIR_FRAME_SIZE];
    encode_snapshot(frame, &snapshot, esp_timer_get_time());
    return os_mbuf_append(ctxt->om, frame, sizeof(frame)) == 0
        ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int air_tvoc_ab_access(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)attr_handle;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }

    air_snapshot_t snapshot = air_snapshot_for_read(conn_handle);
    bool valid = (snapshot.readings.flags & DAIKIN_SENS_TVOC)
        && esp_timer_get_time() - snapshot.updated_us < STALE_AFTER_US;
    uint8_t value[2];
    air_write_le16(value, valid ? daikin_ab_tvoc_value(snapshot.readings.tvoc_ppb) : UINT16_MAX);
    return os_mbuf_append(ctxt->om, value, sizeof(value)) == 0
        ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int air_control_access(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_READ_NOT_PERMITTED;
    }
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    uint8_t buf[3];
    if (len < 1 || len > sizeof(buf)) {
        ESP_LOGW(TAG, "control write rejected: length=%u", len);
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    if (os_mbuf_copydata(ctxt->om, 0, len, buf) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    switch (buf[0]) {
    case 0x01: {
        if (len != 1) {
            ESP_LOGW(TAG, "control calibrate rejected: length=%u", len);
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        daikin_cal_result_t result = daikin_cm1106_calibrate();
        if (result == DAIKIN_CAL_OK) {
            ESP_LOGI(TAG, "control: CO2 manual calibration ok");
            return 0;
        }
        ESP_LOGW(TAG, "control: CO2 manual calibration result=%d", result);
        return result == DAIKIN_CAL_WARMUP ? BLE_ATT_ERR_REQ_NOT_SUPPORTED : BLE_ATT_ERR_UNLIKELY;
    }
    case 0x02: {
        if (len != 3) {
            ESP_LOGW(TAG, "control offset rejected: length=%u", len);
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        int16_t offset = (int16_t)((uint16_t)buf[1] | ((uint16_t)buf[2] << 8));
        if (!daikin_sensors_set_temp_offset(offset)) {
            ESP_LOGW(TAG, "control offset rejected: value=%d", offset);
            return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
        }
        ESP_LOGI(TAG, "control: temp offset set to %d.%d C", offset / 10, offset % 10);
        return 0;
    }
    default:
        ESP_LOGW(TAG, "control write rejected: command=0x%02x", buf[0]);
        return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
    }
}

/* ---- BLE OTA: application-level update with anti-brick guard ----
 * GATT callbacks and the reboot callout run on the NimBLE host event queue.
 * The boot guard and health confirmation run in app_main before/alongside the
 * sampling loop; NVS is the only shared state and its API is thread-safe. */
typedef enum {
    OTA_STATE_IDLE = 0,
    OTA_STATE_RECEIVING = 1,
    OTA_STATE_VERIFYING = 2,
    OTA_STATE_REBOOTING = 3,
    OTA_STATE_ERROR = 4,
} ota_state_t;

enum {
    OTA_ERR_NONE = 0,
    OTA_ERR_SIZE = 1,
    OTA_ERR_SHA = 2,
    OTA_ERR_FLASH = 3,
    OTA_ERR_OTA_API = 4,
    OTA_ERR_ABORTED = 5,
};

static struct {
    ota_state_t state;
    uint8_t last_error;
    uint32_t declared;
    uint32_t received;
    uint32_t last_notify;
    esp_ota_handle_t handle;
    bool handle_open;
    const esp_partition_t *target;
    uint8_t sha_expected[OTA_SHA256_LEN];
} s_ota;

static psa_hash_operation_t s_ota_hash;
static bool s_ota_hash_active;
static uint16_t s_ota_status_handle;
static struct ble_npl_callout s_ota_reboot;
static int64_t s_ota_reboot_due_us;

static nvs_handle_t s_ota_nvs;
static bool s_ota_nvs_ready;
static bool s_ota_confirm_pending;
static int64_t s_ota_health_start_us;
static uint16_t s_ota_health_seq;
static int64_t s_ota_health_seq_us;

/* Flash erase/write and SHA hashing run only in this worker task, never in the
 * NimBLE host task: a synchronous esp_ota_write/lazy-erase in the host callback
 * stalls the BT controller (link supervision timeout) and starves the idle task
 * (task WDT reset). GATT callbacks enqueue one request and block on the completion
 * semaphore, preserving write-with-response flow control. The host task is strictly
 * synchronous (one in-flight request), so a disconnect can never race an in-flight
 * chunk; the static request struct carries copied bytes, never an mbuf pointer. */
typedef enum {
    OTA_WORK_BEGIN,
    OTA_WORK_DATA,
    OTA_WORK_COMMIT,
    OTA_WORK_ABORT,
} ota_work_type_t;

typedef struct {
    ota_work_type_t type;
    const esp_partition_t *target;
    uint32_t size;
    uint8_t sha[OTA_SHA256_LEN];
    uint16_t len;
    uint8_t data[OTA_WORK_DATA_MAX];
    ota_state_t fin_state;
    uint8_t fin_error;
    int result;
} ota_work_t;

static ota_work_t s_ota_work;
static QueueHandle_t s_ota_queue;
static SemaphoreHandle_t s_ota_done;
static TaskHandle_t s_ota_task;

static bool arm_callout(struct ble_npl_callout *callout, uint32_t delay_ms, int64_t *due_us);

static uint32_t air_read_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void air_write_le32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8);
    out[2] = (uint8_t)(value >> 16);
    out[3] = (uint8_t)(value >> 24);
}

static void ota_touch_connection(uint16_t conn_handle)
{
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        return;
    }
    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_ble_lock);
    if (conn_handle == s_ble.conn_handle) {
        s_ble.last_read_us = now_us;
    }
    portEXIT_CRITICAL(&s_ble_lock);
}

static void ota_notify(void)
{
    air_ble_state_t state = get_ble_state();
    if (state.synced && ble_hs_synced() && state.ota_subscribed && !state.terminating &&
        state.conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ble_gatts_chr_updated(s_ota_status_handle);
    }
}

/* Worker-only: free flash and hash resources and record the terminal state.
 * esp_ota_end consumes the handle regardless of result, so callers clear
 * handle_open before calling it. Notification stays on the host task. */
static void ota_finish_session(ota_state_t state, uint8_t error)
{
    if (s_ota.handle_open) {
        esp_ota_abort(s_ota.handle);
        s_ota.handle_open = false;
    }
    if (s_ota_hash_active) {
        psa_hash_abort(&s_ota_hash);
        s_ota_hash_active = false;
    }
    s_ota.state = state;
    s_ota.last_error = error;
}

/* Runs in the OTA worker task: every flash operation and SHA step lives here. */
static void ota_execute(ota_work_t *w)
{
    switch (w->type) {
    case OTA_WORK_BEGIN:
        /* Incremental per-sector erase during esp_ota_write: BEGIN no longer pre-erases
         * the whole partition, which stalled the BT controller past the supervision
         * timeout. Declared size is still kept below for COMMIT validation. */
        if (esp_ota_begin(w->target, OTA_WITH_SEQUENTIAL_WRITES, &s_ota.handle) != ESP_OK) {
            s_ota.state = OTA_STATE_ERROR;
            s_ota.last_error = OTA_ERR_OTA_API;
            w->result = BLE_ATT_ERR_UNLIKELY;
            break;
        }
        s_ota.handle_open = true;
        if (psa_hash_setup(&s_ota_hash, PSA_ALG_SHA_256) != PSA_SUCCESS) {
            ota_finish_session(OTA_STATE_ERROR, OTA_ERR_OTA_API);
            w->result = BLE_ATT_ERR_UNLIKELY;
            break;
        }
        s_ota_hash_active = true;
        s_ota.target = w->target;
        s_ota.declared = w->size;
        s_ota.received = 0;
        s_ota.last_notify = 0;
        s_ota.last_error = OTA_ERR_NONE;
        memcpy(s_ota.sha_expected, w->sha, OTA_SHA256_LEN);
        s_ota.state = OTA_STATE_RECEIVING;
        w->result = 0;
        break;
    case OTA_WORK_DATA: {
        uint16_t offset = 0;
        while (offset < w->len) {
            uint16_t segment = (uint16_t)(w->len - offset);
            if (segment > OTA_DATA_SEGMENT) {
                segment = OTA_DATA_SEGMENT;
            }
            const uint8_t *buf = w->data + offset;
            if (esp_ota_write(s_ota.handle, buf, segment) != ESP_OK) {
                ESP_LOGW(TAG, "OTA flash write failed at %" PRIu32, s_ota.received);
                ota_finish_session(OTA_STATE_ERROR, OTA_ERR_FLASH);
                w->result = BLE_ATT_ERR_UNLIKELY;
                return;
            }
            if (psa_hash_update(&s_ota_hash, buf, segment) != PSA_SUCCESS) {
                ota_finish_session(OTA_STATE_ERROR, OTA_ERR_OTA_API);
                w->result = BLE_ATT_ERR_UNLIKELY;
                return;
            }
            s_ota.received += segment;
            offset = (uint16_t)(offset + segment);
        }
        w->result = 0;
        break;
    }
    case OTA_WORK_COMMIT: {
        if (s_ota.received != s_ota.declared) {
            ESP_LOGW(TAG, "OTA commit rejected: received=%" PRIu32 " declared=%" PRIu32,
                     s_ota.received, s_ota.declared);
            ota_finish_session(OTA_STATE_ERROR, OTA_ERR_SIZE);
            w->result = BLE_ATT_ERR_UNLIKELY;
            break;
        }
        uint8_t digest[OTA_SHA256_LEN];
        size_t digest_len = 0;
        psa_status_t status = psa_hash_finish(&s_ota_hash, digest, sizeof(digest), &digest_len);
        s_ota_hash_active = false;
        if (status != PSA_SUCCESS || digest_len != OTA_SHA256_LEN) {
            ota_finish_session(OTA_STATE_ERROR, OTA_ERR_OTA_API);
            w->result = BLE_ATT_ERR_UNLIKELY;
            break;
        }
        if (memcmp(digest, s_ota.sha_expected, OTA_SHA256_LEN) != 0) {
            ESP_LOGW(TAG, "OTA commit rejected: SHA-256 mismatch");
            ota_finish_session(OTA_STATE_ERROR, OTA_ERR_SHA);
            w->result = BLE_ATT_ERR_UNLIKELY;
            break;
        }
        s_ota.state = OTA_STATE_VERIFYING;
        s_ota.handle_open = false;
        if (esp_ota_end(s_ota.handle) != ESP_OK) {
            ESP_LOGW(TAG, "OTA commit rejected: esp_ota_end failed");
            ota_finish_session(OTA_STATE_ERROR, OTA_ERR_OTA_API);
            w->result = BLE_ATT_ERR_UNLIKELY;
            break;
        }
        if (!s_ota_nvs_ready) {
            ESP_LOGE(TAG, "OTA commit rejected: NVS unavailable for anti-brick flag");
            ota_finish_session(OTA_STATE_ERROR, OTA_ERR_FLASH);
            w->result = BLE_ATT_ERR_UNLIKELY;
            break;
        }
        if (esp_ota_set_boot_partition(s_ota.target) != ESP_OK) {
            ota_finish_session(OTA_STATE_ERROR, OTA_ERR_OTA_API);
            w->result = BLE_ATT_ERR_UNLIKELY;
            break;
        }
        esp_err_t err = nvs_set_u8(s_ota_nvs, "ota_pending", 1);
        if (err == ESP_OK) err = nvs_set_u8(s_ota_nvs, "ota_tries", 0);
        if (err == ESP_OK) err = nvs_commit(s_ota_nvs);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "OTA pending flag persist failed: %d; reverting boot", err);
            esp_ota_set_boot_partition(esp_ota_get_running_partition());
            ota_finish_session(OTA_STATE_ERROR, OTA_ERR_FLASH);
            w->result = BLE_ATT_ERR_UNLIKELY;
            break;
        }
        s_ota.state = OTA_STATE_REBOOTING;
        s_ota.last_error = OTA_ERR_NONE;
        w->result = 0;
        break;
    }
    case OTA_WORK_ABORT:
        ota_finish_session(w->fin_state, w->fin_error);
        w->result = 0;
        break;
    }
}

static void ota_worker_process(void)
{
    ota_work_t *w = NULL;
    if (xQueueReceive(s_ota_queue, &w, portMAX_DELAY) == pdTRUE && w != NULL) {
        ota_execute(w);
        xSemaphoreGive(s_ota_done);
    }
}

static void ota_worker_task(void *arg)
{
    (void)arg;
    for (;;) {
        ota_worker_process();
    }
}

/* Host-task side: hand one request to the worker and block until flash completes.
 * The ATT write response is only returned after the worker signals completion. */
static int ota_submit(ota_work_t *w)
{
    w->result = BLE_ATT_ERR_UNLIKELY;
    xQueueSend(s_ota_queue, &w, portMAX_DELAY);
    xSemaphoreTake(s_ota_done, portMAX_DELAY);
    return w->result;
}

static void ota_request_end(ota_state_t state, uint8_t error)
{
    s_ota_work.type = OTA_WORK_ABORT;
    s_ota_work.fin_state = state;
    s_ota_work.fin_error = error;
    ota_submit(&s_ota_work);
    ota_notify();
}

static void ota_worker_init(void)
{
    s_ota_queue = xQueueCreate(1, sizeof(ota_work_t *));
    s_ota_done = xSemaphoreCreateBinary();
    xTaskCreate(ota_worker_task, "ota_worker", OTA_WORKER_STACK, NULL,
                OTA_WORKER_PRIORITY, &s_ota_task);
}

static void ota_abort_if_receiving(void)
{
    if (s_ota.state == OTA_STATE_RECEIVING) {
        ESP_LOGW(TAG, "OTA session aborted: link lost");
        ota_request_end(OTA_STATE_IDLE, OTA_ERR_ABORTED);
    }
}

static int ota_control_access(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)attr_handle;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_READ_NOT_PERMITTED;
    }
    ota_touch_connection(conn_handle);
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    uint8_t buf[OTA_BEGIN_LEN];
    if (len < 1 || len > sizeof(buf)) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    if (os_mbuf_copydata(ctxt->om, 0, len, buf) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    switch (buf[0]) {
    case 0x01: {
        if (len != OTA_BEGIN_LEN) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        if (s_ota.state == OTA_STATE_RECEIVING || s_ota.state == OTA_STATE_VERIFYING ||
            s_ota.state == OTA_STATE_REBOOTING) {
            return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
        }
        const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
        if (target == NULL) {
            s_ota.state = OTA_STATE_ERROR;
            s_ota.last_error = OTA_ERR_OTA_API;
            ota_notify();
            return BLE_ATT_ERR_UNLIKELY;
        }
        uint32_t size = air_read_le32(buf + 1);
        if (size == 0 || size > target->size) {
            ESP_LOGW(TAG, "OTA begin rejected: size=%" PRIu32 " capacity=%" PRIu32,
                     size, target->size);
            s_ota.state = OTA_STATE_ERROR;
            s_ota.last_error = OTA_ERR_SIZE;
            ota_notify();
            return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
        }
        s_ota_work.type = OTA_WORK_BEGIN;
        s_ota_work.target = target;
        s_ota_work.size = size;
        memcpy(s_ota_work.sha, buf + 5, OTA_SHA256_LEN);
        int rc = ota_submit(&s_ota_work);
        ota_notify();
        if (rc == 0) {
            ESP_LOGI(TAG, "OTA begin: size=%" PRIu32 " target=%s", size, target->label);
        }
        return rc;
    }
    case 0x02: {
        if (len != 1) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        if (s_ota.state != OTA_STATE_RECEIVING) {
            return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
        }
        s_ota_work.type = OTA_WORK_COMMIT;
        int rc = ota_submit(&s_ota_work);
        ota_notify();
        if (rc != 0) {
            return rc;
        }
        ESP_LOGI(TAG, "OTA committed; rebooting in %d ms", OTA_REBOOT_DELAY_MS);
        if (!arm_callout(&s_ota_reboot, OTA_REBOOT_DELAY_MS, &s_ota_reboot_due_us)) {
            esp_restart();
        }
        return 0;
    }
    case 0x03: {
        if (len != 1) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        if (s_ota.state != OTA_STATE_RECEIVING) {
            return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
        }
        ESP_LOGI(TAG, "OTA aborted by client");
        ota_request_end(OTA_STATE_IDLE, OTA_ERR_ABORTED);
        return 0;
    }
    default:
        return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
    }
}

static int ota_data_access(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)attr_handle;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_READ_NOT_PERMITTED;
    }
    ota_touch_connection(conn_handle);
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len == 0) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    if (s_ota.state != OTA_STATE_RECEIVING) {
        return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
    }
    if (len > s_ota.declared - s_ota.received) {
        ESP_LOGW(TAG, "OTA data rejected: exceeds declared size");
        return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
    }
    uint16_t offset = 0;
    while (offset < len) {
        uint16_t batch = (uint16_t)(len - offset);
        if (batch > OTA_WORK_DATA_MAX) {
            batch = OTA_WORK_DATA_MAX;
        }
        if (os_mbuf_copydata(ctxt->om, offset, batch, s_ota_work.data) != 0) {
            ota_request_end(OTA_STATE_ERROR, OTA_ERR_OTA_API);
            return BLE_ATT_ERR_UNLIKELY;
        }
        s_ota_work.type = OTA_WORK_DATA;
        s_ota_work.len = batch;
        int rc = ota_submit(&s_ota_work);
        if (rc != 0) {
            ota_notify();
            return rc;
        }
        offset = (uint16_t)(offset + batch);
    }
    if (s_ota.received - s_ota.last_notify >= OTA_PROGRESS_NOTIFY_BYTES) {
        s_ota.last_notify = s_ota.received;
        ota_notify();
    }
    return 0;
}

static int ota_status_access(uint16_t conn_handle, uint16_t attr_handle,
                             struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)attr_handle;
    (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }
    ota_touch_connection(conn_handle);
    uint8_t out[OTA_STATUS_LEN];
    out[0] = (uint8_t)s_ota.state;
    air_write_le32(out + 1, s_ota.received);
    out[5] = s_ota.last_error;
    out[6] = 0;
    out[7] = 0;
    return os_mbuf_append(ctxt->om, out, sizeof(out)) == 0
        ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static void on_ota_reboot(struct ble_npl_event *event)
{
    (void)event;
    if (s_ota_reboot_due_us == 0 || esp_timer_get_time() < s_ota_reboot_due_us) {
        return;
    }
    s_ota_reboot_due_us = 0;
    ESP_LOGI(TAG, "OTA restart into new image");
    esp_restart();
}

/* Run before sensors/BLE init: count pending boots and roll back after 3 failures.
 * With two OTA slots the "next update" partition is also the previous image. */
static void ota_boot_guard(void)
{
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "OTA guard NVS init failed: %d; anti-brick disabled", err);
        return;
    }
    err = nvs_open("daikin_cal", NVS_READWRITE, &s_ota_nvs);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "OTA guard NVS open failed: %d; anti-brick disabled", err);
        return;
    }
    s_ota_nvs_ready = true;
    uint8_t pending = 0;
    if (nvs_get_u8(s_ota_nvs, "ota_pending", &pending) != ESP_OK || pending != 1) {
        return;
    }
    s_ota_confirm_pending = true;
    uint8_t tries = 0;
    nvs_get_u8(s_ota_nvs, "ota_tries", &tries);
    ++tries;
    esp_err_t saved = nvs_set_u8(s_ota_nvs, "ota_tries", tries);
    if (saved == ESP_OK) saved = nvs_commit(s_ota_nvs);
    if (saved != ESP_OK) ESP_LOGW(TAG, "OTA boot count persist failed: %d", saved);
    ESP_LOGW(TAG, "OTA pending boot: tries=%u/%u", tries, OTA_MAX_BOOT_TRIES);
    if (tries > OTA_MAX_BOOT_TRIES) {
        const esp_partition_t *previous =
            esp_ota_get_next_update_partition(esp_ota_get_running_partition());
        if (previous != NULL && esp_ota_set_boot_partition(previous) == ESP_OK) {
            ESP_LOGE(TAG, "OTA image failed %u boots; rolling back to %s", tries, previous->label);
            esp_restart();
        }
        ESP_LOGE(TAG, "OTA rollback unavailable; continuing current image");
    }
}

/* Called each sampling tick: clear the pending flag only after 120 s of continuous
 * BLE availability and fresh sensor frames, so a crash-looping image is rolled back. */
static void ota_health_tick(void)
{
    if (!s_ota_confirm_pending || !s_ota_nvs_ready) {
        return;
    }
    int64_t now_us = esp_timer_get_time();
    air_snapshot_t snapshot = get_air_snapshot();
    if (snapshot.sequence != s_ota_health_seq) {
        s_ota_health_seq = snapshot.sequence;
        s_ota_health_seq_us = now_us;
    }
    air_ble_state_t state = get_ble_state();
    bool ble_ok = state.synced &&
        (state.advertising || state.conn_handle != BLE_HS_CONN_HANDLE_NONE);
    bool frames_ok = s_ota_health_seq_us != 0 &&
        now_us - s_ota_health_seq_us < STALE_AFTER_US;
    if (!ble_ok || !frames_ok) {
        s_ota_health_start_us = 0;
        return;
    }
    if (s_ota_health_start_us == 0) {
        s_ota_health_start_us = now_us;
        return;
    }
    if (now_us - s_ota_health_start_us < OTA_HEALTH_CONFIRM_US) {
        return;
    }
    esp_err_t err = nvs_set_u8(s_ota_nvs, "ota_pending", 0);
    if (err == ESP_OK) err = nvs_set_u8(s_ota_nvs, "ota_tries", 0);
    if (err == ESP_OK) err = nvs_commit(s_ota_nvs);
    if (err == ESP_OK) {
        s_ota_confirm_pending = false;
        ESP_LOGI(TAG, "OTA image healthy for 120 s; pending flag cleared");
    } else {
        ESP_LOGW(TAG, "OTA health persist failed: %d; retrying later", err);
        s_ota_health_start_us = now_us;
    }
}

static const struct ble_gatt_chr_def AIR_CHARACTERISTICS[] = {
    {
        .uuid = &AIR_READINGS.u,
        .access_cb = air_read_access,
        .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
        .val_handle = &s_readings_handle,
    },
    {
        .uuid = &AIR_TVOC_AB.u,
        .access_cb = air_tvoc_ab_access,
        .flags = BLE_GATT_CHR_F_READ,
    },
    {
        .uuid = &AIR_CONTROL.u,
        .access_cb = air_control_access,
        .flags = BLE_GATT_CHR_F_WRITE,
    },
    {
        .uuid = &OTA_CONTROL.u,
        .access_cb = ota_control_access,
        .flags = BLE_GATT_CHR_F_WRITE,
    },
    {
        .uuid = &OTA_DATA.u,
        .access_cb = ota_data_access,
        .flags = BLE_GATT_CHR_F_WRITE,
    },
    {
        .uuid = &OTA_STATUS.u,
        .access_cb = ota_status_access,
        .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
        .val_handle = &s_ota_status_handle,
    },
    { 0 },
};

static const struct ble_gatt_svc_def AIR_SERVICES[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &AIR_SERVICE.u,
        .characteristics = AIR_CHARACTERISTICS,
    },
    { 0 },
};

static int on_gap_event(struct ble_gap_event *event, void *arg);

static bool ble_error_is_transient(int rc)
{
    switch (rc) {
    case BLE_HS_EAGAIN:
    case BLE_HS_EALREADY:
    case BLE_HS_ENOMEM:
    case BLE_HS_ENOMEM_EVT:
    case BLE_HS_EBUSY:
    case BLE_HS_EOS:
    case BLE_HS_ECONTROLLER:
    case BLE_HS_ETIMEOUT:
    case BLE_HS_ETIMEOUT_HCI:
    case BLE_HS_ENOADDR:
    case BLE_HS_EPREEMPTED:
    case BLE_HS_HCI_ERR(BLE_ERR_MEM_CAPACITY):
    case BLE_HS_HCI_ERR(BLE_ERR_CMD_DISALLOWED):
    case BLE_HS_HCI_ERR(BLE_ERR_CTLR_BUSY):
        return true;
    default:
        return false;
    }
}

static bool arm_callout(struct ble_npl_callout *callout, uint32_t delay_ms,
                        int64_t *due_us)
{
    *due_us = esp_timer_get_time() + (int64_t)delay_ms * 1000;
    int rc = ble_npl_callout_reset(callout, ble_npl_time_ms_to_ticks32(delay_ms));
    if (rc != BLE_NPL_OK) {
        *due_us = 0;
        ESP_LOGE(TAG, "BLE callout scheduling failed: %d", rc);
        return false;
    }
    return true;
}

static void cancel_adv_retry(void)
{
    s_adv_retry_due_us = 0;
    s_adv_attempts = 0;
    ble_npl_callout_stop(&s_adv_retry);
}

static void cancel_notify_retry(void)
{
    s_notify_retry_due_us = 0;
    s_notify_attempts = 0;
    ble_npl_callout_stop(&s_notify_retry);
}

static void retry_advertising(const char *operation, int rc)
{
    air_ble_state_t state = get_ble_state();
    if (state.synced && ble_hs_synced() && state.conn_handle == BLE_HS_CONN_HANDLE_NONE &&
        !ble_gap_adv_active() && ble_error_is_transient(rc) &&
        s_adv_attempts < ADV_RETRY_LIMIT) {
        uint32_t delay_ms = ADV_RETRY_BASE_MS << s_adv_attempts;
        if (delay_ms > ADV_RETRY_MAX_MS) {
            delay_ms = ADV_RETRY_MAX_MS;
        }
        ++s_adv_attempts;
        if (arm_callout(&s_adv_retry, delay_ms, &s_adv_retry_due_us)) {
            ESP_LOGW(TAG, "BLE %s failed: %d; retry %u/%u in %" PRIu32 " ms",
                     operation, rc, s_adv_attempts, ADV_RETRY_LIMIT, delay_ms);
            return;
        }
    }
    ESP_LOGE(TAG, "BLE %s failed: %d; no retry (attempts=%u)",
             operation, rc, s_adv_attempts);
}

static void start_advertising(void)
{
    air_ble_state_t state = get_ble_state();
    if (!state.synced || !ble_hs_synced() || state.conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        return;
    }
    if (ble_gap_adv_active()) {
        cancel_adv_retry();
        portENTER_CRITICAL(&s_ble_lock);
        s_ble.advertising = true;
        portEXIT_CRITICAL(&s_ble_lock);
        return;
    }

    if (!s_addr_ready) {
        int rc = ble_hs_util_ensure_addr(0);
        if (rc == 0) {
            rc = ble_hs_id_infer_auto(0, &s_addr_type);
        }
        if (rc != 0) {
            retry_advertising("address setup", rc);
            return;
        }
        s_addr_ready = true;
    }

    const struct ble_hs_adv_fields adv = {
        .flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP,
        .uuids128 = &AIR_SERVICE,
        .num_uuids128 = 1,
        .uuids128_is_complete = 1,
    };
    const struct ble_hs_adv_fields scan_rsp = {
        .name = (const uint8_t *)DEVICE_NAME,
        .name_len = sizeof(DEVICE_NAME) - 1,
        .name_is_complete = 1,
    };
    const struct ble_gap_adv_params params = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
    };

    int rc = ble_gap_adv_set_fields(&adv);
    if (rc == 0) {
        rc = ble_gap_adv_rsp_set_fields(&scan_rsp);
    }
    if (rc == 0) {
        rc = ble_gap_adv_start(s_addr_type, NULL, BLE_HS_FOREVER, &params, on_gap_event, NULL);
    }
    if (rc != 0) {
        retry_advertising("advertising", rc);
    } else {
        cancel_adv_retry();
        portENTER_CRITICAL(&s_ble_lock);
        s_ble.advertising = true;
        portEXIT_CRITICAL(&s_ble_lock);
        ESP_LOGI(TAG, "BLE advertising: %s", DEVICE_NAME);
    }
}

static void on_adv_retry(struct ble_npl_event *event)
{
    (void)event;
    /* stop() cannot retract an expired callout event already queued by the timer. */
    if (s_adv_retry_due_us == 0 || esp_timer_get_time() < s_adv_retry_due_us) {
        return;
    }
    s_adv_retry_due_us = 0;
    start_advertising();
}

static bool can_notify(const air_ble_state_t *state)
{
    return state->synced && ble_hs_synced() && state->subscribed && !state->terminating &&
           state->conn_handle != BLE_HS_CONN_HANDLE_NONE;
}

static void on_notify_retry(struct ble_npl_event *event)
{
    (void)event;
    if (s_notify_retry_due_us == 0 || esp_timer_get_time() < s_notify_retry_due_us) {
        return;
    }
    s_notify_retry_due_us = 0;
    air_ble_state_t state = get_ble_state();
    if (can_notify(&state)) {
        portENTER_CRITICAL(&s_ble_lock);
        ++s_ble.notify_retries;
        portEXIT_CRITICAL(&s_ble_lock);
        /* The void API reads the current snapshot; no sample or mbuf is retained. */
        ble_gatts_chr_updated(s_readings_handle);
    }
}

static void check_idle_connection(void)
{
    if (!ble_hs_synced()) {
        return;
    }
    int64_t now_us = esp_timer_get_time();
    uint16_t conn_handle = BLE_HS_CONN_HANDLE_NONE;
    portENTER_CRITICAL(&s_ble_lock);
    if (s_ble.synced && s_ble.conn_handle != BLE_HS_CONN_HANDLE_NONE &&
        !s_ble.subscribed && !s_ble.ota_subscribed && !s_ble.terminating &&
        now_us - s_ble.last_read_us >= CONNECTION_IDLE_US) {
        conn_handle = s_ble.conn_handle;
        s_ble.terminating = true;
    }
    portEXIT_CRITICAL(&s_ble_lock);
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        return;
    }

    int rc = ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    ESP_LOGW(TAG, "BLE idle connection=%u terminate rc=%d", conn_handle, rc);
    if (rc != 0) {
        portENTER_CRITICAL(&s_ble_lock);
        if (s_ble.conn_handle == conn_handle) {
            s_ble.terminating = false;
        }
        portEXIT_CRITICAL(&s_ble_lock);
    }
}

static void on_publish(struct ble_npl_event *event)
{
    (void)event;
    check_idle_connection();
    cancel_notify_retry();
    air_ble_state_t state = get_ble_state();
    if (can_notify(&state)) {
        ble_gatts_chr_updated(s_readings_handle);
    }
}

static void on_notify_tx(const struct ble_gap_event *event)
{
    if (event->notify_tx.attr_handle != s_readings_handle || event->notify_tx.indication) {
        return;
    }
    if (event->notify_tx.status == 0) {
        s_notify_retry_due_us = 0;
        ble_npl_callout_stop(&s_notify_retry);
        return;
    }

    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_ble_lock);
    uint32_t failures = ++s_ble.notify_failures;
    portEXIT_CRITICAL(&s_ble_lock);
    if (s_notify_log_us == 0 || now_us - s_notify_log_us >= NOTIFY_LOG_INTERVAL_US) {
        s_notify_log_us = now_us;
        ESP_LOGW(TAG, "BLE NOTIFY_TX connection=%u status=%d failures=%" PRIu32 " retries=%u/%u",
                 event->notify_tx.conn_handle, event->notify_tx.status, failures,
                 s_notify_attempts, NOTIFY_RETRY_LIMIT);
    }

    air_ble_state_t state = get_ble_state();
    if (can_notify(&state) && event->notify_tx.conn_handle == state.conn_handle &&
        ble_error_is_transient(event->notify_tx.status) && s_notify_retry_due_us == 0 &&
        s_notify_attempts < NOTIFY_RETRY_LIMIT) {
        uint32_t delay_ms = NOTIFY_RETRY_BASE_MS << s_notify_attempts;
        ++s_notify_attempts;
        arm_callout(&s_notify_retry, delay_ms, &s_notify_retry_due_us);
    }
}

static int on_gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT: {
        int64_t now_us = esp_timer_get_time();
        ESP_LOGI(TAG, "BLE connect status=%d handle=%u", event->connect.status,
                 event->connect.conn_handle);
        cancel_adv_retry();
        portENTER_CRITICAL(&s_ble_lock);
        s_ble.advertising = false;
        if (event->connect.status == 0) {
            s_ble.conn_handle = event->connect.conn_handle;
            s_ble.subscribed = false;
            s_ble.ota_subscribed = false;
            s_ble.terminating = false;
            s_ble.last_read_us = now_us;
        }
        portEXIT_CRITICAL(&s_ble_lock);
        if (event->connect.status != 0) {
            start_advertising();
        } else {
            cancel_notify_retry();
        }
        break;
    }
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "BLE disconnect handle=%u reason=%d",
                 event->disconnect.conn.conn_handle, event->disconnect.reason);
        cancel_adv_retry();
        cancel_notify_retry();
        portENTER_CRITICAL(&s_ble_lock);
        s_ble.conn_handle = BLE_HS_CONN_HANDLE_NONE;
        s_ble.subscribed = false;
        s_ble.ota_subscribed = false;
        s_ble.terminating = false;
        s_ble.last_read_us = 0;
        s_ble.advertising = false;
        portEXIT_CRITICAL(&s_ble_lock);
        ota_abort_if_receiving();
        start_advertising();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        portENTER_CRITICAL(&s_ble_lock);
        s_ble.advertising = false;
        portEXIT_CRITICAL(&s_ble_lock);
        cancel_adv_retry();
        start_advertising();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "BLE subscribe handle=%u attr=%u notify=%u reason=%u",
                 event->subscribe.conn_handle, event->subscribe.attr_handle,
                 event->subscribe.cur_notify, event->subscribe.reason);
        if (event->subscribe.attr_handle == s_readings_handle) {
            int64_t now_us = esp_timer_get_time();
            portENTER_CRITICAL(&s_ble_lock);
            if (event->subscribe.conn_handle == s_ble.conn_handle) {
                if (s_ble.subscribed && !event->subscribe.cur_notify) s_ble.last_read_us = now_us;
                s_ble.subscribed = event->subscribe.cur_notify;
            }
            portEXIT_CRITICAL(&s_ble_lock);
            cancel_notify_retry();
        }
        if (event->subscribe.attr_handle == s_ota_status_handle) {
            portENTER_CRITICAL(&s_ble_lock);
            if (event->subscribe.conn_handle == s_ble.conn_handle) {
                s_ble.ota_subscribed = event->subscribe.cur_notify;
            }
            portEXIT_CRITICAL(&s_ble_lock);
        }
        break;
    case BLE_GAP_EVENT_NOTIFY_TX:
        on_notify_tx(event);
        break;
    default:
        break;
    }
    return 0;
}

static void on_ble_reset(int reason)
{
    ESP_LOGW(TAG, "BLE host reset reason=%d", reason);
    cancel_adv_retry();
    cancel_notify_retry();
    s_addr_ready = false;
    s_notify_log_us = 0;
    portENTER_CRITICAL(&s_ble_lock);
    s_ble.synced = false;
    s_ble.advertising = false;
    s_ble.conn_handle = BLE_HS_CONN_HANDLE_NONE;
    s_ble.subscribed = false;
    s_ble.ota_subscribed = false;
    s_ble.terminating = false;
    s_ble.last_read_us = 0;
    portEXIT_CRITICAL(&s_ble_lock);
    ota_abort_if_receiving();
}

static void on_ble_sync(void)
{
    cancel_adv_retry();
    cancel_notify_retry();
    s_addr_ready = false;
    portENTER_CRITICAL(&s_ble_lock);
    s_ble.synced = true;
    portEXIT_CRITICAL(&s_ble_lock);
    ESP_LOGI(TAG, "BLE host synced");
    start_advertising();
}

static void host_task(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

typedef struct {
    uint32_t ticks;
    uint32_t overruns;
    int64_t interval_us;
    int64_t interval_min_us;
    int64_t interval_max_us;
    int64_t duration_us;
    int64_t duration_max_us;
} air_sampling_metrics_t;

static void log_status(const air_sampling_metrics_t *metrics)
{
    air_ble_state_t state = get_ble_state();
    ESP_LOGI(TAG, "status ticks=%" PRIu32 " interval_us=%" PRId64 " min/max=%" PRId64 "/%" PRId64
             " duration_us=%" PRId64 " max=%" PRId64 " overruns=%" PRIu32
             " heap=%zu min_heap=%zu stack_hwm=%u",
             metrics->ticks, metrics->interval_us, metrics->interval_min_us,
             metrics->interval_max_us, metrics->duration_us, metrics->duration_max_us,
             metrics->overruns, heap_caps_get_free_size(MALLOC_CAP_8BIT),
             heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT),
             (unsigned int)uxTaskGetStackHighWaterMark(NULL));
    ESP_LOGI(TAG, "BLE status synced=%d advertising=%d handle=%u subscribed=%d"
             " notify_failures=%" PRIu32 " notify_retries=%" PRIu32,
             state.synced, state.advertising, state.conn_handle, state.subscribed,
             state.notify_failures, state.notify_retries);
}

typedef enum {
    AIR_LEVEL_NORMAL,
    AIR_LEVEL_STEADY,
    AIR_LEVEL_SLOW,
    AIR_LEVEL_FAST,
} air_level_t;

typedef struct {
    air_level_t co2;
    air_level_t pm25;
    air_level_t tvoc;
    int64_t pm25_valid_until_us;
    int64_t phase_origin_us;
} air_indicator_state_t;

static const uint16_t CO2_THRESHOLDS_PPM[] = { 1000, 1500, 2000 };
static const uint16_t PM25_THRESHOLDS_UG_M3[] = { 50, 75, 150 };
static const uint16_t TVOC_AB_THRESHOLDS[] = { 1000, 3000, 6000 };

static air_level_t air_level_for_value(air_level_t level, uint16_t value,
                                       const uint16_t thresholds[3], uint16_t margin)
{
    while (level < AIR_LEVEL_FAST && value > thresholds[level]) ++level;
    while (level > AIR_LEVEL_NORMAL && value <= thresholds[level - 1] - margin) --level;
    return level;
}

static bool air_indicator_on(air_level_t level, unsigned int phase)
{
    return level == AIR_LEVEL_STEADY
        || (level == AIR_LEVEL_SLOW && phase < 4)
        || (level == AIR_LEVEL_FAST && phase % 2 == 0);
}

static void update_air_indicators(void *arg)
{
    air_indicator_state_t *state = arg;
    air_snapshot_t snapshot = get_air_snapshot();
    const daikin_readings_t *r = &snapshot.readings;
    int64_t now_us = esp_timer_get_time();
    uint8_t flags = now_us - snapshot.updated_us < STALE_AFTER_US ? r->flags : 0;
    bool co2_valid = flags & DAIKIN_SENS_CO2;
    bool tvoc_valid = flags & DAIKIN_SENS_TVOC;
    state->co2 = co2_valid
        ? air_level_for_value(state->co2, r->co2_ppm, CO2_THRESHOLDS_PPM, 50) : AIR_LEVEL_NORMAL;
    state->tvoc = tvoc_valid
        ? air_level_for_value(state->tvoc, daikin_ab_tvoc_value(r->tvoc_ppb), TVOC_AB_THRESHOLDS, 100)
        : AIR_LEVEL_NORMAL;
    if (now_us >= state->pm25_valid_until_us) state->pm25 = AIR_LEVEL_NORMAL;
    if (flags & DAIKIN_SENS_PM25) {
        state->pm25 = air_level_for_value(state->pm25, r->pm25_ug_m3, PM25_THRESHOLDS_UG_M3, 5);
        state->pm25_valid_until_us = snapshot.updated_us + STALE_AFTER_US;
    } else if (!(flags & DAIKIN_SENS_PM_MEASURING)) {
        state->pm25_valid_until_us = 0;
        state->pm25 = AIR_LEVEL_NORMAL;
    }
    bool all_clear = co2_valid && tvoc_valid && now_us < state->pm25_valid_until_us
        && state->co2 == AIR_LEVEL_NORMAL && state->tvoc == AIR_LEVEL_NORMAL && state->pm25 == AIR_LEVEL_NORMAL;

    // Round to the scheduled phase to absorb timer dispatch jitter.
    unsigned int phase = (unsigned int)((now_us - state->phase_origin_us + INDICATOR_TICK_US / 2)
                                         / INDICATOR_TICK_US % 8);
    gpio_set_level(AB_LED_CO2, air_indicator_on(state->co2, phase));
    gpio_set_level(AB_LED_TVOC, air_indicator_on(state->tvoc, phase));
    gpio_set_level(AB_LED_PM25, air_indicator_on(state->pm25, phase));
    /* Status LED doubles as a ~1 Hz OTA-progress beacon while a session is active. */
    bool ota_active = s_ota.state == OTA_STATE_RECEIVING || s_ota.state == OTA_STATE_VERIFYING;
    gpio_set_level(AB_LED_STATUS, ota_active ? (phase % 4) < 2 : all_clear);
}

static void start_air_indicators(void)
{
    const gpio_config_t config = {
        .pin_bit_mask = (1ULL << AB_LED_CO2) | (1ULL << AB_LED_TVOC)
                     | (1ULL << AB_LED_PM25) | (1ULL << AB_LED_STATUS),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_set_level(AB_LED_CO2, 0);
    gpio_set_level(AB_LED_TVOC, 0);
    gpio_set_level(AB_LED_PM25, 0);
    gpio_set_level(AB_LED_STATUS, 0);
    esp_err_t err = gpio_config(&config);
    static air_indicator_state_t state;
    const esp_timer_create_args_t args = {
        .callback = update_air_indicators,
        .arg = &state,
        .name = "air_led",
        .skip_unhandled_events = true,
    };
    esp_timer_handle_t timer;
    if (err == ESP_OK) err = esp_timer_create(&args, &timer);
    if (err == ESP_OK) {
        state = (air_indicator_state_t){ .phase_origin_us = esp_timer_get_time() };
        err = esp_timer_start_periodic(timer, INDICATOR_TICK_US);
        if (err != ESP_OK) esp_timer_delete(timer);
    }
    if (err != ESP_OK) ESP_LOGW(TAG, "Air indicator setup failed: %d", err);
}

void app_main(void)
{
    ota_boot_guard();
    const esp_partition_t *running = esp_ota_get_running_partition();
    ESP_LOGI(TAG, "Running partition: %s at 0x%06" PRIx32, running->label, running->address);
    ota_worker_init();
    daikin_sensors_init();
    s_snapshot.updated_us = esp_timer_get_time();

    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.reset_cb = on_ble_reset;
    ble_hs_cfg.sync_cb = on_ble_sync;
    ble_hs_cfg.sm_bonding = 0;
    struct ble_npl_eventq *host_queue = nimble_port_get_dflt_eventq();
    if (ble_npl_callout_init(&s_adv_retry, host_queue, on_adv_retry, NULL) != 0 ||
        ble_npl_callout_init(&s_notify_retry, host_queue, on_notify_retry, NULL) != 0 ||
        ble_npl_callout_init(&s_ota_reboot, host_queue, on_ota_reboot, NULL) != 0) {
        ESP_LOGE(TAG, "BLE callout initialization failed");
        return;
    }
    ble_npl_event_init(&s_publish_event, on_publish, NULL);
    ble_svc_gap_init();
    ble_svc_gatt_init();
    int rc = ble_svc_gap_device_name_set(DEVICE_NAME);
    if (rc == 0) {
        rc = ble_gatts_count_cfg(AIR_SERVICES);
    }
    if (rc == 0) {
        rc = ble_gatts_add_svcs(AIR_SERVICES);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "GATT registration failed: %d", rc);
        return;
    }
    nimble_port_freertos_init(host_task);
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    start_air_indicators();

    const TickType_t period_ticks = pdMS_TO_TICKS(SGP30_PERIOD_MS);
    TickType_t last_wake = xTaskGetTickCount();
    int64_t previous_start_us = 0;
    int64_t last_status_us = esp_timer_get_time();
    air_sampling_metrics_t metrics = { 0 };
    daikin_readings_t readings = { 0 };
    for (unsigned int tick = 0;; tick = (tick + 1) % PUBLISH_EVERY_SAMPLES) {
        ota_health_tick();
        int64_t start_us = esp_timer_get_time();
        if (previous_start_us != 0) {
            metrics.interval_us = start_us - previous_start_us;
            if (metrics.interval_min_us == 0 || metrics.interval_us < metrics.interval_min_us) {
                metrics.interval_min_us = metrics.interval_us;
            }
            if (metrics.interval_us > metrics.interval_max_us) {
                metrics.interval_max_us = metrics.interval_us;
            }
        }
        previous_start_us = start_us;
        if (start_us - last_status_us >= STATUS_INTERVAL_US) {
            log_status(&metrics);
            last_status_us = start_us;
        }
        daikin_sgp30_sample(&readings);
        if (tick == 0) {
            daikin_readings_t next = daikin_sensors_read();
            next.flags |= readings.flags & (DAIKIN_SENS_TVOC | DAIKIN_SENS_TVOC_WARMUP);
            next.tvoc_ppb = readings.tvoc_ppb;
            readings = next;
            int64_t now_us = esp_timer_get_time();
            portENTER_CRITICAL(&s_snapshot_lock);
            s_snapshot.readings = readings;
            s_snapshot.updated_us = now_us;
            uint16_t sequence = ++s_snapshot.sequence;
            portEXIT_CRITICAL(&s_snapshot_lock);

            ESP_LOGI(TAG, "sample=%u flags=0x%02x temp_x10=%d rh_pct=%u co2_ppm=%u pm25_ug_m3=%u tvoc_ppb=%u",
                     sequence, readings.flags, readings.temp_x10, readings.humidity_pct,
                     readings.flags & DAIKIN_SENS_CO2 ? readings.co2_ppm : 0,
                     readings.pm25_ug_m3, readings.tvoc_ppb);
            ble_npl_eventq_put(host_queue, &s_publish_event);
        }
        metrics.duration_us = esp_timer_get_time() - start_us;
        if (metrics.duration_us > metrics.duration_max_us) {
            metrics.duration_max_us = metrics.duration_us;
        }
        ++metrics.ticks;
        TickType_t completed_ticks = xTaskGetTickCount();
        if ((TickType_t)(completed_ticks - last_wake) >= period_ticks) {
            ++metrics.overruns;
            /* Drop missed deadlines instead of issuing back-to-back sensor samples. */
            last_wake = completed_ticks;
        }
        ESP_ERROR_CHECK(esp_task_wdt_reset());
        xTaskDelayUntil(&last_wake, period_ticks);
    }
}
