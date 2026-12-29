#include "ble_key.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "app_config.h"
#include "events.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "host/ble_store.h"
#include "esp_random.h"
#include "os/os_mbuf.h"

static const char *TAG = "ble_key";
static uint8_t own_addr_type;
static bool synced;
static uint16_t status_val_handle;
static uint8_t status_value; /* 0=servo locked, 1=servo unlocked */
static int64_t epoch_base_sec;
static int64_t epoch_base_us;

#define LOG_CAPACITY 400
static char log_buffer[LOG_CAPACITY];

#define AUTOLOCK_MIN_S 3
#define AUTOLOCK_MAX_S 30
static volatile uint8_t autolock_s = UNLOCK_TIME_MS / 1000;
uint32_t ble_key_unlock_ms(void) { return autolock_s * 1000U; }
static void load_autolock(void)
{
    nvs_handle_t h;
    uint8_t v;
    if (nvs_open("blecfg", NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_u8(h, "autolock", &v) == ESP_OK && v >= AUTOLOCK_MIN_S && v <= AUTOLOCK_MAX_S)
        autolock_s = v;
    nvs_close(h);
}

void ble_store_config_init(void);
#define PAIR_WINDOW_MS 60000
static volatile int64_t pair_until_us;
static uint32_t passkey;
static volatile uint16_t conn = BLE_HS_CONN_HANDLE_NONE;

static void pair_screen(const char *l1, const char *l2, int ms, uint16_t color)
{
    ui_cmd_t c = {.type = UI_MESSAGE, .value = ms, .color = color};
    strlcpy(c.l1, l1, sizeof c.l1);
    strlcpy(c.l2, l2, sizeof c.l2);
    if (g_ui_q) xQueueSend(g_ui_q, &c, 0);
}
bool ble_key_pairing_active(void) { return esp_timer_get_time() < pair_until_us; }
void ble_key_pairing_stop(void) { pair_until_us = 0; }
void ble_key_pairing_start(void)
{
    char code[8];
    passkey = esp_random() % 1000000;
    snprintf(code, sizeof code, "%06lu", (unsigned long)passkey);
    pair_until_us = esp_timer_get_time() + PAIR_WINDOW_MS * 1000LL;
    pair_screen("MA PAIR", code, PAIR_WINDOW_MS, 0x07FF);
}
void ble_key_forget_all(void)
{
    ble_key_pairing_stop();
    ble_store_clear();
    if (conn != BLE_HS_CONN_HANDLE_NONE) ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
}
static bool is_trusted(uint16_t handle)
{
    struct ble_gap_conn_desc d;
    return ble_gap_conn_find(handle, &d) == 0 && d.sec_state.encrypted &&
           d.sec_state.authenticated && d.sec_state.bonded;
}

static const ble_uuid128_t service_uuid =
 BLE_UUID128_INIT(0x31,0x4c,0x44,0x53,0x4d,0x4f,0xf4,0xa2,0x91,0x4c,0x2d,0x7a,0x01,0x00,0x6e,0x7b);
static const ble_uuid128_t control_uuid =
 BLE_UUID128_INIT(0x31,0x4c,0x44,0x53,0x4d,0x4f,0xf4,0xa2,0x91,0x4c,0x2d,0x7a,0x02,0x00,0x6e,0x7b);
static const ble_uuid128_t status_uuid =
 BLE_UUID128_INIT(0x31,0x4c,0x44,0x53,0x4d,0x4f,0xf4,0xa2,0x91,0x4c,0x2d,0x7a,0x03,0x00,0x6e,0x7b);
static const ble_uuid128_t log_uuid =
 BLE_UUID128_INIT(0x31,0x4c,0x44,0x53,0x4d,0x4f,0xf4,0xa2,0x91,0x4c,0x2d,0x7a,0x04,0x00,0x6e,0x7b);
static const ble_uuid128_t time_uuid =
 BLE_UUID128_INIT(0x31,0x4c,0x44,0x53,0x4d,0x4f,0xf4,0xa2,0x91,0x4c,0x2d,0x7a,0x05,0x00,0x6e,0x7b);
static const ble_uuid128_t autolock_uuid =
 BLE_UUID128_INIT(0x31,0x4c,0x44,0x53,0x4d,0x4f,0xf4,0xa2,0x91,0x4c,0x2d,0x7a,0x06,0x00,0x6e,0x7b);

static void load_log(void)
{
    nvs_handle_t h;
    size_t n = sizeof(log_buffer);
    log_buffer[0] = 0;
    if (nvs_open("blelog", NVS_READONLY, &h) == ESP_OK) {
        (void)nvs_get_str(h, "records", log_buffer, &n);
        nvs_close(h);
    }
}
static void persist_log(void)
{
    nvs_handle_t h;
    if (nvs_open("blelog", NVS_READWRITE, &h) != ESP_OK) return;
    (void)nvs_set_str(h, "records", log_buffer);
    (void)nvs_commit(h);
    nvs_close(h);
}
static uint32_t next_id(void)
{
    uint32_t id = 1;
    nvs_handle_t h;
    if (nvs_open("blelog", NVS_READWRITE, &h) == ESP_OK) {
        (void)nvs_get_u32(h, "seq", &id);
        id++;
        (void)nvs_set_u32(h, "seq", id);
        (void)nvs_commit(h);
        nvs_close(h);
    }
    return id;
}
static int64_t current_epoch(void)
{
    if (!epoch_base_sec) return 0;
    return epoch_base_sec + (esp_timer_get_time() - epoch_base_us) / 1000000;
}
void ble_key_log_event(const char *method, bool unlocked)
{
    if (!method) method = "Unknown";
    if (!log_buffer[0]) load_log();
    char line[96];
    int64_t epoch = current_epoch();
    snprintf(line, sizeof(line), "%lu|%lld|%.20s|%u\n",
             (unsigned long)next_id(), (long long)epoch, method, unlocked ? 1U : 0U);
    size_t need = strlen(line), have = strlen(log_buffer);
    if (need >= sizeof(log_buffer)) return;
    while (have + need >= sizeof(log_buffer)) {
        char *nl = strchr(log_buffer, '\n');
        if (!nl) { log_buffer[0] = 0; have = 0; break; }
        size_t drop = (size_t)(nl + 1 - log_buffer);
        memmove(log_buffer, log_buffer + drop, have - drop + 1);
        have -= drop;
    }
    memcpy(log_buffer + have, line, need + 1);
    persist_log();
}
void ble_key_set_unlocked(bool unlocked)
{
    status_value = unlocked ? 1 : 0;
    if (status_val_handle) (void)ble_gatts_chr_updated(status_val_handle);
}

static int control_access(uint16_t ch, uint16_t ah, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)ah; (void)arg;
    if (!is_trusted(ch)) return BLE_ATT_ERR_INSUFFICIENT_AUTHEN;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_UNLIKELY;
    uint8_t command[32] = {0};
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om), copied = 0;
    if (!len || len >= sizeof(command)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    int rc = ble_hs_mbuf_to_flat(ctxt->om, command, sizeof(command)-1, &copied);
    if (rc || copied != len) return BLE_ATT_ERR_UNLIKELY;
    command[copied] = 0;
    app_event_t event = {0};
    if (!strcmp((char *)command, "OPEN")) event.type = EVT_BLE_UNLOCK;
    else if (!strcmp((char *)command, "LOCK")) event.type = EVT_BLE_LOCK;
    else return BLE_ATT_ERR_INSUFFICIENT_AUTHEN;
    if (!g_event_q || xQueueSend(g_event_q, &event, 0) != pdTRUE)
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    return 0;
}
static int status_access(uint16_t ch, uint16_t ah, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)ch; (void)ah; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) return BLE_ATT_ERR_UNLIKELY;
    return os_mbuf_append(ctxt->om, &status_value, sizeof(status_value)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}
static int autolock_access(uint16_t ch, uint16_t ah, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)ah; (void)arg;
    if (!is_trusted(ch)) return BLE_ATT_ERR_INSUFFICIENT_AUTHEN;
    uint8_t v = autolock_s;
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
        return os_mbuf_append(ctxt->om, &v, 1) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_UNLIKELY;
    if (OS_MBUF_PKTLEN(ctxt->om) != 1) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    if (os_mbuf_copydata(ctxt->om, 0, 1, &v) != 0 || v < AUTOLOCK_MIN_S || v > AUTOLOCK_MAX_S)
        return BLE_ATT_ERR_UNLIKELY;
    nvs_handle_t h;
    if (nvs_open("blecfg", NVS_READWRITE, &h) != ESP_OK) return BLE_ATT_ERR_UNLIKELY;
    esp_err_t err = nvs_set_u8(h, "autolock", v);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) return BLE_ATT_ERR_UNLIKELY;
    autolock_s = v;
    return 0;
}
static int log_access(uint16_t ch, uint16_t ah, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)ch; (void)ah; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) return BLE_ATT_ERR_READ_NOT_PERMITTED;
    if (!log_buffer[0]) load_log();
    /* NimBLE tu cat theo offset khi doc dai: luon tra ve toan bo gia tri. */
    return os_mbuf_append(ctxt->om, log_buffer, strlen(log_buffer)) == 0
        ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}
static int time_access(uint16_t ch, uint16_t ah, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)ch; (void)ah; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_UNLIKELY;
    char b[20] = {0};
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om), copied = 0;
    if (!len || len >= sizeof(b)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    if (ble_hs_mbuf_to_flat(ctxt->om, b, sizeof(b)-1, &copied) != 0) return BLE_ATT_ERR_UNLIKELY;
    b[copied] = 0;
    char *end = NULL;
    long long epoch = strtoll(b, &end, 10);
    if (!end || *end || epoch < 1700000000LL || epoch > 4102444800LL) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    epoch_base_sec = epoch;
    epoch_base_us = esp_timer_get_time();
    ESP_LOGI(TAG, "Phone time synchronized");
    return 0;
}

static const struct ble_gatt_svc_def gatt_services[] = {{
 .type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = &service_uuid.u,
 .characteristics = (struct ble_gatt_chr_def[]) {
  {.uuid=&control_uuid.u, .access_cb=control_access, .flags=BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN},
  {.uuid=&status_uuid.u, .access_cb=status_access, .val_handle=&status_val_handle,
   .flags=BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY |
          BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN},
  {.uuid=&log_uuid.u, .access_cb=log_access,
   .flags=BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN},
  {.uuid=&time_uuid.u, .access_cb=time_access,
   .flags=BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN},
  {.uuid=&autolock_uuid.u, .access_cb=autolock_access,
   .flags=BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN |
          BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN},
  {0}
 }}, {0}
};

static void advertise(void);
static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status != 0) advertise();
        else { conn = event->connect.conn_handle; ESP_LOGI(TAG, "Phone connected"); }
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        conn = BLE_HS_CONN_HANDLE_NONE;
        advertise(); return 0;
    case BLE_GAP_EVENT_PASSKEY_ACTION: {
        uint16_t h = event->passkey.conn_handle;
        if (!ble_key_pairing_active() || event->passkey.params.action != BLE_SM_IOACT_DISP) {
            ble_gap_terminate(h, BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        struct ble_sm_io io = {.action = BLE_SM_IOACT_DISP, .passkey = passkey};
        int rc = ble_sm_inject_io(h, &io);
        if (rc) ESP_LOGE(TAG, "Passkey error: %d", rc);
        return 0;
    }
    case BLE_GAP_EVENT_ENC_CHANGE: {
        uint16_t h = event->enc_change.conn_handle;
        bool ok = event->enc_change.status == 0 && is_trusted(h);
        if (ble_key_pairing_active()) {
            ble_key_pairing_stop();   /* moi ma chi dung mot lan */
            pair_screen(ok ? "DA GHEP DOI" : "PAIR THAT BAI", "", 2000, ok ? 0x07E0 : 0xF800);
        }
        if (!ok) ble_gap_terminate(h, BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }
    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        struct ble_gap_conn_desc d;
        if (!ble_key_pairing_active() ||
            ble_gap_conn_find(event->repeat_pairing.conn_handle, &d) != 0)
            return BLE_GAP_REPEAT_PAIRING_IGNORE;
        ble_store_util_delete_peer(&d.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.cur_notify && !is_trusted(event->subscribe.conn_handle))
            ble_gap_terminate(event->subscribe.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise(); return 0;
    default: return 0;
    }
}
static void advertise(void)
{
    if (!synced) return;
    struct ble_hs_adv_fields fields = {0};
    /* Legacy BLE advertising data is limited to 31 bytes.
     * Flags (3 bytes) + complete 128-bit service UUID (18 bytes) already
     * consume 21 bytes. Adding the 13-character complete device name would
     * exceed the limit, so advertise the service UUID here and let the app
     * identify the lock by its service UUID. The GAP device name remains
     * "SmartDoorLock" for GATT/device-name discovery after connection.
     */
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = (ble_uuid128_t *)&service_uuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc) { ESP_LOGE(TAG, "Advertising fields error: %d", rc); return; }
    struct ble_gap_adv_params params = {0};
    params.conn_mode = BLE_GAP_CONN_MODE_UND; params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc && rc != BLE_HS_EALREADY) ESP_LOGE(TAG, "Advertising start error: %d", rc);
}
static void on_sync(void)
{
    int rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc) { ESP_LOGE(TAG, "Address infer error: %d", rc); return; }
    synced = true; advertise();
}
static void on_reset(int reason) { synced = false; ESP_LOGW(TAG, "BLE reset: %d", reason); }
static void nimble_host_task(void *p) { (void)p; nimble_port_run(); nimble_port_freertos_deinit(); }

esp_err_t ble_key_start(void)
{
    load_log();
    load_autolock();
    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) return err;
    ble_hs_cfg.reset_cb = on_reset; ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_DISP_ONLY;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_svc_gap_init(); ble_svc_gatt_init(); ble_svc_gap_device_name_set(BLE_DEVICE_NAME);
    int rc = ble_gatts_count_cfg(gatt_services);
    if (!rc) rc = ble_gatts_add_svcs(gatt_services);
    if (rc) return ESP_FAIL;
    ble_store_config_init();
    nimble_port_freertos_init(nimble_host_task);
    ESP_LOGI(TAG, "BLE Smart Key + status/log service ready");
    return ESP_OK;
}
