#include <string.h>
#include <stdio.h>
#include "events.h"
#include "ble_key.h"
#include "readers.h"
#include "pins.h"
#include "app_config.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "nvs.h"

static const char *TAG = "fsm";

typedef enum {
    ST_HOME, ST_FACE_SCAN, ST_FACE_ENROLL, ST_ADMIN_AUTH,
    ST_MENU, ST_NEW_PIN, ST_NEW_ADMIN, ST_CARD, ST_FP_ID, ST_FP_BUSY
} st_t;

static uint32_t fp_session;
static st_t st = ST_HOME;
static char door_pin[PIN_LEN + 1];
static char admin_pin[ADMIN_PIN_LEN + 1];
static char buf[16];
static int  len = 0, menu_idx = 0, fail_count = 0;
static bool unlocked = false, locked_out = false;
static int64_t unlock_deadline = 0, lockout_until = 0, blocked_until = 0;
static int64_t idle_deadline = 0, star_t = 0;

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

/* ---------- NVS: lưu PIN ---------- */
static void load_pins(void)
{
    strlcpy(door_pin, DEFAULT_PIN, sizeof door_pin);
    strlcpy(admin_pin, DEFAULT_ADMIN_PIN, sizeof admin_pin);
    nvs_handle_t h;
    if (nvs_open("lock", NVS_READONLY, &h) != ESP_OK) return;
    char tmp[16];
    size_t n = sizeof tmp;
    if (nvs_get_str(h, "pin", tmp, &n) == ESP_OK && strlen(tmp) == PIN_LEN)
        strlcpy(door_pin, tmp, sizeof door_pin);
    n = sizeof tmp;
    if (nvs_get_str(h, "admin", tmp, &n) == ESP_OK && strlen(tmp) == ADMIN_PIN_LEN)
        strlcpy(admin_pin, tmp, sizeof admin_pin);
    nvs_close(h);
}

static void save_str(const char *key, const char *val)
{
    nvs_handle_t h;
    if (nvs_open("lock", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, key, val);
    nvs_commit(h);
    nvs_close(h);
}

/* ---------- Tiện ích ---------- */
static void ui_send(ui_type_t t, int v, uint16_t col, const char *l1, const char *l2)
{
    ui_cmd_t c;
    memset(&c, 0, sizeof c);
    c.type = t; c.value = v; c.color = col;
    if (l1) strlcpy(c.l1, l1, sizeof c.l1);
    if (l2) strlcpy(c.l2, l2, sizeof c.l2);
    xQueueSend(g_ui_q, &c, 0);
}

static uint32_t face_session;
static bool face_cmd(face_cmd_type_t t)
{
    face_cmd_t c = {.type=t, .session=++face_session};
    return xQueueSend(g_face_cmd_q, &c, 0) == pdTRUE;
}

static void entry_reset(void) { len = 0; buf[0] = 0; }

static int target_len(void)
{
    if (st == ST_FP_ID) return 2;
    return (st == ST_ADMIN_AUTH || st == ST_NEW_ADMIN) ? ADMIN_PIN_LEN : PIN_LEN;
}

static void show_entry(void)
{
    const char *title = "MAT KHAU ADMIN";
    if (st == ST_FP_ID) title = "ID VAN (01-99)";
    if (st == ST_NEW_PIN)        title = "PIN CUA MOI";
    else if (st == ST_NEW_ADMIN) title = "ADMIN MOI";
    ui_send(UI_ENTRY, len | (target_len() << 8), 0, title, "*: huy");
}

static void go_home(void)
{
    ble_key_pairing_stop();
    if (st == ST_FACE_SCAN || st == ST_FACE_ENROLL) {
        face_cmd(FACE_CMD_IDLE);
    }
    st = ST_HOME;
    entry_reset();
    star_t = 0;
    ui_send(UI_HOME, 0, 0, NULL, NULL);
}

static void start_face_scan(void)
{
    entry_reset();
    star_t = 0;
    st = ST_FACE_SCAN;
    idle_deadline = now_ms() + FACE_SCAN_TIMEOUT_MS + 1000; // dự phòng nếu face_task dừng
    if (!face_cmd(FACE_CMD_SCAN)) { go_home(); ui_send(UI_MESSAGE,1200,0xF800,"CAMERA BAN",NULL); return; }
    ui_send(UI_CAMERA, 0, 0, "Nhin camera...", NULL);
}

static void show_menu(void) { ui_send(UI_MENU, menu_idx, 0, NULL, NULL); }

/* ---------- Mở cửa / sai ---------- */
// Position servo on the former relay output. Camera uses timer/channel 0.
#define SERVO_GPIO       3
#define SERVO_LOCK_US    1200
#define SERVO_UNLOCK_US  2200
#define SERVO_PERIOD_US  20000

static uint32_t servo_duty(unsigned pulse_us)
{
    return (pulse_us * 8192U + SERVO_PERIOD_US / 2) / SERVO_PERIOD_US;
}

static void servo_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_1,
        .duty_resolution = LEDC_TIMER_13_BIT,
        .freq_hz = 50,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    ledc_channel_config_t channel = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1,
        .timer_sel = LEDC_TIMER_1,
        .duty = servo_duty(SERVO_LOCK_US),
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
}

static bool servo_position(unsigned pulse_us)
{
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, servo_duty(pulse_us));
    if (err == ESP_OK)
        err = ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "Servo PWM (%u us): %s", pulse_us, esp_err_to_name(err));
    return err == ESP_OK;
}

static void unlock(const char *who)
{
    if (!servo_position(SERVO_UNLOCK_US)) {
        ui_send(UI_MESSAGE, 0, 0xF800, "LOI SERVO", "Mo cua that bai");
        return;
    }
    if (st == ST_FACE_SCAN || st == ST_FACE_ENROLL) {
        face_cmd(FACE_CMD_IDLE);
    }
    st = ST_HOME;
    entry_reset();
    star_t = 0;
    unlocked = true;
    unlock_deadline = now_ms() + ble_key_unlock_ms();
    fail_count = 0;
    ESP_LOGI(TAG, "UNLOCK by %s", who);
    ble_key_set_unlocked(true);
    ble_key_log_event(who, true);
    ui_send(UI_HOME, 0, 0, NULL, NULL);
    ui_send(UI_MESSAGE, 0, 0x07E0, "CUA DA MO", "Xin moi vao");
    // TODO: ghi log NVS
}

static void fail(const char *who, bool count_it)
{
    ESP_LOGW(TAG, "FAIL %s", who);
    st = ST_HOME;
    entry_reset();
    ui_send(UI_HOME, 0, 0, NULL, NULL);
    blocked_until = now_ms() + FAIL_COOLDOWN_MS;
    if (count_it && ++fail_count >= MAX_FAIL) {
        locked_out = true;
        lockout_until = now_ms() + LOCKOUT_MS;
        gpio_set_level(PIN_BUZZER, 1);
        return;
    }
    char l2[24];
    if (count_it) snprintf(l2, sizeof l2, "Con lai %d lan", MAX_FAIL - fail_count);
    else          strlcpy(l2, who, sizeof l2);
    ui_send(UI_MESSAGE, 0, 0xF800, "Xac thuc sai", l2);
}

/* ---------- Menu ---------- */
static void menu_move(int d)
{
    menu_idx = (menu_idx + MENU_COUNT + d) % MENU_COUNT;
    show_menu();
}

static void menu_select(void)
{
    switch (menu_idx) {
    case 0:   // đăng ký khuôn mặt
        st = ST_FACE_ENROLL;
        idle_deadline = now_ms() + ENROLL_TIMEOUT_MS + 1000;
        if (!face_cmd(FACE_CMD_ENROLL)) { st=ST_MENU; ui_send(UI_MESSAGE,1200,0xF800,"CAMERA BAN",NULL); break; }
        ui_send(UI_CAMERA, 0, 0, "Dang ky mat...", NULL);
        break;
    case 1:   // xóa hết khuôn mặt
        if (face_cmd(FACE_CMD_CLEAR)) ui_send(UI_MESSAGE, 1000, 0xFFE0, "DANG XOA...", NULL);
        else ui_send(UI_MESSAGE,1200,0xF800,"CAMERA BAN",NULL);
        break;
    case 2:   // đổi PIN cửa
        st = ST_NEW_PIN; entry_reset(); show_entry();
        break;
    case 3:   // đổi mật khẩu admin
        st = ST_NEW_ADMIN; entry_reset(); show_entry();
        break;
    case 4: case 5:
        st = ST_CARD;
        ui_send(UI_MESSAGE, IDLE_MENU_MS, 0xFFE0, "QUET THE", "*: huy");
        break;
    case 6: case 7:
        st = ST_FP_ID;
        entry_reset(); show_entry();
        break;
    case 8:
        idle_deadline = now_ms() + 60000;
        ble_key_pairing_start();
        break;
    case 9:
        ble_key_forget_all();
        ui_send(UI_MESSAGE, 2000, 0xFFE0, "DA XOA", "Tat ca dien thoai");
        break;
    default:  // thoát
        go_home();
        break;
    }
}

/* ---------- Phím ---------- */
static void on_digit(char k)
{
    int target = target_len();
    if (len >= target) return;
    buf[len++] = k; buf[len] = 0;

    if (st == ST_HOME) ui_send(UI_PIN_DOTS, len, 0, NULL, NULL);
    else               show_entry();
    if (len < target) return;

    char tmp[16];
    strlcpy(tmp, buf, sizeof tmp);
    entry_reset();

    switch (st) {
    case ST_HOME:
        if (strcmp(tmp, door_pin) == 0) {
            #if REQUIRE_PIN_FOR_FACE
            start_face_scan();
            #else
            unlock("PIN");
            #endif
        } else {
            fail("PIN", true);
        }
        break;
    case ST_ADMIN_AUTH:
        if (strcmp(tmp, admin_pin) == 0) {
            fail_count = 0;
            st = ST_MENU; menu_idx = 0; show_menu();
        } else {
            fail("Admin", true);
        }
        break;
    case ST_FP_ID: {
        int id = (tmp[0]-'0')*10 + tmp[1]-'0';
        bool enroll = menu_idx == 6;
        finger_job_t job = {.id=id, .enroll=enroll, .session=++fp_session};
        st = ST_MENU;
        show_menu();
        if (!id || (enroll && finger_allowed(id))) {
            ui_send(UI_MESSAGE,0,0xF800,"ID KHONG HOP LE","Chon ID trong");
            break;
        }
        // Revoke before changing sensor flash. An interrupted write must never grant access.
        if (finger_permission(id,false) != ESP_OK || xQueueSend(g_finger_jobs,&job,0) != pdTRUE) {
            ui_send(UI_MESSAGE,0,0xF800,"THAO TAC LOI","Thu lai");
            break;
        }
        st = ST_FP_BUSY;
        idle_deadline = now_ms()+32000;
        ui_send(UI_MESSAGE,32000,0xFFE0,enroll ? "DAT NGON TAY" : "DANG XOA","Vui long cho");
        break;
    }
    case ST_NEW_PIN:
        strlcpy(door_pin, tmp, sizeof door_pin);
        save_str("pin", tmp);
        st = ST_MENU; show_menu();
        ui_send(UI_MESSAGE, 0, 0x07E0, "DA DOI PIN", "PIN cua moi");
        break;
    case ST_NEW_ADMIN:
        strlcpy(admin_pin, tmp, sizeof admin_pin);
        save_str("admin", tmp);
        st = ST_MENU; show_menu();
        ui_send(UI_MESSAGE, 0, 0x07E0, "DA DOI MK", "Mat khau admin");
        break;
    default: break;
    }
}

static void on_key(char k)
{
    if (st == ST_FP_BUSY ||
    ((st == ST_CARD || st == ST_FACE_SCAN || st == ST_FACE_ENROLL) && k != '*')) return;
    if (st == ST_MENU && ble_key_pairing_active()) {
        if (k == '*') {                       // huy ghep doi
            ble_key_pairing_stop();
            ui_send(UI_MESSAGE, 800, 0xFFE0, "HUY PAIR", NULL);
        }
        return;
    }
    int64_t t = now_ms();
    idle_deadline = t + (st == ST_HOME ? IDLE_HOME_MS : IDLE_MENU_MS);

    if (k >= '0' && k <= '9') {
        if (st == ST_MENU) {                 // 2 = lên, 8 = xuống
            if (k == '2') menu_move(-1);
            else if (k == '8') menu_move(+1);
            return;
        }
        star_t = 0;
        on_digit(k);
        return;
    }

    switch (st) {
    case ST_HOME:
        if (k == '*') {                      // hủy PIN đang gõ, bắt đầu chuỗi *#
            entry_reset();
            ui_send(UI_PIN_DOTS, 0, 0, NULL, NULL);
            star_t = t;
        } else if (k == '#') {
            if (star_t && (t - star_t) < STAR_HASH_MS) {
                st = ST_ADMIN_AUTH; entry_reset(); show_entry();
                idle_deadline = t + IDLE_MENU_MS;
            } else if (len == 0 && !unlocked) {
                #if REQUIRE_PIN_FOR_FACE
                ui_send(UI_MESSAGE, 1200, 0xFFE0, "NHAP PIN TRUOC", "Sau do quet mat");
                #else
                start_face_scan();
                #endif
            }
            star_t = 0;
        } else {
            star_t = 0;
        }
        break;
    case ST_MENU:
        if (k == 'A') menu_move(-1);
        else if (k == 'B') menu_move(+1);
        else if (k == '#') menu_select();
        else if (k == '*') go_home();
        break;
    case ST_FACE_SCAN:
        if (k == '*') go_home();
        break;
    case ST_FACE_ENROLL:
        if (k == '*') {
            face_cmd(FACE_CMD_IDLE);
            st = ST_MENU;
            show_menu();
        }
        break;
    default:                                 // đang nhập mật khẩu / PIN mới
        if (k == '*') {
            entry_reset();
            if (st == ST_ADMIN_AUTH) { go_home(); }
            else { st = ST_MENU; show_menu(); }
        }
        break;
    }
}

/* ---------- Task ---------- */
void fsm_task(void *arg)
{
    load_pins();

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_BUZZER),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    servo_init();
    ble_key_set_unlocked(false);
    gpio_set_level(PIN_BUZZER, 0);
    esp_task_wdt_add(NULL);
    ui_send(UI_HOME, 0, 0, NULL, NULL);

    int last_secs = -1;
    for (;;) {
        app_event_t e;
        if (xQueueReceive(g_event_q, &e, pdMS_TO_TICKS(50)) == pdTRUE && !locked_out) {
            bool ok = (st == ST_HOME) && !unlocked && now_ms() >= blocked_until;
            char l2[24];
            if (((e.type >= EVT_FACE_MATCH && e.type <= EVT_FACE_ENROLL_FAIL) ||
                 e.type == EVT_FACE_CLEAR_DONE) && e.session != face_session) continue;
            switch (e.type) {
            case EVT_FACE_CLEAR_DONE:
                if (st == ST_MENU) ui_send(UI_MESSAGE,1500,0xFFE0,"DA CHAY LENH XOA","Kiem tra lai");
                break;
            case EVT_KEY:            on_key(e.key); break;
            case EVT_RFID:
                if (st == ST_CARD && now_ms() < idle_deadline) {
                    bool add = menu_idx == 4;
                    esp_err_t err = card_update(e.uid,add);
                    st = ST_MENU; show_menu();
                    ui_send(UI_MESSAGE,0,err == ESP_OK ? 0x07E0 : 0xF800,
                            err == ESP_OK ? (add ? "DA THEM THE" : "DA XOA THE") : "THAO TAC LOI",NULL);
                } else if (ok) {
                    if (card_allowed(e.uid)) unlock("RFID");
                    else fail("The la",false);
                }
                break;
            case EVT_FP_PROGRESS:
                if (st == ST_FP_BUSY && e.session == fp_session)
                    ui_send(UI_MESSAGE,20000,0xFFE0,e.id == 1 ? "NHAC NGON TAY" : "CHAM LAI N.TAY",NULL);
                break;
            case EVT_FP_DONE: case EVT_FP_ERROR:
                if (st == ST_FP_BUSY && e.session == fp_session && now_ms() < idle_deadline) {
                    bool enroll = menu_idx == 6;
                    bool done = e.type == EVT_FP_DONE && (!enroll || finger_permission(e.id,true) == ESP_OK);
                    st = ST_MENU; show_menu();
                    idle_deadline = now_ms()+IDLE_MENU_MS;
                    snprintf(l2,sizeof l2,"ID %02d",(int)e.id);
                    ui_send(UI_MESSAGE,0,done ? 0x07E0 : 0xF800,
                            done ? (enroll ? "DA THEM VAN TAY" : "DA XOA VAN TAY") : "THAO TAC LOI",l2);
                }
                break;
            case EVT_FINGER_MATCH:
                if (ok) {
                    if (finger_allowed(e.id)) unlock("Van tay");
                    else fail("Van tay",true);
                }
                break;
            case EVT_FINGER_FAIL:    if (ok) fail("Van tay", true); break;
            case EVT_FACE_MATCH:
                if (st == ST_FACE_SCAN && !unlocked && now_ms() >= blocked_until && now_ms() < idle_deadline - 1000)
                    unlock("Khuon mat");
                break;
            case EVT_FACE_TIMEOUT:
                if (st == ST_FACE_SCAN) {
                    go_home();
                    ui_send(UI_MESSAGE, 1200, 0xFFE0, "HET GIO QUET", "Thu lai sau");
                }
                break;
            case EVT_FACE_ENROLLED:
                if (st == ST_FACE_ENROLL) {
                    st = ST_MENU; show_menu();
                    idle_deadline = now_ms() + IDLE_MENU_MS;
                    snprintf(l2, sizeof l2, "ID: %d", (int)e.id);
                    ui_send(UI_MESSAGE, 0, 0x07E0, "NHAN DIEN SAU LUU", l2);
                }
                break;
            case EVT_FACE_ENROLL_FAIL:
                if (st == ST_FACE_ENROLL) {
                    st = ST_MENU; show_menu();
                    idle_deadline = now_ms() + IDLE_MENU_MS;
                    ui_send(UI_MESSAGE, 0, 0xF800, "CHUA XAC NHAN", "Thu lai tu menu");
                }
                break;
            case EVT_BLE_UNLOCK:
                if (ok && len == 0 && (!star_t || now_ms()-star_t >= STAR_HASH_MS))
                    unlock("BLE App");
                else
                    ESP_LOGW(TAG, "BLE unlock rejected by FSM state");
                break;
            case EVT_BLE_LOCK:
                if (st == ST_HOME && unlocked) {
                    if (servo_position(SERVO_LOCK_US)) {
                        unlocked = false;
                        ble_key_set_unlocked(false);
                        ble_key_log_event("BLE App", false);
                        ui_send(UI_HOME, 0, 0, NULL, NULL);
                        ESP_LOGI(TAG, "LOCK by BLE App");
                    }
                } else {
                    ESP_LOGW(TAG, "BLE lock rejected by FSM state");
                }
                break;
            }
        }

        int64_t t = now_ms();
        if (unlocked && t >= unlock_deadline) {
            if (servo_position(SERVO_LOCK_US)) {
                unlocked = false;
                ble_key_set_unlocked(false);
                ble_key_log_event("Auto lock", false);
                if (st == ST_HOME) ui_send(UI_HOME, 0, 0, NULL, NULL);
            } else {
                unlock_deadline = t + 1000;
                if (st == ST_HOME) ui_send(UI_MESSAGE, 1000, 0xF800, "LOI SERVO", "Thu khoa lai");
            }
        }
        if ((st != ST_HOME || len > 0) && t > idle_deadline) go_home();

        if (locked_out) {
            int secs = (int)((lockout_until - t + 999) / 1000);
            if (secs != last_secs && secs > 0) { last_secs = secs; ui_send(UI_LOCKOUT, secs, 0, NULL, NULL); }
            if (t >= lockout_until) {
                locked_out = false; fail_count = 0; last_secs = -1;
                gpio_set_level(PIN_BUZZER, 0);
                ui_send(UI_HOME, 0, 0, NULL, NULL);
            }
        }
        esp_task_wdt_reset();
    }
}
