#include "keypad.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "i2c_bus.h"
#include "pins.h"
#include "app_config.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

static const char *TAG = "keypad";

/* Keypad 3x4 qua PCF8574. Bang noi day nam o pins.h (KEYPAD_ROW_PINS / KEYPAD_COL_PINS),
   so la chi so chan PCF8574 (P0..P7). Quet: keo MOT chan hang xuong 0, doc cac chan cot. */
static const uint8_t ROW_PIN[KEYPAD_ROWS] = KEYPAD_ROW_PINS;
static const uint8_t COL_PIN[KEYPAD_COLS] = KEYPAD_COL_PINS;
static const char keymap[KEYPAD_ROWS][KEYPAD_COLS] = {
    {'1', '2', '3'},
    {'4', '5', '6'},
    {'7', '8', '9'},
    {'*', '0', '#'}
};

static i2c_master_dev_handle_t dev;
static int s_err_cnt = 0;

static esp_err_t pcf_write(uint8_t v) { return i2c_master_transmit(dev, &v, 1, 20); }
static esp_err_t pcf_read(uint8_t *v) { return i2c_master_receive(dev, v, 1, 20); }

static void note_err(esp_err_t e)
{
    if (e == ESP_OK) { s_err_cnt = 0; return; }
    if (++s_err_cnt % 100 == 1) ESP_LOGW(TAG, "I2C loi: %s (lien tiep %d lan)", esp_err_to_name(e), s_err_cnt);
}

void keypad_init(void)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PCF_KEYPAD_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus_get(), &cfg, &dev));

    if (i2c_master_probe(i2c_bus_get(), PCF_KEYPAD_ADDR, 50) == ESP_OK) {
        ESP_LOGI(TAG, "PCF8574 0x%02X phan hoi OK", PCF_KEYPAD_ADDR);
    } else {
        ESP_LOGE(TAG, "PCF8574 0x%02X KHONG phan hoi: kiem tra SDA=%d SCL=%d, dia chi A0-A2 (PCF8574A la 0x38), tro keo 4.7k",
                 PCF_KEYPAD_ADDR, PIN_I2C_SDA, PIN_I2C_SCL);
    }
#if KEYPAD_DIAG
    ESP_LOGW(TAG, "KEYPAD_DIAG=1: quet bus I2C...");
    for (uint8_t a = 0x08; a < 0x78; a++)
        if (i2c_master_probe(i2c_bus_get(), a, 20) == ESP_OK) ESP_LOGW(TAG, "  thay thiet bi o 0x%02X", a);
#endif
    pcf_write(0xFF);
}

/* Tra ve chi so phim (hang*COLS+cot), hoac -1 neu khong co phim / nhieu phim cung luc (tranh ghost). */
static int scan_raw(void)
{
    int found = -1, count = 0;
    for (int r = 0; r < KEYPAD_ROWS; r++) {
        esp_err_t e = pcf_write((uint8_t)(0xFF & ~(1u << ROW_PIN[r])));
        note_err(e);
        if (e != ESP_OK) return -1;
        esp_rom_delay_us(100);
        uint8_t in = 0xFF;
        e = pcf_read(&in);
        note_err(e);
        if (e != ESP_OK) { pcf_write(0xFF); return -1; }
        for (int c = 0; c < KEYPAD_COLS; c++) {
            if (!(in & (1u << COL_PIN[c]))) { found = r * KEYPAD_COLS + c; count++; }
        }
    }
    pcf_write(0xFF);
    return (count == 1) ? found : -1;
}

char keypad_read(void)
{
    static int stable = -1;      // trang thai da xac nhan
    static int cand = -1;        // ung vien dang dem
    static int cnt = 0;
    int raw = scan_raw();

    if (raw == cand) { if (cnt < 255) cnt++; }
    else { cand = raw; cnt = 1; }

    if (cnt >= KEYPAD_DEBOUNCE_SCANS && cand != stable) {
        stable = cand;
        if (stable >= 0) return keymap[stable / KEYPAD_COLS][stable % KEYPAD_COLS];
    }
    return 0;
}

/* ---------- Chan doan: bam tung phim, ghi lai cap chan duoc log ra ---------- */
void keypad_diag_poll(void)
{
    static uint64_t prev = 0, logged = 0;
    uint64_t sig = 0;
    for (int p = 0; p < 8; p++) {
        if (pcf_write((uint8_t)(0xFF & ~(1u << p))) != ESP_OK) return;
        esp_rom_delay_us(100);
        uint8_t in = 0xFF;
        if (pcf_read(&in) != ESP_OK) { pcf_write(0xFF); return; }
        for (int q = 0; q < 8; q++) {
            if (q != p && !(in & (1u << q))) {
                int a = p < q ? p : q, b = p < q ? q : p;
                sig |= 1ULL << (a * 8 + b);
            }
        }
    }
    pcf_write(0xFF);

    if (sig == prev && sig != logged) {          // 2 lan quet lien tiep giong nhau moi log
        logged = sig;
        if (!sig) { ESP_LOGI(TAG, "DIAG: nha phim"); return; }
        char msg[96]; int n = 0;
        for (int a = 0; a < 8; a++)
            for (int b = a + 1; b < 8; b++)
                if (sig & (1ULL << (a * 8 + b)))
                    n += snprintf(msg + n, sizeof msg - n, " P%d-P%d", a, b);
        ESP_LOGW(TAG, "DIAG: dang noi:%s", msg);
    }
    prev = sig;
}