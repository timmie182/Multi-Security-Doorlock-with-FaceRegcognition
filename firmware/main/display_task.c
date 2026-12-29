#include <string.h>
#include <stdio.h>
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "events.h"
#include "pins.h"
#include "app_config.h"
#include "preview.h"
#include "font8x8_basic.h"

static const char *TAG = "ui";

#define STRIP_ROWS      24                 // 24 dòng x 240 px x 2 byte = 11.5 KB (bộ đệm DMA)
#define STATUS_Y        PREVIEW_H          // thanh trạng thái bắt đầu từ y=180
#define MSG_DEFAULT_MS  1500
#define MIN(a, b)       ((a) < (b) ? (a) : (b))

#define C_BLACK   0x0000
#define C_WHITE   0xFFFF
#define C_RED     0xF800
#define C_YELLOW  0xFFE0
#define C_CYAN    0x07FF
#define C_GRAY    0x8410

typedef enum { M_HOME, M_CAMERA, M_MESSAGE, M_ENTRY, M_MENU, M_LOCKOUT } ui_mode_t;

static const char *MENU_ITEMS[MENU_COUNT] = {
    "Dang ky mat", "Xoa het mat", "Doi PIN cua", "Doi PIN admin", "Them the", "Xoa the", "Them van tay", "Xoa van tay", "Pair BLE", "Xoa ghep doi"
};

static esp_lcd_panel_handle_t s_panel;
static SemaphoreHandle_t      s_buf_free;   // bộ đệm DMA đang rảnh
static uint16_t              *s_dma;

static ui_mode_t s_mode = M_HOME, s_prev = M_HOME;
static int       s_menu_idx = 0, s_pin_cnt = 0;
static uint32_t  s_last_seq = 0;
static int64_t   s_msg_until = 0;
static char      s_face_l1[24] = "Dang khoi dong";
static ui_cmd_t  s_last_entry;

static inline uint16_t be(uint16_t c) { return __builtin_bswap16(c); }
static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

/* ---------- Mức thấp ---------- */
static bool on_trans_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *ed, void *ctx)
{
    BaseType_t hp = pdFALSE;
    xSemaphoreGiveFromISR(s_buf_free, &hp);
    return hp == pdTRUE;
}

static void buf_acquire(void) { xSemaphoreTake(s_buf_free, pdMS_TO_TICKS(200)); }

static void lcd_flush(int x, int y, int w, int h)
{
    esp_lcd_panel_draw_bitmap(s_panel, x, y, x + w, y + h, s_dma);
}

static void lcd_init(void)
{
    spi_bus_config_t bus = {
        .sclk_io_num = PIN_LCD_SCLK,
        .mosi_io_num = PIN_LCD_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_WIDTH * STRIP_ROWS * 2 + 16,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = PIN_LCD_DC,
        .cs_gpio_num = PIN_LCD_CS,
        .pclk_hz = LCD_SPI_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,                       // module không CS thường chạy mode 3; thử 0 nếu hình sai
        .trans_queue_depth = 4,
        .on_color_trans_done = on_trans_done,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_cfg, &io));

    esp_lcd_panel_dev_config_t pcfg = {
        .reset_gpio_num = PIN_LCD_RST,       // -1 -> software reset
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,   // đỏ/xanh bị ngược thì đổi sang BGR
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io, &pcfg, &s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(s_panel, true));   // màu bị âm bản thì đổi thành false
    // Hình bị lật/xoay: esp_lcd_panel_swap_xy() / esp_lcd_panel_mirror()
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));
}

/* ---------- Vẽ ---------- */
static void lcd_fill(int x, int y, int w, int h, uint16_t color)
{
    uint16_t px = be(color);
    for (int yy = y; yy < y + h; yy += STRIP_ROWS) {
        int rows = MIN(STRIP_ROWS, y + h - yy);
        buf_acquire();
        for (int i = 0; i < w * rows; i++) s_dma[i] = px;
        lcd_flush(x, yy, w, rows);
    }
}

// Vẽ một dòng chữ rộng đủ 240 px (nền bg), scale 1..3.
static void lcd_line(int y, const char *s, int scale, uint16_t fg, uint16_t bg, bool center)
{
    if (scale < 1) scale = 1;
    if (scale > 3) scale = 3;
    const int cw = 8 * scale, h = 8 * scale;
    int n = (int)strlen(s);
    if (n * cw > LCD_WIDTH) n = LCD_WIDTH / cw;
    const int x0 = center ? (LCD_WIDTH - n * cw) / 2 : 0;
    const uint16_t f = be(fg), b = be(bg);

    buf_acquire();
    for (int r = 0; r < h; r++) {
        uint16_t *row = s_dma + r * LCD_WIDTH;
        for (int c = 0; c < LCD_WIDTH; c++) {
            uint16_t v = b;
            if (c >= x0 && c < x0 + n * cw) {
                int rel = c - x0;
                uint8_t ch = (uint8_t)s[rel / cw];
                if (ch > 127) ch = '?';
                uint8_t bits = font8x8_basic[ch][r / scale];
                if ((bits >> ((rel % cw) / scale)) & 1) v = f;
            }
            row[c] = v;
        }
    }
    lcd_flush(0, y, LCD_WIDTH, h);
}

static void draw_home_pin(void)
{
    char l2[24];
    if (s_pin_cnt > 0) {
        int n = MIN(s_pin_cnt, 8);
        strcpy(l2, "PIN: ");
        memset(l2 + 5, '*', n);
        l2[5 + n] = 0;
        lcd_line(76, l2, 2, C_YELLOW, C_BLACK, true);
    } else {
        lcd_line(76, "Nhap PIN / The", 2, C_GRAY, C_BLACK, true);
    }
}

static void draw_status(void)
{
    lcd_line(STATUS_Y + 6, s_face_l1, 2, C_WHITE, C_BLACK, true);
    lcd_line(STATUS_Y + 34, "*: Huy quet", 2, C_GRAY, C_BLACK, true);
}

static void enter_home(void)
{
    s_mode = M_HOME;
    lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, C_BLACK);
    lcd_line(24, "KHOA CUA", 3, C_CYAN, C_BLACK, true);
    draw_home_pin();
#if REQUIRE_PIN_FOR_FACE
    lcd_line(114, "PIN -> Quet mat", 2, C_CYAN, C_BLACK, true);
#else
    lcd_line(114, "#: Quet mat", 2, C_CYAN, C_BLACK, true);
#endif
    lcd_line(148, "Quet van tay", 2, C_WHITE, C_BLACK, true);
    lcd_line(200, "*#: Menu admin", 2, C_GRAY, C_BLACK, true);
}

static void enter_camera(void)
{
    s_mode = M_CAMERA;
    s_last_seq = 0;                          // ép vẽ lại camera ngay khi có khung hình mới
    lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, C_BLACK);
    draw_status();
}

static void draw_preview(void)
{
    uint32_t seq = preview_seq();
    if (seq == 0 || seq == s_last_seq) return;
    s_last_seq = seq;
    for (int y = 0; y < PREVIEW_H; y += STRIP_ROWS) {
        int rows = MIN(STRIP_ROWS, PREVIEW_H - y);
        buf_acquire();
        if (!preview_copy_rows(s_dma, y, rows)) { xSemaphoreGive(s_buf_free); return; }
        lcd_flush(0, y, PREVIEW_W, rows);
    }
}

static void draw_message(const ui_cmd_t *c)
{
    lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, C_BLACK);
    int sc = (strlen(c->l1) * 24 > LCD_WIDTH) ? 2 : 3;
    lcd_line(80, c->l1, sc, c->color ? c->color : C_WHITE, C_BLACK, true);
    lcd_line(140, c->l2, 2, C_WHITE, C_BLACK, true);
}

static void draw_entry(const ui_cmd_t *c)
{
    int cnt = c->value & 0xFF, total = (c->value >> 8) & 0xFF;
    if (total > 8) total = 8;
    char dots[12];
    for (int i = 0; i < total; i++) dots[i] = (i < cnt) ? '*' : '_';
    dots[total] = 0;
    lcd_line(50, c->l1, 2, C_YELLOW, C_BLACK, true);
    lcd_line(100, dots, 3, C_WHITE, C_BLACK, true);
    lcd_line(170, c->l2, 2, C_GRAY, C_BLACK, true);
}

static void draw_menu(void)
{
    lcd_line(6, "MENU ADMIN", 2, C_CYAN, C_BLACK, true);
    for (int i = 0; i < MENU_COUNT; i++) {
        char t[24];
        snprintf(t, sizeof t, "%c%s", i == s_menu_idx ? '>' : ' ', MENU_ITEMS[i]);
        bool sel = (i == s_menu_idx);
        lcd_line(30 + i * 18, t, 2, sel ? C_BLACK : C_WHITE, sel ? C_CYAN : C_BLACK, false);
    }
    lcd_line(214, "2/8:len/xuong #:chon *:thoat", 1, C_GRAY, C_BLACK, false);
}

static void restore_prev(void)
{
    switch (s_prev) {
    case M_MENU:
        s_mode = M_MENU;
        lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, C_BLACK);
        draw_menu();
        break;
    case M_ENTRY:
        s_mode = M_ENTRY;
        lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, C_BLACK);
        draw_entry(&s_last_entry);
        break;
    case M_CAMERA:
        enter_camera();
        break;
    default:
        enter_home();
        break;
    }
}

/* ---------- Xử lý lệnh từ queue ---------- */
static void handle(const ui_cmd_t *c)
{
    switch (c->type) {
    case UI_HOME:
        s_pin_cnt = 0;
        enter_home();
        break;
    case UI_CAMERA:
        s_pin_cnt = 0;
        if (c->l1[0]) strlcpy(s_face_l1, c->l1, sizeof s_face_l1);
        enter_camera();
        break;
    case UI_STATUS:
        strlcpy(s_face_l1, c->l1, sizeof s_face_l1);
        if (s_mode == M_CAMERA) draw_status();
        break;
    case UI_PIN_DOTS:
        s_pin_cnt = c->value;
        if (s_mode == M_HOME) draw_home_pin();
        break;
    case UI_MESSAGE:
        if (s_mode != M_MESSAGE) s_prev = s_mode;
        s_mode = M_MESSAGE;
        s_msg_until = now_ms() + (c->value > 0 ? c->value : MSG_DEFAULT_MS);
        draw_message(c);
        break;
    case UI_ENTRY:
        if (s_mode != M_ENTRY) lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, C_BLACK);
        s_mode = M_ENTRY;
        s_last_entry = *c;
        draw_entry(c);
        break;
    case UI_MENU:
        if (s_mode != M_MENU) lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, C_BLACK);
        s_mode = M_MENU;
        s_menu_idx = c->value;
        draw_menu();
        break;
    case UI_LOCKOUT: {
        if (s_mode != M_LOCKOUT) {
            s_mode = M_LOCKOUT;
            lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, C_BLACK);
            lcd_line(70, "KHOA TAM", 3, C_RED, C_BLACK, true);
        }
        char t[24];
        snprintf(t, sizeof t, "Doi %d giay", c->value);
        lcd_line(130, t, 2, C_YELLOW, C_BLACK, true);
        break;
    }
    }
}

void display_task(void *arg)
{
    s_buf_free = xSemaphoreCreateBinary();
    xSemaphoreGive(s_buf_free);
    s_dma = heap_caps_malloc(LCD_WIDTH * STRIP_ROWS * sizeof(uint16_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!s_dma) { ESP_LOGE(TAG, "khong du RAM cho bo dem DMA"); vTaskDelete(NULL); }

    lcd_init();
    lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, 0xF800); vTaskDelay(pdMS_TO_TICKS(600));  // đỏ
    lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, 0x07E0); vTaskDelay(pdMS_TO_TICKS(600));  // xanh lá
    lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, 0x001F); vTaskDelay(pdMS_TO_TICKS(600));  // xanh dương
    lcd_fill(0, 0, LCD_WIDTH, LCD_HEIGHT, C_BLACK);
    enter_home();
    ESP_LOGI(TAG, "ST7789 OK");

    for (;;) {
        ui_cmd_t c;
        TickType_t wait = pdMS_TO_TICKS(s_mode == M_CAMERA ? 30 : 100);
        while (xQueueReceive(g_ui_q, &c, wait) == pdTRUE) {
            handle(&c);
            wait = 0;                        // lấy hết lệnh đang chờ
        }
        if (s_mode == M_MESSAGE && now_ms() >= s_msg_until) restore_prev();
        if (s_mode == M_CAMERA) draw_preview();
    }
}
