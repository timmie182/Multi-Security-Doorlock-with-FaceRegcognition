#include "preview.h"
#include <string.h>
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static uint16_t *s_buf;
static SemaphoreHandle_t s_mtx;
static volatile uint32_t s_seq;
static uint16_t s_xmap[PREVIEW_W];
static int s_xmap_sw = 0;

void preview_init(void)
{
    s_buf = heap_caps_calloc(PREVIEW_W * PREVIEW_H, sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    s_mtx = xSemaphoreCreateMutex();
}

void preview_push(const camera_fb_t *fb, bool swap_bytes)
{
    if (!s_buf || !fb || fb->format != PIXFORMAT_RGB565) return;
    const int sw = fb->width, sh = fb->height;
    const uint16_t *src = (const uint16_t *)fb->buf;

    if (s_xmap_sw != sw) {
        for (int x = 0; x < PREVIEW_W; x++) s_xmap[x] = (uint16_t)(x * sw / PREVIEW_W);
        s_xmap_sw = sw;
    }

    xSemaphoreTake(s_mtx, portMAX_DELAY);
    for (int y = 0; y < PREVIEW_H; y++) {
        const uint16_t *row = src + (y * sh / PREVIEW_H) * sw;
        uint16_t *dst = s_buf + y * PREVIEW_W;
        if (swap_bytes) {
            for (int x = 0; x < PREVIEW_W; x++) dst[x] = __builtin_bswap16(row[s_xmap[x]]);
        } else {
            for (int x = 0; x < PREVIEW_W; x++) dst[x] = row[s_xmap[x]];
        }
    }
    s_seq++;
    xSemaphoreGive(s_mtx);
}

bool preview_copy_rows(uint16_t *dst, int y, int rows)
{
    if (!s_buf || s_seq == 0) return false;
    if (xSemaphoreTake(s_mtx, pdMS_TO_TICKS(50)) != pdTRUE) return false;
    memcpy(dst, s_buf + y * PREVIEW_W, (size_t)rows * PREVIEW_W * sizeof(uint16_t));
    xSemaphoreGive(s_mtx);
    return true;
}

uint32_t preview_seq(void) { return s_seq; }
