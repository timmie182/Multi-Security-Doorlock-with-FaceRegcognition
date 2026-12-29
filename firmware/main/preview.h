#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_camera.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PREVIEW_W 240
#define PREVIEW_H 180      // phần trên của màn; 60 px dưới là thanh trạng thái

void     preview_init(void);
// Thu nhỏ khung camera (QVGA) về PREVIEW_WxPREVIEW_H. swap_bytes=true nếu cần đảo byte cho ST7789.
void     preview_push(const camera_fb_t *fb, bool swap_bytes);
// Chép `rows` dòng bắt đầu từ dòng y vào dst. false nếu chưa có khung hình.
bool     preview_copy_rows(uint16_t *dst, int y, int rows);
uint32_t preview_seq(void);

#ifdef __cplusplus
}
#endif
