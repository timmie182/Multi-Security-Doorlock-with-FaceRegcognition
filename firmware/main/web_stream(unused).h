#pragma once
#include <stdbool.h>
#include "esp_camera.h"

#ifdef __cplusplus
extern "C" {
#endif

void web_stream_start(void);                       // bật Wi-Fi + web server
bool web_stream_has_clients(void);                 // có ai đang xem không
void web_stream_push_frame(camera_fb_t *fb);       // gửi frame hiện tại cho người xem
void web_stream_set_status(int faces, int id, float sim, int det_ms);

#ifdef __cplusplus
}
#endif