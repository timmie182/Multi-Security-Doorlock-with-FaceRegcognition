#pragma once
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    EVT_KEY, EVT_RFID, EVT_FINGER_MATCH, EVT_FINGER_FAIL,
    EVT_FACE_MATCH, EVT_FACE_TIMEOUT, EVT_FACE_ENROLLED, EVT_FACE_ENROLL_FAIL,
    EVT_BLE_UNLOCK, EVT_BLE_LOCK, EVT_FP_PROGRESS, EVT_FP_DONE, EVT_FP_ERROR, EVT_FACE_CLEAR_DONE
} evt_type_t;

typedef struct {
    evt_type_t type;
    int32_t    id;        // finger/face id
    char       key;       // EVT_KEY
    char       uid[21];   // EVT_RFID (hex)
    uint32_t session;
    float      sim;       // EVT_FACE_MATCH
} app_event_t;

/*  UI_HOME     : xem camera + thanh trạng thái
    UI_STATUS   : l1 = dòng trạng thái khuôn mặt (thanh dưới)
    UI_PIN_DOTS : value = số ký tự PIN đã gõ (thanh dưới)
    UI_MESSAGE  : thông báo toàn màn hình (value = ms, 0 = mặc định), tự quay lại màn trước
    UI_ENTRY    : trang nhập số; value = đã_gõ | (tổng << 8), l1 = tiêu đề, l2 = gợi ý
    UI_MENU     : value = mục đang chọn
    UI_LOCKOUT  : value = số giây còn lại                                              */
// UI_HOME: màn chờ (tắt camera) | UI_CAMERA: màn camera trực tiếp + thanh trạng thái
typedef enum { UI_HOME, UI_CAMERA, UI_PIN_DOTS, UI_MESSAGE, UI_LOCKOUT, UI_STATUS, UI_ENTRY, UI_MENU } ui_type_t;
typedef struct {
    ui_type_t type;
    int       value;
    uint16_t  color;      // RGB565 (giá trị thường, chưa đảo byte)
    char      l1[24];
    char      l2[24];
} ui_cmd_t;

typedef enum { FACE_CMD_IDLE, FACE_CMD_SCAN, FACE_CMD_ENROLL, FACE_CMD_CLEAR, FACE_CMD_DELETE } face_cmd_type_t;
typedef struct { face_cmd_type_t type; int id; uint32_t session; } face_cmd_t;

extern QueueHandle_t g_finger_jobs;
extern QueueHandle_t g_event_q;     // mọi nguồn -> FSM
extern QueueHandle_t g_ui_q;        // FSM / face_task -> display_task
extern QueueHandle_t g_face_cmd_q;  // FSM -> face_task

void input_task(void *arg);
void fsm_task(void *arg);
void face_task(void *arg);
void display_task(void *arg);

#ifdef __cplusplus
}
#endif
