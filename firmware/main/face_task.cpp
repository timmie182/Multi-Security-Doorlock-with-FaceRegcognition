#include <string.h>
#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include <filesystem>
#include "human_face_detect.hpp"
#include "human_face_recognition.hpp"
#include "spiflash_fatfs.hpp"
#include "esp_camera.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "events.h"
#include "camera_setup.h"
#include "preview.h"
#include "app_config.h"

#if CONFIG_DB_FATFS_SDCARD || CONFIG_HUMAN_FACE_DETECT_MODEL_IN_SDCARD || CONFIG_HUMAN_FACE_FEAT_MODEL_IN_SDCARD
#include "bsp/esp-bsp.h"
#endif

static const char *TAG = "face";

static constexpr int LIVE_GRID = 12;

typedef enum {
    LIVE_STAGE_RECOG = 0,
    LIVE_STAGE_CHALLENGE,
} live_stage_t;

typedef struct {
    live_stage_t stage;
    int          verified_id;
    float        verified_sim;
    int          dir;           // +1: quay trái (delta yaw > 0), -1: quay phải (delta yaw < 0)
    float        base_yaw;
    float        yaw_sum;
    int          yaw_cnt;
    float        last_cx;
    float        last_cy;
    float        last_bw;
    int          hold_frames;
    int64_t      deadline;
    int64_t      last_seen;
    uint8_t      base_luma[LIVE_GRID * LIVE_GRID];
} liveness_state_t;

static void liveness_reset(liveness_state_t *lv)
{
    memset(lv, 0, sizeof(*lv));
    lv->stage = LIVE_STAGE_RECOG;
}

static bool calc_face_yaw(const dl::detect::result_t &f, float &out_yaw, int &out_bw)
{
    if (f.box.size() < 4 || f.keypoint.size() < 10) return false;
    out_bw = f.box[2] - f.box[0];
    if (out_bw < LIVENESS_MIN_BOX_W) return false;

    // Thứ tự 5 landmark của ESP-DL MSRMNP (theo dl_feat_image_preprocessor.cpp):
    // [0,1]=mắt trái, [2,3]=khóe miệng trái, [4,5]=mũi, [6,7]=mắt phải, [8,9]=khóe miệng phải
    const float eye_l_x = (float)f.keypoint[0];
    const float nose_x  = (float)f.keypoint[4];
    const float eye_r_x = (float)f.keypoint[6];
    const float eye_dx  = fabsf(eye_r_x - eye_l_x);
    if (eye_dx < 14.0f) return false;

    float yaw = (nose_x - 0.5f * (eye_l_x + eye_r_x)) / eye_dx;
#if LIVENESS_INVERT_YAW
    yaw = -yaw;
#endif
    out_yaw = yaw;
    return true;
}

static void sample_face_luma(const dl::image::img_t &img, const std::vector<int> &box, uint8_t *out)
{
    const int w = img.width;
    const int h = img.height;
    int x0 = box[0] < 0 ? 0 : (box[0] >= w ? w - 1 : box[0]);
    int y0 = box[1] < 0 ? 0 : (box[1] >= h ? h - 1 : box[1]);
    int x1 = box[2] < 0 ? 0 : (box[2] >= w ? w - 1 : box[2]);
    int y1 = box[3] < 0 ? 0 : (box[3] >= h ? h - 1 : box[3]);
    int bw = x1 - x0;
    int bh = y1 - y0;
    if (bw < 1) bw = 1;
    if (bh < 1) bh = 1;

    const uint16_t *p = (const uint16_t *)img.data;
    for (int gy = 0; gy < LIVE_GRID; gy++) {
        int y = y0 + (gy * bh + bh / 2) / LIVE_GRID;
        if (y >= h) y = h - 1;
        for (int gx = 0; gx < LIVE_GRID; gx++) {
            int x = x0 + (gx * bw + bw / 2) / LIVE_GRID;
            if (x >= w) x = w - 1;
            uint16_t px = p[y * w + x];
            uint8_t r = (uint8_t)(((px >> 11) & 0x1F) << 3);
            uint8_t g = (uint8_t)(((px >> 5) & 0x3F) << 2);
            uint8_t b = (uint8_t)((px & 0x1F) << 3);
            out[gy * LIVE_GRID + gx] = (uint8_t)((r * 77 + g * 150 + b * 29) >> 8);
        }
    }
}

static float mean_luma_diff(const uint8_t *a, const uint8_t *b)
{
    uint32_t sum = 0;
    constexpr int n = LIVE_GRID * LIVE_GRID;
    for (int i = 0; i < n; i++) {
        int d = (int)a[i] - (int)b[i];
        sum += (uint32_t)(d < 0 ? -d : d);
    }
    return (float)sum / (float)n;
}

static inline void swap_rgb565(camera_fb_t *fb)
{
    uint16_t *p = (uint16_t *)fb->buf;
    size_t n = fb->len / 2;
    for (size_t i = 0; i < n; i++) p[i] = __builtin_bswap16(p[i]);
}

static uint32_t active_session;
static void send_evt(evt_type_t t, int id, float sim)
{
    app_event_t e;
    memset(&e, 0, sizeof e);
    e.session = active_session; e.type = t; e.id = id; e.sim = sim;
    xQueueSend(g_event_q, &e, 0);
}

static void send_status(const char *l1)
{
    ui_cmd_t c;
    memset(&c, 0, sizeof c);
    c.type = UI_STATUS;
    strlcpy(c.l1, l1, sizeof c.l1);
    xQueueSend(g_ui_q, &c, 0);
}

// Chạy ở CORE_FACE. Chỉ giao tiếp với phần còn lại qua queue + preview.
extern "C" void face_task(void *arg)
{
    if (camera_setup_init() != ESP_OK) {
        ESP_LOGE(TAG, "camera loi");
        send_status("Camera loi!");
        vTaskDelete(NULL);
        return;
    }

#if CONFIG_DB_FATFS_FLASH
    ESP_ERROR_CHECK(fatfs_flash_mount());
#endif
#if CONFIG_DB_SPIFFS
    ESP_ERROR_CHECK(bsp_spiffs_mount());
#endif
#if CONFIG_DB_FATFS_SDCARD || CONFIG_HUMAN_FACE_DETECT_MODEL_IN_SDCARD || CONFIG_HUMAN_FACE_FEAT_MODEL_IN_SDCARD
    ESP_ERROR_CHECK(bsp_sdcard_mount());
#endif

    HumanFaceDetect *detector = new HumanFaceDetect();
#if CONFIG_DB_FATFS_FLASH
    auto db_path = std::filesystem::path(CONFIG_SPIFLASH_MOUNT_POINT) / "face.db";
#elif CONFIG_DB_SPIFFS
    auto db_path = std::filesystem::path(CONFIG_BSP_SPIFFS_MOUNT_POINT) / "face.db";
#else
    auto db_path = std::filesystem::path(CONFIG_BSP_SD_MOUNT_POINT) / "face.db";
#endif
    HumanFaceRecognizer *recognizer = new HumanFaceRecognizer(db_path.string());

    ESP_LOGI(TAG, "San sang. PSRAM free: %u KB, internal free: %u KB",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));

    typedef enum { FACE_MODE_IDLE, FACE_MODE_SCAN, FACE_MODE_ENROLL } face_mode_t;

face_mode_t mode = FACE_MODE_IDLE;
int64_t mode_deadline = 0;         // us; hết hạn sẽ tự tắt camera về IDLE
int64_t last_ui = 0;
int last_id = -1, streak = 0;
liveness_state_t live;
liveness_reset(&live);
int frame_cnt = 0;
int64_t fps_t0 = esp_timer_get_time();

    while (true) {
        // 1) Nhận lệnh từ FSM (khi IDLE sẽ chờ block để tiết kiệm CPU)
face_cmd_t cmd;
TickType_t wait_ticks = (mode == FACE_MODE_IDLE) ? pdMS_TO_TICKS(100) : 0;
if (xQueueReceive(g_face_cmd_q, &cmd, wait_ticks) == pdTRUE) {
    do {
        active_session = cmd.session;
        if (cmd.type == FACE_CMD_IDLE) {
            mode = FACE_MODE_IDLE;
            mode_deadline = 0;
            streak = 0; last_id = -1;
            liveness_reset(&live);
        } else if (cmd.type == FACE_CMD_SCAN) {
            mode = FACE_MODE_SCAN;
            mode_deadline = esp_timer_get_time() + (int64_t)FACE_SCAN_TIMEOUT_MS * 1000;
            streak = 0; last_id = -1;
            liveness_reset(&live);
            frame_cnt = 0; fps_t0 = esp_timer_get_time();
            send_status("Nhin camera...");
        } else if (cmd.type == FACE_CMD_ENROLL) {
            mode = FACE_MODE_ENROLL;
            mode_deadline = esp_timer_get_time() + (int64_t)ENROLL_TIMEOUT_MS * 1000;
            streak = 0; last_id = -1;
            liveness_reset(&live);
            frame_cnt = 0; fps_t0 = esp_timer_get_time();
            send_status("Nhin camera...");
        } else if (cmd.type == FACE_CMD_CLEAR) {
            recognizer->clear_all_feats();
            send_evt(EVT_FACE_CLEAR_DONE, 0, 0.0f);
            mode = FACE_MODE_IDLE;
            mode_deadline = 0;
            streak = 0; last_id = -1;
            liveness_reset(&live);
            ESP_LOGW(TAG, "Da goi clear_all_feats");
        }
    } while (xQueueReceive(g_face_cmd_q, &cmd, 0) == pdTRUE);
}

if (mode == FACE_MODE_IDLE) {
    continue;
}

int64_t now = esp_timer_get_time();
if (now >= mode_deadline) {
    send_evt(mode == FACE_MODE_ENROLL ? EVT_FACE_ENROLL_FAIL : EVT_FACE_TIMEOUT, 0, 0.0f);
    mode = FACE_MODE_IDLE;
    mode_deadline = 0;
    streak = 0; last_id = -1;
    liveness_reset(&live);
    continue;
}

// 2) Lấy khung hình (chỉ chạy khi SCAN hoặc ENROLL)
camera_fb_t *fb = esp_camera_fb_get();
if (!fb) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }

preview_push(fb, SWAP_RGB565 ? false : true);
#if SWAP_RGB565
swap_rgb565(fb);
#endif
dl::image::img_t img = {.data = fb->buf,
                        .width = (uint16_t)fb->width,
                        .height = (uint16_t)fb->height,
                        .pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE};

// 3) Phát hiện & xử lý
auto &det = detector->run(img);
size_t nfaces = det.size();
char l1[24];
bool force_ui = false;
strlcpy(l1, "Nhin camera...", sizeof l1);

if (uxQueueMessagesWaiting(g_face_cmd_q) || esp_timer_get_time() >= mode_deadline) {
    esp_camera_fb_return(fb);
    continue;
}
if (mode == FACE_MODE_ENROLL) {
    if (nfaces == 1) {
        recognizer->enroll(img, det);
        auto r = recognizer->recognize(img, detector->run(img));
        if (!r.empty() && r[0].id > 0) {
            ESP_LOGI(TAG, "ID sau lenh dang ky: id=%d", r[0].id);
            send_evt(EVT_FACE_ENROLLED, r[0].id, 0.0f);
        } else {
            ESP_LOGW(TAG, "Dang ky xong nhung khong doc lai duoc ID");
            send_evt(EVT_FACE_ENROLL_FAIL, 0, 0.0f);
        }
        mode = FACE_MODE_IDLE;
        mode_deadline = 0;
    }
} else { // FACE_MODE_SCAN
#if FACE_LIVENESS_ENABLE
    if (live.stage == LIVE_STAGE_CHALLENGE) {
        if (now >= live.deadline) {
            ESP_LOGW(TAG, "Liveness het gio (dir=%d)", live.dir);
            liveness_reset(&live);
            streak = 0; last_id = -1;
            strlcpy(l1, "Qua gio, thu lai", sizeof l1);
            force_ui = true;
        } else if (nfaces > 1) {
            ESP_LOGW(TAG, "Liveness huy: nhieu khuon mat");
            liveness_reset(&live);
            streak = 0; last_id = -1;
            strlcpy(l1, "Nhieu khuon mat", sizeof l1);
            force_ui = true;
        } else if (nfaces == 0) {
            if (now - live.last_seen > (int64_t)LIVENESS_LOST_GRACE_MS * 1000) {
                ESP_LOGW(TAG, "Liveness huy: mat dau khuon mat");
                liveness_reset(&live);
                streak = 0; last_id = -1;
                strlcpy(l1, "Khong thay mat!", sizeof l1);
                force_ui = true;
            } else {
                strlcpy(l1, live.dir > 0 ? "Quay TRAI..." : "Quay PHAI...", sizeof l1);
            }
        } else {
            const auto &f = det.front();
            float cx = 0.5f * (float)(f.box[0] + f.box[2]);
            float cy = 0.5f * (float)(f.box[1] + f.box[3]);
            float bw = (float)(f.box[2] - f.box[0]);
            float jump = hypotf(cx - live.last_cx, cy - live.last_cy);
            if (jump > 0.75f * (live.last_bw > bw ? live.last_bw : bw)) {
                ESP_LOGW(TAG, "Liveness huy: khuon mat nhay vi tri (jump=%.1f)", jump);
                liveness_reset(&live);
                streak = 0; last_id = -1;
                strlcpy(l1, "Thu lai nhe...", sizeof l1);
                force_ui = true;
            } else {
                live.last_seen = now;
                live.last_cx = cx;
                live.last_cy = cy;
                live.last_bw = bw;

                float yaw = 0.0f;
                int bw_i = 0;
                if (!calc_face_yaw(f, yaw, bw_i)) {
                    strlcpy(l1, live.dir > 0 ? "Quay TRAI..." : "Quay PHAI...", sizeof l1);
                } else {
                    float delta = yaw - live.base_yaw;
                    float aligned = (float)live.dir * delta;
                    ESP_LOGI(TAG, "Live dir=%d yaw=%.2f base=%.2f delta=%.2f hold=%d",
                             live.dir, yaw, live.base_yaw, delta, live.hold_frames);
                    if (aligned >= LIVENESS_TURN_YAW) {
                        live.hold_frames++;
                        strlcpy(l1, "Giu nguyen...", sizeof l1);
                        if (live.hold_frames >= LIVENESS_HOLD_FRAMES) {
                            bool ok = true;
#if LIVENESS_ANTI_STATIC
                            uint8_t cur_luma[LIVE_GRID * LIVE_GRID];
                            sample_face_luma(img, f.box, cur_luma);
                            float diff = mean_luma_diff(live.base_luma, cur_luma);
                            ESP_LOGI(TAG, "Live anti-static diff=%.2f (thr=%.2f)", diff, LIVENESS_STATIC_DIFF);
                            if (diff < LIVENESS_STATIC_DIFF) ok = false;
#endif
                            if (ok) {
                                ESP_LOGW(TAG, ">>> MO CUA id=%d (sim=%.3f, liveness OK)",
                                         live.verified_id, live.verified_sim);
                                send_evt(EVT_FACE_MATCH, live.verified_id, live.verified_sim);
                                mode = FACE_MODE_IDLE;
                                mode_deadline = 0;
                            } else {
                                ESP_LOGW(TAG, "Liveness tu choi: anh tinh");
                                strlcpy(l1, "Khong phai nguoi", sizeof l1);
                                force_ui = true;
                            }
                            liveness_reset(&live);
                            streak = 0; last_id = -1;
                        }
                    } else if (aligned <= -LIVENESS_TURN_YAW * 1.1f) {
                        live.hold_frames = 0;
                        strlcpy(l1, "Sai huong!", sizeof l1);
                    } else {
                        live.hold_frames = 0;
                        strlcpy(l1, live.dir > 0 ? "Quay TRAI..." : "Quay PHAI...", sizeof l1);
                    }
                }
            }
        }
    } else
#endif
    if (nfaces > 1) {
        strlcpy(l1, "Nhieu khuon mat", sizeof l1);
        streak = 0; last_id = -1;
        live.yaw_sum = 0.0f; live.yaw_cnt = 0;
    } else if (nfaces == 1) {
        const auto &f = det.front();
        float yaw = 0.0f;
#if FACE_LIVENESS_ENABLE
        int bw_i = 0;
        if (!calc_face_yaw(f, yaw, bw_i)) {
            strlcpy(l1, bw_i < LIVENESS_MIN_BOX_W ? "Lai gan hon..." : "Nhin thang...", sizeof l1);
            streak = 0; last_id = -1;
            live.yaw_sum = 0.0f; live.yaw_cnt = 0;
        } else if (fabsf(yaw) > LIVENESS_FRONT_YAW) {
            strlcpy(l1, "Nhin thang...", sizeof l1);
            streak = 0; last_id = -1;
            live.yaw_sum = 0.0f; live.yaw_cnt = 0;
        } else
#else
        (void)f;
#endif
        {
            auto res = recognizer->recognize(img, det);
            if (!res.empty() && res[0].id > 0 && res[0].similarity >= SIM_THRESHOLD) {
                snprintf(l1, sizeof l1, "OK id%d %.2f", res[0].id, res[0].similarity);
                if (res[0].id == last_id) {
                    streak++;
                    live.yaw_sum += yaw;
                    live.yaw_cnt++;
                } else {
                    last_id = res[0].id;
                    streak = 1;
                    live.yaw_sum = yaw;
                    live.yaw_cnt = 1;
                }
                if (streak >= CONFIRM_FRAMES) {
#if FACE_LIVENESS_ENABLE
                    live.stage = LIVE_STAGE_CHALLENGE;
                    live.verified_id = res[0].id;
                    live.verified_sim = res[0].similarity;
                    live.base_yaw = (live.yaw_cnt > 0) ? (live.yaw_sum / (float)live.yaw_cnt) : yaw;
                    live.dir = (esp_random() & 1U) ? 1 : -1;
                    live.last_cx = 0.5f * (float)(f.box[0] + f.box[2]);
                    live.last_cy = 0.5f * (float)(f.box[1] + f.box[3]);
                    live.last_bw = (float)(f.box[2] - f.box[0]);
                    live.hold_frames = 0;
                    live.last_seen = now;
                    int64_t step_end = now + (int64_t)LIVENESS_STEP_MS * 1000;
                    live.deadline = (step_end < mode_deadline) ? step_end : mode_deadline;
#if LIVENESS_ANTI_STATIC
                    sample_face_luma(img, f.box, live.base_luma);
#endif
                    strlcpy(l1, live.dir > 0 ? "Quay TRAI..." : "Quay PHAI...", sizeof l1);
                    force_ui = true;
                    ESP_LOGI(TAG, "Khop id=%d (sim=%.3f), base_yaw=%.2f -> yeu cau %s",
                             live.verified_id, live.verified_sim, live.base_yaw,
                             live.dir > 0 ? "TRAI" : "PHAI");
                    streak = 0; last_id = -1;
#else
                    ESP_LOGW(TAG, ">>> MO CUA id=%d (sim=%.3f)", res[0].id, res[0].similarity);
                    send_evt(EVT_FACE_MATCH, res[0].id, res[0].similarity);
                    streak = 0; last_id = -1;
                    mode = FACE_MODE_IDLE;
                    mode_deadline = 0;
#endif
                }
            } else {
                // Không khớp thì chỉ báo trên thanh trạng thái, KHÔNG gửi lỗi/khóa máy
                if (!res.empty()) snprintf(l1, sizeof l1, "La (sim %.2f)", res[0].similarity);
                else              strlcpy(l1, "Chua khop...", sizeof l1);
                streak = 0; last_id = -1;
                live.yaw_sum = 0.0f; live.yaw_cnt = 0;
            }
        }
    } else {
        streak = 0; last_id = -1;
        live.yaw_sum = 0.0f; live.yaw_cnt = 0;
    }
}

esp_camera_fb_return(fb);

// 4) Cập nhật thanh trạng thái (4 lần/giây, hoặc ngay lập tức khi đổi bước)
if (mode != FACE_MODE_IDLE && (force_ui || now - last_ui > 250000)) {
    send_status(l1);
    last_ui = now;
}

if (++frame_cnt >= 30) {
    int64_t t = esp_timer_get_time();
    ESP_LOGI(TAG, "FPS ~ %.1f", frame_cnt * 1e6 / (double)(t - fps_t0));
    frame_cnt = 0;
    fps_t0 = t;
}
vTaskDelay(1);
    }
}
