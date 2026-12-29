#include "human_face_detect.hpp"
#include "human_face_recognition.hpp"
#include "spiflash_fatfs.hpp"
#include "camera_setup.h"
#include "esp_camera.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "web_stream.h"
#include <filesystem>

#if CONFIG_DB_FATFS_SDCARD || CONFIG_HUMAN_FACE_DETECT_MODEL_IN_SDCARD || CONFIG_HUMAN_FACE_FEAT_MODEL_IN_SDCARD
#include "bsp/esp-bsp.h"
#endif

static const char *TAG = "face_lock";

// ---- Tham số có thể chỉnh ----
#define SIM_THRESHOLD   0.60f      // ngưỡng similarity khởi đầu, sẽ chỉnh sau khi đo
#define CONFIRM_FRAMES  3          // số frame liên tiếp cùng ID mới mở cửa
#define ENROLL_GPIO     GPIO_NUM_0 // nút BOOT: bấm ngắn = đăng ký, giữ 3 giây = xóa hết
#define UNLOCK_COOLDOWN_MS 3000
#define SWAP_RGB565     1          // nếu không phát hiện được mặt, thử đổi 1 <-> 0

static inline void swap_rgb565(camera_fb_t *fb)
{
    uint16_t *p = (uint16_t *)fb->buf;
    size_t n = fb->len / 2;
    for (size_t i = 0; i < n; i++) {
        p[i] = __builtin_bswap16(p[i]);
    }
}

static void unlock_door(int id, float sim)
{
    ESP_LOGW(TAG, ">>> MO CUA cho id=%d (sim=%.3f)", id, sim);
    // TODO: bật relay (GPIO2), tự khóa lại sau vài giây, ghi log
}

static HumanFaceDetect *s_detect = nullptr;
static HumanFaceRecognizer *s_recog = nullptr;

static void face_task(void *arg)
{
    HumanFaceDetect *human_face_detect = s_detect;
    HumanFaceRecognizer *human_face_recognizer = s_recog;
    gpio_set_direction(ENROLL_GPIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode(ENROLL_GPIO, GPIO_PULLUP_ONLY);

    ESP_LOGI(TAG, "San sang. PSRAM free: %u KB, internal free: %u KB",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));
    ESP_LOGI(TAG, "BOOT: bam ngan = dang ky khuon mat, giu 3 giay = xoa toan bo");

    bool btn_prev = false, long_done = false;
    int64_t press_t0 = 0;
    int last_id = -1, streak = 0;
    int frame_cnt = 0;
    int64_t fps_t0 = esp_timer_get_time();

    while (true) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        static int64_t last_push = 0;
        int64_t tnow = esp_timer_get_time();
        if (web_stream_has_clients() && (tnow - last_push) > 150000) { // ~6 khung hình/giây
            web_stream_push_frame(fb);
            last_push = tnow;
        }
        int st_id = 0;
        float st_sim = 0.0f;
#if SWAP_RGB565
        swap_rgb565(fb);
#endif
        dl::image::img_t img = {.data = fb->buf,
                        .width = (uint16_t)fb->width,
                        .height = (uint16_t)fb->height,
                        .pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE};

        // --- đọc nút BOOT ---
        bool btn = (gpio_get_level(ENROLL_GPIO) == 0);
        int64_t now = esp_timer_get_time();
        bool do_enroll = false, do_clear = false;
        if (btn && !btn_prev) {
            press_t0 = now;
            long_done = false;
        }
        if (btn && !long_done && (now - press_t0) > 3000000) {
            do_clear = true;
            long_done = true;
        }
        if (!btn && btn_prev && !long_done) {
            do_enroll = true;
        }
        btn_prev = btn;

        // --- phát hiện khuôn mặt ---
        int64_t t0 = esp_timer_get_time();
        auto &det = human_face_detect->run(img);
        int64_t t1 = esp_timer_get_time();
        size_t nfaces = det.size();
        bool cooldown = false;

        if (do_clear) {
            human_face_recognizer->clear_all_feats();
            last_id = -1;
            streak = 0;
            ESP_LOGW(TAG, "Da xoa toan bo khuon mat da dang ky");
        } else if (do_enroll) {
            if (nfaces == 1) {
                human_face_recognizer->enroll(img, det);
                // nhận lại ngay để biết ID vừa tạo
                auto r = human_face_recognizer->recognize(img, human_face_detect->run(img));
                if (!r.empty()) {
                    ESP_LOGI(TAG, "Da dang ky: id=%d (sim=%.3f)", r[0].id, r[0].similarity);
                } else {
                    ESP_LOGW(TAG, "Dang ky xong nhung chua doc lai duoc ID");
                }
            } else {
                ESP_LOGW(TAG, "Can dung 1 khuon mat trong khung hinh (dang co %d)", (int)nfaces);
            }
        } else if (nfaces == 1) {
            auto res = human_face_recognizer->recognize(img, det);
            int64_t t2 = esp_timer_get_time();
            if (!res.empty() && res[0].id > 0) {
                st_id = res[0].id;
                st_sim = res[0].similarity;
                ESP_LOGI(TAG, "id=%d sim=%.3f | detect=%d ms, recognize=%d ms",
                         res[0].id, res[0].similarity,
                         (int)((t1 - t0) / 1000), (int)((t2 - t1) / 1000));
                if (res[0].similarity >= SIM_THRESHOLD) {
                    if (res[0].id == last_id) {
                        streak++;
                    } else {
                        last_id = res[0].id;
                        streak = 1;
                    }
                    if (streak >= CONFIRM_FRAMES) {
                        unlock_door(res[0].id, res[0].similarity);
                        streak = 0;
                        last_id = -1;
                        cooldown = true;
                    }
                } else {
                    streak = 0;
                    last_id = -1;
                }
            } else {
                ESP_LOGI(TAG, "Co mat nhung khong khop ai | detect=%d ms", (int)((t1 - t0) / 1000));
                streak = 0;
                last_id = -1;
            }
        } else {
            streak = 0;
            last_id = -1;
        }
        web_stream_set_status((int)nfaces, st_id, st_sim, (int)((t1 - t0) / 1000));
        esp_camera_fb_return(fb);

        // --- FPS mỗi 30 frame ---
        if (++frame_cnt >= 30) {
            int64_t t = esp_timer_get_time();
            ESP_LOGI(TAG, "FPS ~ %.1f (khuon mat trong frame gan nhat: %d)",
                     frame_cnt * 1e6 / (double)(t - fps_t0), (int)nfaces);
            frame_cnt = 0;
            fps_t0 = t;
        }

        if (cooldown) {
            vTaskDelay(pdMS_TO_TICKS(UNLOCK_COOLDOWN_MS));
        }
        vTaskDelay(1); // nhường CPU cho idle task, tránh watchdog
    }
}
extern "C" void app_main(void)
{
    ESP_ERROR_CHECK(camera_setup_init());
    web_stream_start();
#if CONFIG_DB_FATFS_FLASH
    ESP_ERROR_CHECK(fatfs_flash_mount());
#endif
#if CONFIG_DB_SPIFFS
    ESP_ERROR_CHECK(bsp_spiffs_mount());
#endif
#if CONFIG_DB_FATFS_SDCARD || CONFIG_HUMAN_FACE_DETECT_MODEL_IN_SDCARD || CONFIG_HUMAN_FACE_FEAT_MODEL_IN_SDCARD
    ESP_ERROR_CHECK(bsp_sdcard_mount());
#endif

    s_detect = new HumanFaceDetect();

#if CONFIG_DB_FATFS_FLASH
    auto db_path = std::filesystem::path(CONFIG_SPIFLASH_MOUNT_POINT) / "face.db";
#elif CONFIG_DB_SPIFFS
    auto db_path = std::filesystem::path(CONFIG_BSP_SPIFFS_MOUNT_POINT) / "face.db";
#else
    auto db_path = std::filesystem::path(CONFIG_BSP_SD_MOUNT_POINT) / "face.db";
#endif
    s_recog = new HumanFaceRecognizer(db_path.string());

    xTaskCreatePinnedToCore(face_task, "face", 12288, NULL, 5, NULL, 1);  // AI chạy trên core 1
}