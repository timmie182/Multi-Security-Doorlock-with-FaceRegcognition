#include "camera_setup.h"
#include "esp_camera.h"
#include "esp_log.h"
#include "pins.h"

/* 0: camera tự tạo bus SCCB riêng trên GPIO4/5 (bus keypad PCF8574 ở GPIO1/2, port khác).
   1: dùng chung bus I2C của i2c_bus.c (chỉ dùng khi SDA/SCL của keypad cũng là GPIO4/5). */
#define CAMERA_SHARED_I2C 0

static const char *TAG = "camera";

esp_err_t camera_setup_init(void)
{
    camera_config_t config = {
        .pin_pwdn  = -1,
        .pin_reset = -1,
        .pin_xclk  = 15,
#if CAMERA_SHARED_I2C
        .pin_sccb_sda = -1,
        .pin_sccb_scl = -1,
        .sccb_i2c_port = I2C_PORT_NUM,
#else
        .pin_sccb_sda = 4,
        .pin_sccb_scl = 5,
#endif
        .pin_d0 = 11, .pin_d1 = 9,  .pin_d2 = 8,  .pin_d3 = 10,
        .pin_d4 = 12, .pin_d5 = 18, .pin_d6 = 17, .pin_d7 = 16,
        .pin_vsync = 6, .pin_href = 7, .pin_pclk = 13,

        .xclk_freq_hz = 20000000,
        .ledc_timer   = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,

        .pixel_format = PIXFORMAT_RGB565,
        .frame_size   = FRAMESIZE_QVGA,
        .fb_count     = 2,
        .fb_location  = CAMERA_FB_IN_PSRAM,
        .grab_mode    = CAMERA_GRAB_LATEST,
    };

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed: 0x%x", err);
        return err;
    }
    sensor_t *s = esp_camera_sensor_get();
    ESP_LOGI(TAG, "Sensor PID = 0x%x", s->id.PID);
    s->set_vflip(s, 1);
    return ESP_OK;
}
