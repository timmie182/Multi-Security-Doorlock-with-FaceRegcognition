#include "ble_key.h"
#include "nvs_flash.h"
#include "events.h"
#include "app_config.h"
#include "preview.h"
#include "readers.h"
#include "esp_log.h"

QueueHandle_t g_event_q, g_ui_q, g_face_cmd_q, g_finger_jobs;

void app_main(void)
{
    esp_err_t r = nvs_flash_init();
    // Never erase lock credentials automatically.
    if (r != ESP_OK) { ESP_LOGE("door","NVS error: %s",esp_err_to_name(r)); return; }

    preview_init();   // bo dem khung hinh (PSRAM) cho man hinh

    g_event_q    = xQueueCreate(16, sizeof(app_event_t));
    g_ui_q       = xQueueCreate(16, sizeof(ui_cmd_t));
    g_face_cmd_q = xQueueCreate(4,  sizeof(face_cmd_t));
    g_finger_jobs = xQueueCreate(1, sizeof(finger_job_t));
    configASSERT(g_finger_jobs);
    xTaskCreatePinnedToCore(finger_task, "as608", 4096, NULL, PRIO_INPUT, NULL, CORE_APP);
    esp_err_t reader = rfid_start();
    if (reader != ESP_OK) ESP_LOGW("rc522", "%s", esp_err_to_name(reader));
    esp_err_t ble = ble_key_start();
    if (ble != ESP_OK) ESP_LOGE("door", "BLE Smart Key init failed: %s", esp_err_to_name(ble));
    xTaskCreatePinnedToCore(fsm_task,     "fsm",     4096,  NULL, PRIO_FSM,     NULL, CORE_APP);
    xTaskCreatePinnedToCore(input_task,   "input",   4096,  NULL, PRIO_INPUT,   NULL, CORE_APP);
    xTaskCreatePinnedToCore(display_task, "display", 8192,  NULL, PRIO_DISPLAY, NULL, CORE_APP);
    xTaskCreatePinnedToCore(face_task,    "face",    16384, NULL, PRIO_FACE,    NULL, CORE_FACE);
}
