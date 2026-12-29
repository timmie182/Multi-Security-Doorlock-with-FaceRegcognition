#include "events.h"
#include "keypad.h"
#include "app_config.h"
#include "esp_task_wdt.h"
#include "freertos/task.h"

void input_task(void *arg)
{
    keypad_init();
    esp_task_wdt_add(NULL);
    for (;;) {
        char k = keypad_read();
        if (k) {
            app_event_t e = { .type = EVT_KEY, .key = k };
            xQueueSend(g_event_q, &e, 0);
        }
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
