#include <string.h>
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "readers.h"
#include "events.h"
#include "pins.h"

/* UART is owned exclusively by this task. ACK payload includes confirmation byte. */
static uint8_t ack[40];
static int ack_size;

static int command(const uint8_t *body, int size)
{
    uint8_t tx[20] = {0xef,1,255,255,255,255,1,0,(uint8_t)(size+2)};
    unsigned sum = 1 + size + 2;
    memcpy(tx+9, body, size);
    for (int i=0; i<size; ++i) sum += body[i];
    tx[9+size] = sum >> 8;
    tx[10+size] = sum;
    uart_flush_input(FP_UART_NUM);
    if (uart_write_bytes(FP_UART_NUM, tx, size+11) != size+11) return -1;
    uint8_t header[9];
    TickType_t wait = pdMS_TO_TICKS(900);
    if (uart_read_bytes(FP_UART_NUM, header, 9, wait) != 9 ||
        memcmp(header, tx, 6) || header[6] != 7 || header[7] != 0) return -1;
    int n = header[8];
    if (n < 3 || n > (int)sizeof ack || uart_read_bytes(FP_UART_NUM, ack, n, wait) != n) return -1;
    sum = 7+n;
    for (int i=0; i<n-2; ++i) sum += ack[i];
    if ((sum & 65535) != ((ack[n-2]<<8) | ack[n-1])) return -1;
    ack_size = n-2;
    return ack[0];
}

#define CMD(...) command((const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__}))

static void report(evt_type_t type, int id, uint32_t session)
{
    app_event_t event = {.type=type, .id=id, .session=session};
    xQueueSend(g_event_q, &event, pdMS_TO_TICKS(100));
}

static bool wait_touch(bool present, int64_t deadline)
{
    while (esp_timer_get_time() < deadline) {
        int result = CMD(1);
        if (result == (present ? 0 : 2)) return true;
        // Transient image errors can clear on the next capture.
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    return false;
}

static bool manage(const finger_job_t *job, int capacity)
{
    int id = job->id;
    if (id <= 0 || id >= capacity || id > 99) return false;
    if (!job->enroll) return CMD(0x0c,0,id,0,1) == 0;
    // Capture first, as in the working Arduino enrollment sequence.
    if (!wait_touch(true, esp_timer_get_time() + 10000000)) {
        ESP_LOGW("as608", "First capture timed out");
        return false;
    }
    int rc = CMD(2,1);
    if (rc != 0) {
        ESP_LOGW("as608", "First image conversion: %d", rc);
        return false;
    }
    report(EVT_FP_PROGRESS,1,job->session);
    if (!wait_touch(false, esp_timer_get_time() + 5000000)) {
        ESP_LOGW("as608", "Finger removal timed out");
        return false;
    }
    report(EVT_FP_PROGRESS,2,job->session);
    if (!wait_touch(true, esp_timer_get_time() + 10000000)) {
        ESP_LOGW("as608", "Second capture timed out");
        return false;
    }
    const uint8_t convert[] = {2,2}, merge[] = {5}, save[] = {6,1,0,(uint8_t)id};
    const uint8_t *steps[] = {convert,merge,save};
    const int sizes[] = {sizeof convert,sizeof merge,sizeof save};
    for (int i = 0; i < 3; ++i) {
        rc = command(steps[i], sizes[i]);
        if (rc != 0) {
            ESP_LOGW("as608", "Enrollment command 0x%02x failed: %d", steps[i][0], rc);
            return false;
        }
    }
    return true;
}

void finger_task(void *unused)
{
    uart_config_t cfg = {.baud_rate=FP_BAUD, .data_bits=UART_DATA_8_BITS,
        .parity=UART_PARITY_DISABLE, .stop_bits=UART_STOP_BITS_1,
        .flow_ctrl=UART_HW_FLOWCTRL_DISABLE, .source_clk=UART_SCLK_DEFAULT};
    if (uart_param_config(FP_UART_NUM,&cfg) != ESP_OK ||
        uart_set_pin(FP_UART_NUM,PIN_FP_TX,PIN_FP_RX,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE) != ESP_OK ||
        uart_driver_install(FP_UART_NUM,512,0,0,NULL,0) != ESP_OK) {
        ESP_LOGE("as608","UART init failed");
        vTaskDelete(NULL);
        return;
    }
    int capacity = 0;
    bool held = true;
    for (;;) {
        finger_job_t job;
        bool requested = xQueueReceive(g_finger_jobs,&job,pdMS_TO_TICKS(120)) == pdTRUE;
        if (!capacity && CMD(0x0f)==0 && ack_size==17) capacity = (ack[5]<<8) | ack[6];
        if (requested) {
            if (!capacity) ESP_LOGW("as608", "Cannot read sensor capacity");
            bool success = capacity && manage(&job,capacity);
            report(success ? EVT_FP_DONE : EVT_FP_ERROR,job.id,job.session);
            held = true;
            continue;
        }
        if (!capacity) continue;
        int result = CMD(1);
        if (result == 2) held = false;
        if (result < 0) capacity = 0;
        if (result != 0 || held) continue;
        held = true;
        if (CMD(2,1) != 0) continue;
        result = CMD(4,1,0,0,capacity>>8,capacity);
        if (result == 0 && ack_size == 5) report(EVT_FINGER_MATCH,(ack[1]<<8)|ack[2],0);
        else if (result == 9) report(EVT_FINGER_FAIL,0,0);
    }
}
