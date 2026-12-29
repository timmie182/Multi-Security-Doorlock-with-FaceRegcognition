#include "web_stream.h"
#include <string.h>
#include <stdio.h>
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "img_converters.h"

// ---- Cấu hình Wi-Fi ----
#define WEB_USE_SOFTAP 1            // 1: board tự phát Wi-Fi; 0: nối vào Wi-Fi nhà (2.4 GHz)
#define WEB_AP_SSID    "DoorLock"
#define WEB_AP_PASS    "12345678"   // tối thiểu 8 ký tự
#define WEB_STA_SSID   "TEN_WIFI_NHA"
#define WEB_STA_PASS   "MAT_KHAU_WIFI"

#define BOUNDARY "123456789000000000000987654321"

static const char *TAG = "web";
static SemaphoreHandle_t s_mutex;
static uint8_t *s_jpg;
static size_t s_len;
static uint32_t s_seq;
static volatile int s_clients;
static volatile int s_faces, s_id, s_det;
static volatile float s_sim;

static const char INDEX_HTML[] =
    "<!doctype html><meta charset=utf-8>"
    "<meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>DoorLock</title>"
    "<body style='font-family:sans-serif;text-align:center;background:#111;color:#eee'>"
    "<h3>Smart Door Lock - Camera</h3>"
    "<img id=v style='width:100%;max-width:640px;border-radius:8px'>"
    "<p id=s>...</p>"
    "<script>"
    "v.src='http://'+location.hostname+':81/stream';"
    "setInterval(()=>fetch('/status').then(r=>r.json()).then(j=>{"
    "s.textContent='Khuon mat: '+j.faces+' | id='+j.id+' | sim='+j.sim.toFixed(2)+' | detect='+j.det+' ms';"
    "}),500);"
    "</script>";

// ---------- Wi-Fi ----------
#if !WEB_USE_SOFTAP
static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Mo trinh duyet: http://" IPSTR, IP2STR(&e->ip_info.ip));
    }
}
#endif

static void wifi_start(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

#if WEB_USE_SOFTAP
    esp_netif_create_default_wifi_ap();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    wifi_config_t ap = {
        .ap = {
            .ssid = WEB_AP_SSID,
            .ssid_len = strlen(WEB_AP_SSID),
            .channel = 1,
            .password = WEB_AP_PASS,
            .max_connection = 2,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "Wi-Fi: noi vao '%s' (mat khau %s), mo http://192.168.4.1", WEB_AP_SSID, WEB_AP_PASS);
#else
    esp_netif_create_default_wifi_sta();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &on_event, NULL));
    wifi_config_t sta = {0};
    strncpy((char *)sta.sta.ssid, WEB_STA_SSID, sizeof(sta.sta.ssid) - 1);
    strncpy((char *)sta.sta.password, WEB_STA_PASS, sizeof(sta.sta.password) - 1);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);
#endif
}

// ---------- HTTP ----------
static esp_err_t index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_handler(httpd_req_t *req)
{
    char buf[96];
    snprintf(buf, sizeof(buf), "{\"faces\":%d,\"id\":%d,\"sim\":%.3f,\"det\":%d}",
             s_faces, s_id, (double)s_sim, s_det);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t stream_handler(httpd_req_t *req)
{
    esp_err_t res = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" BOUNDARY);
    if (res != ESP_OK) return res;
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    s_clients++;
    uint32_t last_seq = 0;
    char part[128];
    while (true) {
        uint8_t *buf = NULL;
        size_t len = 0;
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        if (s_jpg && s_seq != last_seq) {
            buf = heap_caps_malloc(s_len, MALLOC_CAP_SPIRAM);
            if (buf) {
                memcpy(buf, s_jpg, s_len);
                len = s_len;
                last_seq = s_seq;
            }
        }
        xSemaphoreGive(s_mutex);

        if (!buf) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        int hl = snprintf(part, sizeof(part),
                          "\r\n--" BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                          (unsigned)len);
        res = httpd_resp_send_chunk(req, part, hl);
        if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)buf, len);
        free(buf);
        if (res != ESP_OK) break;   // người xem đã đóng trang
    }
    s_clients--;
    return res;
}

static void start_servers(void)
{
    // Server 1 (cổng 80): trang web + trạng thái
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 80;
    httpd_handle_t h1 = NULL;
    httpd_uri_t idx = {.uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = NULL};
    httpd_uri_t st  = {.uri = "/status", .method = HTTP_GET, .handler = status_handler, .user_ctx = NULL};
    if (httpd_start(&h1, &cfg) == ESP_OK) {
        httpd_register_uri_handler(h1, &idx);
        httpd_register_uri_handler(h1, &st);
    }

    // Server 2 (cổng 81): chỉ phát video, vì vòng lặp stream chiếm hẳn một luồng
    httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
    scfg.server_port = 81;
    scfg.ctrl_port += 1;
    scfg.stack_size = 8192;
    httpd_handle_t h2 = NULL;
    httpd_uri_t sv = {.uri = "/stream", .method = HTTP_GET, .handler = stream_handler, .user_ctx = NULL};
    if (httpd_start(&h2, &scfg) == ESP_OK) {
        httpd_register_uri_handler(h2, &sv);
    }
}

// ---------- API ----------
void web_stream_start(void)
{
    s_mutex = xSemaphoreCreateMutex();
    wifi_start();
    start_servers();
}

bool web_stream_has_clients(void)
{
    return s_clients > 0;
}

void web_stream_push_frame(camera_fb_t *fb)
{
    uint8_t *jpg = NULL;
    size_t len = 0;
    if (!frame2jpg(fb, 80, &jpg, &len)) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    free(s_jpg);
    s_jpg = jpg;
    s_len = len;
    s_seq++;
    xSemaphoreGive(s_mutex);
}

void web_stream_set_status(int faces, int id, float sim, int det_ms)
{
    s_faces = faces;
    s_id = id;
    s_sim = sim;
    s_det = det_ms;
}