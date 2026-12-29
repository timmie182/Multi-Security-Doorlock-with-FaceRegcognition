#include "pair_wifi.h"
#include "esp_check.h"
#include "esp_netif_ip_addr.h"
#include "freertos/task.h"
#include "cloud.h"
#include "cloud_config.h"
#include "events.h"
#include "app_config.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_sntp.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef struct {char text[64];} record_t;
static QueueHandle_t logs;
static atomic_int mode;
static atomic_bool online, connecting;
static bool configured;
static void join_network(void){
    if(online || atomic_exchange(&connecting,true)) return;
    esp_err_t err=esp_wifi_connect();
    if(err!=ESP_OK){
        connecting=false;
        ESP_LOGW("door","connect: %s",esp_err_to_name(err));
    }
}
static int64_t started;
static char reply[24];
static size_t used;

void cloud_mode(int m){ atomic_store(&mode,m); }
void cloud_report(const char *a,const char *b){
    record_t r={0};
    // Only fixed internal method labels, never credentials.
    snprintf(r.text,sizeof r.text,"%s %s",a,b);
    if(logs && !xQueueSend(logs,&r,0)) ESP_LOGW("door","log full");
}
bool cloud_valid(int expiry){
    time_t now=time(NULL);
    return REMOTE_ENABLED && mode==1 && expiry>now && expiry-now<=10;
}
static void network(void *a,esp_event_base_t base,int32_t id,void *data){
    if(base==IP_EVENT){
        ip_event_got_ip_t *ip=data;
        online=true;
        connecting=false;
        ESP_LOGI("door","WiFi OK IP=" IPSTR, IP2STR(&ip->ip_info.ip));
    } else if(id==WIFI_EVENT_STA_DISCONNECTED){
        online=false;
        connecting=false;
        ESP_LOGW("door","WiFi disconnected reason=%u",(unsigned)((wifi_event_sta_disconnected_t*)data)->reason);
    } else if(id==WIFI_EVENT_STA_CONNECTED){
        ESP_LOGI("door","Associated, waiting for DHCP");
    }
}
static esp_err_t collect(esp_http_client_event_t *e){
    if(e->event_id==HTTP_EVENT_ON_DATA && used+e->data_len<sizeof reply){
        memcpy(reply+used,e->data,e->data_len);
        used+=e->data_len;
        reply[used]=0;
    }
    return ESP_OK;
}
static esp_err_t connect_wifi(void){
    ESP_RETURN_ON_ERROR(esp_netif_init(),"door","netif");
    esp_err_t r=esp_event_loop_create_default();
    if(r!=ESP_OK && r!=ESP_ERR_INVALID_STATE) return r;
    if(!esp_netif_create_default_wifi_sta()) return ESP_FAIL;
    wifi_init_config_t init=WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init),"door","wifi");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM),"door","storage");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT,ESP_EVENT_ANY_ID,network,NULL),"door","event");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT,IP_EVENT_STA_GOT_IP,network,NULL),"door","ip");
    wifi_config_t cfg={.sta={.ssid=WIFI_NAME,.password=WIFI_PASSWORD}};
    if(stored_wifi(&cfg)) ESP_LOGI("door","Using BLE WiFi profile");
    if(!cfg.sta.ssid[0]) return ESP_ERR_INVALID_STATE;
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA),"door","station");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA,&cfg),"door","config");
    return esp_wifi_start();
}
static void worker(void *arg){
    esp_err_t init=connect_wifi();
    if(init!=ESP_OK){ ESP_LOGE("door","WiFi init: %s",esp_err_to_name(init)); vTaskDelete(NULL); return; }
    join_network();
    while(!configured || !online){
        vTaskDelay(pdMS_TO_TICKS(4000));
        join_network();
    }
    esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
    esp_sntp_setservername(0,"pool.ntp.org");
    esp_sntp_init();
    const char *states[]={"unknown",REMOTE_ENABLED?"ready":"disabled","unlock_pwm","fault"};
    esp_http_client_config_t cfg={
        .url=SB_URL "/rest/v1/rpc/device_sync",.timeout_ms=5000,
        .crt_bundle_attach=esp_crt_bundle_attach,.event_handler=collect,
        .disable_auto_redirect=true,.method=HTTP_METHOD_POST};
    esp_http_client_handle_t h=esp_http_client_init(&cfg);
    if(!h){ESP_LOGE("door","HTTP init failed");}
    while(!h){ vTaskDelay(pdMS_TO_TICKS(10000)); join_network(); if(online) h=esp_http_client_init(&cfg); }
    esp_http_client_set_header(h,"apikey",SB_KEY);
    esp_http_client_set_header(h,"Content-Type","application/json");
    bool synced=false;
    record_t r={0};
    for(;;){
        vTaskDelay(pdMS_TO_TICKS(4000));
        if(!online){join_network();continue;}
        if(time(NULL)<1700000000){ ESP_LOGW("door","Waiting for NTP"); continue; }
        if(!r.text[0]) xQueueReceive(logs,&r,0);
        char body[300];
        snprintf(body,sizeof body,"{\"token\":\"%s\",\"mode\":\"%s\",\"report\":\"%s\"}",DEVICE_TOKEN,states[atomic_load(&mode)],r.text);
        esp_http_client_set_post_field(h,body,strlen(body));
        used=0; reply[0]=0;
        started=esp_timer_get_time();
        esp_err_t err=esp_http_client_perform(h);
        int status=esp_http_client_get_status_code(h);
        if(err!=ESP_OK || status!=200){
            ESP_LOGW("door","sync %s HTTP %d",esp_err_to_name(err),status);
            synced=false; esp_http_client_close(h);
            continue;
        }
        if(!synced){ESP_LOGI("door","Supabase sync OK"); synced=true;}
        r.text[0]=0;
        char *end;
        long long exp=strtoll(reply,&end,10);
        if(end!=reply && !*end && exp>0 && exp<=INT32_MAX && cloud_valid((int)exp)
           && esp_timer_get_time()-started<5000000){
            app_event_t event={.type=EVT_REMOTE_UNLOCK,.id=(int)exp};
            if(!xQueueSend(g_event_q,&event,0)) cloud_report("deny","queue");
        }
    }
}
void cloud_start(void){
    ESP_LOGI("door","WiFi patch v2.1");
    wifi_config_t saved={0};
    if(!strlen(WIFI_NAME) && !stored_wifi(&saved)){ESP_LOGW("door","Admin menu > WiFi BLE");return;}
    configured=true;
    if(strlen(DEVICE_TOKEN)!=64 || strspn(DEVICE_TOKEN,"0123456789abcdefABCDEF")!=64){
        ESP_LOGW("door","DEVICE_TOKEN must be 64 hex characters"); configured=false;
    }
    const char *url=SB_URL;
    if(strncmp(SB_URL,"https://",8) || strlen(SB_URL)<=8 || strchr(url+8,'/')){
        ESP_LOGW("door","Check SB_URL (https, no trailing slash)"); configured=false;
    }
    if(!strlen(SB_KEY)){ESP_LOGW("door","SB_KEY missing"); configured=false;}
    if(configured) logs=xQueueCreate(32,sizeof(record_t));
    if(!logs){ configured=false; ESP_LOGW("door","WiFi only, Supabase disabled"); }
    if(xTaskCreatePinnedToCore(worker,"cloud",12288,NULL,2,NULL,CORE_APP)!=pdPASS)
        ESP_LOGE("door","cloud task failed");
}
