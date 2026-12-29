#include "pair_wifi.h"
#include "esp_system.h"
#include "esp_random.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_attr.h"
#include "wifi_provisioning/manager.h"
#include "wifi_provisioning/scheme_ble.h"
#include "events.h"
#include "nvs.h"
#include <stdio.h>
#include <stdatomic.h>
#include <string.h>
#include "freertos/task.h"
#if !CONFIG_BT_ENABLED || !CONFIG_ESP_PROTOCOMM_SUPPORT_SECURITY_VERSION_1
#error "Enable Bluetooth BLE and Wi-Fi Provisioning Security 1 in menuconfig"
#endif

static RTC_NOINIT_ATTR volatile uint32_t flag;
#define MAGIC 0x42574C31u
static atomic_int outcome;
typedef struct { uint8_t name[32], pass[64]; } saved_t;

bool pairing_requested(void){
    bool requested=esp_reset_reason()==ESP_RST_SW && flag==MAGIC;
    flag=0;
    return requested;
}
void pairing_reboot(void){ flag=MAGIC; esp_restart(); }

bool stored_wifi(wifi_config_t *cfg){
    nvs_handle_t h;
    if(nvs_open("door_net",NVS_READONLY,&h)!=ESP_OK) return false;
    saved_t v={0};
    size_t n=sizeof v;
    esp_err_t r=nvs_get_blob(h,"station",&v,&n);
    nvs_close(h);
    if(r!=ESP_OK || n!=sizeof v || !v.name[0]) return false;
    memcpy(cfg->sta.ssid,v.name,sizeof v.name);
    memcpy(cfg->sta.password,v.pass,sizeof v.pass);
    return true;
}
static bool save_wifi(void){
    wifi_config_t c={0};
    if(esp_wifi_get_config(WIFI_IF_STA,&c)!=ESP_OK || !c.sta.ssid[0]) return false;
    saved_t v;
    memcpy(v.name,c.sta.ssid,sizeof v.name);
    memcpy(v.pass,c.sta.password,sizeof v.pass);
    nvs_handle_t h;
    if(nvs_open("door_net",NVS_READWRITE,&h)!=ESP_OK) return false;
    esp_err_t r=nvs_set_blob(h,"station",&v,sizeof v);
    if(r==ESP_OK) r=nvs_commit(h);
    nvs_close(h);
    return r==ESP_OK;
}
static void result(void *ctx,esp_event_base_t base,int32_t id,void *data){
    if(id==WIFI_PROV_CRED_SUCCESS) outcome=save_wifi()?1:-2;
    if(id==WIFI_PROV_CRED_FAIL) outcome=-1;
}
static void screen(const char *title,const char *line){
    ui_cmd_t msg={.type=UI_MESSAGE,.value=190000,.color=0x07ff};
    strlcpy(msg.l1,title,sizeof msg.l1);
    strlcpy(msg.l2,line,sizeof msg.l2);
    xQueueSend(g_ui_q,&msg,0);
}
static esp_err_t start(void){
#define TRY(x) do { esp_err_t r_=(x); if(r_!=ESP_OK) return r_; } while(0)
    TRY(esp_netif_init());
    TRY(esp_event_loop_create_default());
    if(!esp_netif_create_default_wifi_sta()) return ESP_FAIL;
    wifi_init_config_t init=WIFI_INIT_CONFIG_DEFAULT();
    TRY(esp_wifi_init(&init));
    TRY(esp_event_handler_register(WIFI_PROV_EVENT,ESP_EVENT_ANY_ID,result,NULL));
    wifi_prov_mgr_config_t manager={
        .scheme=wifi_prov_scheme_ble,
        .scheme_event_handler=WIFI_PROV_EVENT_HANDLER_NONE
    };
    TRY(wifi_prov_mgr_init(manager));
    uint8_t mac[6];
    TRY(esp_wifi_get_mac(WIFI_IF_STA,mac));
    static char name[16],pop[12];
    snprintf(name,sizeof name,"PROV_%02X%02X%02X",mac[3],mac[4],mac[5]);
    TRY(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    TRY(esp_wifi_set_mode(WIFI_MODE_STA));
    TRY(esp_wifi_start());
    uint32_t random=esp_random();
    snprintf(pop,sizeof pop,"%08u",(unsigned)(random%100000000u));
    TRY(wifi_prov_mgr_start_provisioning(WIFI_PROV_SECURITY_1,pop,name,NULL));
    screen(name,pop);
    ESP_LOGI("pair","BLE ready: %s",name);
    return ESP_OK;
}
void pairing_run(void){
    esp_err_t err=start();
    if(err!=ESP_OK){
        ESP_LOGE("pair","BLE init: %s",esp_err_to_name(err));
        screen("LOI BLE",esp_err_to_name(err));
    }else{
        for(int i=0;i<1800 && !outcome;i++) vTaskDelay(pdMS_TO_TICKS(100));
        int status=outcome;
        screen(status==1?"WIFI OK":status==-2?"LOI NVS":status==-1?"LOI WIFI":"HET GIO","Khoi dong lai");
    }
    vTaskDelay(pdMS_TO_TICKS(6000));
    esp_restart();
}
