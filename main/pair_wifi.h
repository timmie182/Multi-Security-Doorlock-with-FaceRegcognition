#pragma once
#include <stdbool.h>
#include "esp_wifi.h"
bool pairing_requested(void);
bool stored_wifi(wifi_config_t *cfg);
void pairing_run(void);
void pairing_reboot(void);
