#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
esp_err_t rfid_start(void);
esp_err_t card_update(const char *uid, bool add);
bool card_allowed(const char *uid);
bool finger_allowed(int id);
esp_err_t finger_permission(int id, bool allow);
void finger_task(void *unused);
typedef struct { int id; bool enroll; uint32_t session; } finger_job_t;
