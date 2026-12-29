#pragma once
#include <stdbool.h>
#include "esp_err.h"

esp_err_t ble_key_start(void);
/* Mo cua so ghep doi 60 s, hien ma 6 so len man hinh. */
void ble_key_pairing_start(void);
void ble_key_pairing_stop(void);
bool ble_key_pairing_active(void);
/* Xoa moi dien thoai da ghep doi. */
void ble_key_forget_all(void);
/* Thoi gian tu khoa (ms), chinh tu app, luu NVS. */
uint32_t ble_key_unlock_ms(void);
/* Called by FSM only; state means commanded servo position, not a door sensor. */
void ble_key_set_unlocked(bool unlocked);
void ble_key_log_event(const char *method, bool unlocked);
