#pragma once
#include <stdbool.h>
void cloud_start(void);
void cloud_report(const char *action,const char *method);
void cloud_mode(int mode);
bool cloud_valid(int expiry);
