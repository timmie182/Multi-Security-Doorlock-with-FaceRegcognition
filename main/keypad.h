#pragma once
void keypad_init(void);
char keypad_read(void);        // 0 neu khong co phim moi (da debounce, giu phim chi bao 1 lan)
void keypad_diag_poll(void);   // che do chan doan: log cap chan PCF8574 dang bi noi (xem app_config.h: KEYPAD_DIAG)