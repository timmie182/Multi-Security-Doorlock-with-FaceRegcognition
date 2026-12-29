#pragma once

/* ---------- Camera (dùng trong camera_setup.c) ---------- */
// XCLK=15, SDA=4, SCL=5, D0-D7=11,9,8,10,12,18,17,16
// VSYNC=6, HREF=7, PCLK=13

/* ---------- Màn ST7789 240x240 (SPI3, không có CS) ---------- */
#define LCD_HOST        SPI3_HOST
#define PIN_LCD_SCLK    38
#define PIN_LCD_MOSI    21
#define PIN_LCD_DC      14
#define PIN_LCD_CS      43   // module không có CS
#define PIN_LCD_RST     (-1)   // RES nối 3V3
#define PIN_LCD_BL      (-1)   // BLK nối 3V3
#define LCD_WIDTH       240
#define LCD_HEIGHT      240
#define LCD_SPI_HZ      (10 * 1000 * 1000)   // dây dài/nhiễu thì giảm; ổn định thì thử 40 MHz

/* ---------- RC522 (SPI2) ---------- */
#define RC522_HOST      SPI2_HOST
#define PIN_RC522_SCLK  41
#define PIN_RC522_MOSI  40
#define PIN_RC522_MISO  39
#define PIN_RC522_SS    42
#define PIN_RC522_RST   (-1)   // RST nối 3V3
#define RC522_SPI_HZ    (5 * 1000 * 1000)

/* ---------- I2C: PCF8574 keypad 4x4 ---------- */
#define KEYPAD_I2C_PORT I2C_NUM_0
#define PIN_I2C_SDA     1
#define PIN_I2C_SCL     2
#define PCF8574_ADDR    0x20
#define I2C_FREQ_HZ     100000
// tên mà i2c_bus.c / keypad.c đang dùng
#define I2C_PORT_NUM     KEYPAD_I2C_PORT
#define PCF_KEYPAD_ADDR  PCF8574_ADDR

/* ---------- AS608 vân tay (UART1) ---------- */
#define FP_UART_NUM     UART_NUM_1
#define PIN_FP_TX       47     // ESP TX -> RX của AS608
#define PIN_FP_RX       48     // ESP RX <- TX của AS608
#define FP_BAUD         57600

/* ---------- Chấp hành ---------- */
#define PIN_RELAY       3
#define PIN_BUZZER      46
#define RELAY_ACTIVE_LEVEL 1   // đổi thành 0 nếu relay active-low

#define KEYPAD_ROWS      4
#define KEYPAD_COLS      3
#define KEYPAD_ROW_PINS  { 6, 1, 2, 4 }   // hang 1..4 (1 2 3 / 4 5 6 / 7 8 9 / * 0 #)
#define KEYPAD_COL_PINS  { 5, 7, 3 }      // cot 1..3
