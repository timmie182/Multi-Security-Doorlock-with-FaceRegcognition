#include "i2c_bus.h"
#include "pins.h"
#include "esp_log.h"

static i2c_master_bus_handle_t bus;

i2c_master_bus_handle_t i2c_bus_get(void)
{
    if (bus) return bus;
    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_PORT_NUM,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus));
    return bus;
}
