#include "readers.h"
#include "events.h"
#include "pins.h"
#include "rc522.h"
#include "rc522_picc.h"
#include "driver/rc522_spi.h"

static void card_event(void *arg, esp_event_base_t base, int32_t type, void *data)
{
    rc522_picc_t *p = ((rc522_picc_state_changed_event_t *)data)->picc;
    if (p->state != RC522_PICC_STATE_ACTIVE) return;
    if (p->uid.length != 4 && p->uid.length != 7 && p->uid.length != 10) return;
    static const char hex[] = "0123456789ABCDEF";
    app_event_t e = {.type = EVT_RFID};
    for (unsigned i = 0; i < p->uid.length; ++i) {
        uint8_t b = p->uid.value[i];
        e.uid[2*i] = hex[b >> 4];
        e.uid[2*i+1] = hex[b & 15];
    }
    xQueueSend(g_event_q, &e, 0);
}

esp_err_t rfid_start(void)
{
    static spi_bus_config_t bus = {.miso_io_num=PIN_RC522_MISO, .mosi_io_num=PIN_RC522_MOSI,
        .sclk_io_num=PIN_RC522_SCLK, .quadwp_io_num=-1, .quadhd_io_num=-1};
    static rc522_spi_config_t spi = {.host_id=RC522_HOST, .bus_config=&bus,
        .dev_config={.spics_io_num=PIN_RC522_SS, .clock_speed_hz=RC522_SPI_HZ}, .rst_io_num=PIN_RC522_RST};
    rc522_driver_handle_t driver;
    rc522_handle_t scanner;
    esp_err_t err = rc522_spi_create(&spi, &driver);
    if (err != ESP_OK) return err;
    err = rc522_driver_install(driver);
    if (err != ESP_OK) return err;
    rc522_config_t cfg = {.driver=driver};
    err = rc522_create(&cfg, &scanner);
    if (err != ESP_OK) return err;
    err = rc522_register_events(scanner, RC522_EVENT_PICC_STATE_CHANGED, card_event, NULL);
    return err == ESP_OK ? rc522_start(scanner) : err;
}
