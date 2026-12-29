idf_component_register(
    SRCS "main.c" "ble_key.c" "i2c_bus.c" "keypad.c" "input_task.c" "fsm_task.c" "rfid.c" "credentials.c" "finger.c"
         "display_task.c" "preview.c" "camera_setup.c" "face_task.cpp"
    INCLUDE_DIRS "."
    REQUIRES driver esp_driver_ledc esp_driver_uart esp_driver_gpio esp_driver_i2c esp_driver_spi esp_lcd nvs_flash esp_timer bt
    PRIV_REQUIRES esp_hw_support esp_system mbedtls esp32-camera spiflash_fatfs
)
