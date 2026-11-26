idf_component_register(SRCS "ota_handler.c" "ble_gatt.c" "uart_handler.c" "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES nvs_flash esp_timer bt app_update esp_driver_uart esp_driver_gpio esp_pm)
