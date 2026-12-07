idf_component_register(SRCS "zigbee-protocol.c" "zb_battery_monitor.c" "adc-sensor.c" "led-status.c" "settings_store.c"
                    INCLUDE_DIRS "."
                    REQUIRES nvs_flash esp_adc esp_pm esp_driver_rmt battery_model)
