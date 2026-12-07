idf_component_register(SRCS "app_main.c" "zb_device.c" "adc_sensor.c" "led_status.c" "settings_store.c"
                       INCLUDE_DIRS "."
                       REQUIRES nvs_flash esp_adc esp_pm esp_driver_rmt battery_model)
