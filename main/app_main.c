/**
 * @file app_main.c
 * @brief Application entry and measurement task orchestration.
 *
 * Initializes storage, power management, ADC, LED, and Zigbee modules, then
 * samples battery voltage every CONFIG_VOLTMETER_MEASUREMENT_INTERVAL_MS (or
 * immediately when a remote threshold write notifies the measurement task).
 */
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "adc_sensor.h"
#include "battery_model.h"
#include "led_status.h"
#include "settings_store.h"
#include "zb_device.h"

#define TAG "APP_MAIN"

#define MEASUREMENT_TASK_STACK_BYTES 4096
#define MEASUREMENT_TASK_PRIORITY 2

static _Atomic TaskHandle_t s_measurement_task = NULL;

#if !CONFIG_ZB_ZCZR
static esp_err_t power_save_init(void)
{
    esp_err_t rc = ESP_OK;
#if CONFIG_PM_ENABLE
    int cur_cpu_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    esp_pm_config_t pm_config = {
        .max_freq_mhz = cur_cpu_freq_mhz,
        .min_freq_mhz = cur_cpu_freq_mhz,
#if CONFIG_FREERTOS_USE_TICKLESS_IDLE
        .light_sleep_enable = true,
#endif
    };
    rc = esp_pm_configure(&pm_config);
#endif
    return rc;
}
#endif // !CONFIG_ZB_ZCZR

static led_pulse_t pulse_for_alarm(battery_alarm_t alarm)
{
    switch (alarm) {
    case BATTERY_ALARM_CRITICAL:
        return LED_PULSE_CRITICAL;
    case BATTERY_ALARM_LOW:
        return LED_PULSE_LOW;
    case BATTERY_ALARM_OK:
    default:
        return LED_PULSE_OK;
    }
}

static void on_threshold_write(bool is_critical, uint8_t new_val_100mv)
{
    esp_err_t err = is_critical ? settings_store_save_critical_threshold(new_val_100mv)
                                : settings_store_save_low_threshold(new_val_100mv);
    if (err == ESP_OK) {
        led_status_pulse(LED_PULSE_OK);
    }

    TaskHandle_t task = atomic_load(&s_measurement_task);
    if (task) {
        xTaskNotifyGive(task);
    }
}

static void voltage_measurement_task(void *pvParameters)
{
    (void)pvParameters;
    battery_alarm_t prev_alarm = BATTERY_ALARM_OK;

    while (1) {
        float voltage_v = 0.0f;
        esp_err_t err = adc_sensor_read_voltage(&voltage_v);
        if (err == ESP_OK) {
            battery_thresholds_t thresholds = zb_device_get_thresholds();
            battery_reading_t reading = battery_evaluate(voltage_v, thresholds, prev_alarm);

            ESP_LOGI(TAG, "Voltage: %.2f V | ZB: %u (100mV), %u (0.5%%) | Thresholds: %.1fV/%.1fV | Alarm: %s%s",
                     reading.voltage_v, reading.zcl_voltage_100mv, reading.zcl_percent_half,
                     thresholds.critical_100mv / 10.0f, thresholds.low_100mv / 10.0f,
                     battery_alarm_to_string(reading.alarm), reading.is_charging ? " [charging]" : "");

            led_status_pulse(pulse_for_alarm(reading.alarm));

            bool alarm_changed = (reading.alarm != prev_alarm);
            prev_alarm = reading.alarm;

            zb_device_publish_reading(&reading, alarm_changed);
        } else {
            ESP_LOGW(TAG, "Skipping measurement cycle due to ADC read failure: %s", esp_err_to_name(err));
        }

        // Sleep until the next scheduled interval or an immediate wake from on_threshold_write().
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CONFIG_VOLTMETER_MEASUREMENT_INTERVAL_MS));
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(settings_store_init());
    ESP_ERROR_CHECK(zb_device_init_platform());
#if !CONFIG_ZB_ZCZR
    ESP_ERROR_CHECK(power_save_init());
#endif
    ESP_ERROR_CHECK(adc_sensor_init());
    led_status_init();

    battery_thresholds_t boot_thresholds = settings_store_load_thresholds();

    ESP_LOGI(TAG, "ESP32-H2 Zigbee Battery Monitor starting...");
    ESP_ERROR_CHECK(zb_device_start(boot_thresholds, on_threshold_write));

    TaskHandle_t task_handle = NULL;
    BaseType_t created = xTaskCreate(voltage_measurement_task, "voltage_measurement", MEASUREMENT_TASK_STACK_BYTES,
                                     NULL, MEASUREMENT_TASK_PRIORITY, &task_handle);
    if (created != pdPASS) {
        ESP_LOGE(TAG, "Failed to start voltage_measurement task");
        abort();
    }
    atomic_store(&s_measurement_task, task_handle);
}
