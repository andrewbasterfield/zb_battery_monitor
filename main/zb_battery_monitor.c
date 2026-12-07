/**
 * @file zb_battery_monitor.c
 * @brief Application entry: initializes power management, ADC, and Zigbee tasks.
 *
 * Two tasks:
 * - esp_zb_task owns the Zigbee stack and runs esp_zb_stack_main_loop().
 *   Stack callbacks (zigbee-protocol.c) run here with the stack lock held.
 * - voltage_measurement_task wakes every MEASUREMENT_INTERVAL_MS, samples the
 *   ADC without holding the lock, then acquires esp_zb_lock briefly to update
 *   attributes and send immediate alarm reports.
 *
 * Between measurements and Zigbee polls, FreeRTOS tickless idle and
 * esp_zb_sleep_now() put the ESP32-H2 into light sleep.
 */
#include "adc-sensor.h"
#include "led-status.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "battery_model.h"
#include "zigbee-protocol.h"

#define TAG "ZB_BATTERY_MONITOR"

// 1 = Router (relays for other devices), 0 = Sleepy End Device.
// Router mode also needs CONFIG_ZB_ZCZR=y in place of CONFIG_ZB_ZED in sdkconfig.
#define ROUTER_MODE 0

// Ensure domain alarm values stay aligned with ZCL Power Configuration BatteryAlarmState bits.
_Static_assert(BATTERY_ALARM_CRITICAL == (1u << ESP_ZB_ZCL_POWER_CONFIG_BATTERY_ALARM_MASK_VOLTAGE_LOW),
               "BATTERY_ALARM_CRITICAL must match ZCL Power Config bit 0");
_Static_assert(BATTERY_ALARM_LOW == (1u << ESP_ZB_ZCL_POWER_CONFIG_BATTERY_ALARM_MASK_ALARM1),
               "BATTERY_ALARM_LOW must match ZCL Power Config bit 1");

// Last alarm state written to BatteryAlarmState; also feeds hysteresis in battery_evaluate().
static battery_alarm_t previous_alarm_state = BATTERY_ALARM_OK;

/**
 * @brief Reads a u8 server attribute from the stack's attribute storage.
 *
 * @return The value, or 0 if the attribute does not exist. 0 fails
 *         THRESHOLD_IN_RANGE, so a missing threshold falls back to its default.
 */
static uint8_t read_zcl_attribute_uint8(uint8_t endpoint, uint16_t cluster_id, uint16_t attr_id) {
    esp_zb_zcl_attr_t *attr = esp_zb_zcl_get_attribute(endpoint, cluster_id, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr_id);
    if (attr && attr->data_p) {
        return *(uint8_t *)attr->data_p;
    }
    return 0;
}

/**
 * @brief Writes a local server attribute, logging failures instead of aborting.
 *
 * esp_zb_zcl_set_attribute_val() returns a ZCL status, not an esp_err_t, so it
 * must not be wrapped in ESP_ERROR_CHECK. A failed update skips one reading.
 */
static void set_zcl_attribute(uint16_t cluster_id, uint16_t attr_id, void *value) {
    esp_zb_zcl_status_t status = esp_zb_zcl_set_attribute_val(HA_ESP_VOLTAGE_SENSOR_ENDPOINT, cluster_id,
                                                               ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr_id, value, false);
    if (status != ESP_ZB_ZCL_STATUS_SUCCESS) {
        ESP_LOGW(TAG, "Set attribute 0x%04x on cluster 0x%04x failed: ZCL status 0x%02x", attr_id, cluster_id, status);
    }
}

/**
 * @brief Updates ZCL voltage, percentage, and alarm attributes for one reading.
 *
 * Caller must hold the Zigbee stack lock.
 */
static void update_zigbee_voltage_attributes(float battery_voltage)
{
    ESP_LOGI(TAG, "Battery Voltage: %.2f V", battery_voltage);

    // Re-read the thresholds each time: the coordinator may have changed them,
    // and the stack keeps its own copy rather than the locals registered at boot.
    uint8_t raw_critical = read_zcl_attribute_uint8(
        HA_ESP_VOLTAGE_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
        ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_MIN_THRESHOLD_ID);
    uint8_t raw_low = read_zcl_attribute_uint8(
        HA_ESP_VOLTAGE_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
        ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_THRESHOLD1_ID);

    // Backstop in case a write got past register_threshold_validation().
    if (!battery_threshold_is_valid(raw_critical)) {
        ESP_LOGW(TAG, "Min Threshold %d out of range, using default", raw_critical);
    }
    if (!battery_threshold_is_valid(raw_low)) {
        ESP_LOGW(TAG, "Threshold1 %d out of range, using default", raw_low);
    }
    if (battery_threshold_is_valid(raw_critical) && battery_threshold_is_valid(raw_low) && raw_low < raw_critical) {
        ESP_LOGW(TAG, "Threshold1 %d below Min Threshold %d, treating as equal", raw_low, raw_critical);
    }

    battery_thresholds_t thresholds = battery_thresholds_sanitize(raw_critical, raw_low);
    battery_reading_t reading = battery_evaluate(battery_voltage, thresholds, previous_alarm_state);

    ESP_LOGI(TAG, "Battery Percentage ZB: %d, Battery Voltage ZB: %d, Thresholds: %.1fV/%.1fV%s",
             reading.zcl_percent_half, reading.zcl_voltage_100mv,
             thresholds.critical_100mv / 10.0f, thresholds.low_100mv / 10.0f,
             reading.is_charging ? " (charging)" : "");

    // Reportable attributes are sent by the stack per configure_reporting().
    set_zcl_attribute(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID,
                      &reading.zcl_voltage_100mv);
    set_zcl_attribute(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
                      ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID, &reading.zcl_percent_half);
    set_zcl_attribute(ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID,
                      &reading.voltage_v);

    // Brief 200 ms activity pulse reflecting current alarm state.
    led_pulse_t pulse = (reading.alarm == BATTERY_ALARM_CRITICAL) ? LED_PULSE_CRITICAL :
                        (reading.alarm == BATTERY_ALARM_LOW)      ? LED_PULSE_LOW :
                                                                    LED_PULSE_OK;
    led_status_pulse(pulse);

    if (reading.alarm != previous_alarm_state) {
        previous_alarm_state = reading.alarm;
        ESP_LOGI(TAG, "Voltage alarm state changed to: %s", battery_alarm_to_string(reading.alarm));

        uint32_t alarm_bitmap = (uint32_t)reading.alarm;
        set_zcl_attribute(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
                          ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_ALARM_STATE_ID, &alarm_bitmap);

        // Report now rather than waiting for the reporting interval. Before joining
        // this is skipped; the periodic report picks the state up after join.
        if (zigbee_connected) {
            esp_err_t ret = esp_zb_zcl_manual_report(
                ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_ALARM_STATE_ID);
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "Alarm state report sent to coordinator");
            } else {
                ESP_LOGW(TAG, "Failed to send alarm state report (error: %s)", esp_err_to_name(ret));
            }
        }
    }
}

// Separate task so ADC sampling never blocks the Zigbee stack, and vTaskDelay
// lets FreeRTOS tickless idle enter light sleep between readings.
static void voltage_measurement_task(void *pvParameters)
{
    while (1) {
        float current_voltage = adc_sensor_read_voltage();
        esp_zb_lock_acquire(portMAX_DELAY);
        update_zigbee_voltage_attributes(current_voltage);
        esp_zb_lock_release();
        vTaskDelay(pdMS_TO_TICKS(MEASUREMENT_INTERVAL_MS));
    }
}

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

static void identify_notify_handler(uint8_t identify_on)
{
    ESP_LOGI(TAG, "Zigbee Identify: %s", identify_on ? "start" : "stop");
    led_status_set_identifying(identify_on != 0);
}

static void esp_zb_task(void *pvParameters)
{
    // --- Zigbee stack ---
    // Replaces the factory MAC-derived IEEE address with a fixed one.
    // Every board gets the same address: change it before putting two on one network.
    uint8_t custom_ieee_addr[8] = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x00, 0x00, 0x01};
    esp_zb_set_long_address(custom_ieee_addr);

    esp_zb_ieee_addr_t ieee_addr;
    esp_zb_get_long_address(ieee_addr);
    ESP_LOGI(TAG, "Device IEEE Address: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x",
        ieee_addr[7], ieee_addr[6], ieee_addr[5], ieee_addr[4],
        ieee_addr[3], ieee_addr[2], ieee_addr[1], ieee_addr[0]);

#if ROUTER_MODE
    ESP_LOGI(TAG, "Configuring as Zigbee Router");
    esp_zb_cfg_t network_config = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ROUTER,
        .install_code_policy = INSTALLCODE_POLICY_ENABLE,
        .nwk_cfg = {
            .zczr_cfg = {
                .max_children = 10,
            }
        },
    };
#else
    ESP_LOGI(TAG, "Configuring as Sleepy End Device");
    esp_zb_cfg_t network_config = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ED,
        .install_code_policy = INSTALLCODE_POLICY_ENABLE,
        .nwk_cfg = {
            .zed_cfg = {
                .ed_timeout = ED_AGING_TIMEOUT,
                .keep_alive = ED_KEEP_ALIVE,
            },
        },
    };
    // Must be called before esp_zb_init() so ZBOSS initializes as a sleepy ED.
    esp_zb_sleep_enable(true);
#endif
    ESP_LOGI(TAG, "Initializing Zigbee stack...");
    esp_zb_init(&network_config);

#if ROUTER_MODE
    ESP_LOGI(TAG, "Zigbee stack initialized with role: Router");
#else
    ESP_LOGI(TAG, "Zigbee stack initialized with role: End Device (sleep enabled)");
#endif
    ESP_LOGI(TAG, "Install code policy: %s", INSTALLCODE_POLICY_ENABLE ? "enabled" : "disabled");
    ESP_LOGI(TAG, "Channel mask: 0x%08x", (unsigned int)ESP_ZB_PRIMARY_CHANNEL_MASK);
    ESP_LOGI(TAG, "ED timeout: %d, Keep alive: %d", ED_AGING_TIMEOUT, ED_KEEP_ALIVE);

    // --- Clusters, all on one endpoint ---
    esp_zb_cluster_list_t *clusters = esp_zb_zcl_cluster_list_create();

    // Basic: identity. Z2M picks the converter by model identifier.
    esp_zb_attribute_list_t *basic_cluster_attributes = esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_BASIC);

    uint8_t zcl_version = ESP_ZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE;
    ESP_ERROR_CHECK(esp_zb_basic_cluster_add_attr(basic_cluster_attributes, ESP_ZB_ZCL_ATTR_BASIC_ZCL_VERSION_ID, &zcl_version));

#if ROUTER_MODE
    uint8_t power_source = 0x01; // ZCL: mains, single phase
#else
    uint8_t power_source = 0x03; // ZCL: battery
#endif
    ESP_ERROR_CHECK(esp_zb_basic_cluster_add_attr(basic_cluster_attributes, ESP_ZB_ZCL_ATTR_BASIC_POWER_SOURCE_ID, &power_source));

    ESP_ERROR_CHECK(esp_zb_basic_cluster_add_attr(basic_cluster_attributes, ESP_ZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, MANUFACTURER_NAME));
    ESP_ERROR_CHECK(esp_zb_basic_cluster_add_attr(basic_cluster_attributes, ESP_ZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID, MODEL_IDENTIFIER));

    ESP_ERROR_CHECK(esp_zb_cluster_list_add_basic_cluster(clusters, basic_cluster_attributes, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    // Identify: blinks the onboard RGB LED white while identify_time > 0.
    esp_zb_attribute_list_t *identify_cluster_attributes = esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_IDENTIFY);
    uint16_t identify_time = 0;
    ESP_ERROR_CHECK(esp_zb_identify_cluster_add_attr(identify_cluster_attributes, ESP_ZB_ZCL_ATTR_IDENTIFY_IDENTIFY_TIME_ID, &identify_time));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_identify_cluster(clusters, identify_cluster_attributes, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    // Power Configuration: voltage, percentage, thresholds and alarm state.
    esp_zb_attribute_list_t *power_config_cluster_attributes = esp_zb_power_config_cluster_create(NULL);

    // Thresholds persist in NVS namespace "storage", u8 in 100mV units:
    // "min_thresh" (critical) and "thresh1" (low). Written by zb_attribute_handler().
    nvs_handle_t my_handle;
    esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);

    battery_thresholds_t boot_thresholds = battery_thresholds_defaults();

    if (err == ESP_OK) {
        uint8_t stored_val;
        // Stored thresholds may predate validation; ignore anything out of range.
        if (nvs_get_u8(my_handle, "min_thresh", &stored_val) == ESP_OK) {
            if (battery_threshold_is_valid(stored_val)) {
                boot_thresholds.critical_100mv = stored_val;
                ESP_LOGI(TAG, "Loaded Min Threshold from NVS: %d", boot_thresholds.critical_100mv);
            } else {
                ESP_LOGW(TAG, "Ignoring out-of-range Min Threshold in NVS: %d", stored_val);
            }
        }
        if (nvs_get_u8(my_handle, "thresh1", &stored_val) == ESP_OK) {
            if (battery_threshold_is_valid(stored_val)) {
                boot_thresholds.low_100mv = stored_val;
                ESP_LOGI(TAG, "Loaded Threshold1 from NVS: %d", boot_thresholds.low_100mv);
            } else {
                ESP_LOGW(TAG, "Ignoring out-of-range Threshold1 in NVS: %d", stored_val);
            }
        }
        nvs_close(my_handle);
    } else {
        ESP_LOGW(TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
    }

    // The stack copies each initial value at registration. These locals are not
    // linked to the live attributes afterwards; see update_zigbee_voltage_attributes().

    // BatteryVoltage, 100mV units. Readable but not reportable: the SDK omits the
    // REPORTING flag (see README Known Issues). Analog Input carries the live value.
    uint8_t battery_voltage_zb = 120;
    ESP_ERROR_CHECK(esp_zb_power_config_cluster_add_attr(power_config_cluster_attributes, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID, &battery_voltage_zb));

    // BatteryPercentageRemaining, 0.5% units (200 = 100%).
    uint8_t battery_percent_zb = 100;
    ESP_ERROR_CHECK(esp_zb_power_config_cluster_add_attr(power_config_cluster_attributes, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID, &battery_percent_zb));

    // Thresholds added by hand with READ_WRITE access so the coordinator can set them.
    ESP_ERROR_CHECK(esp_zb_cluster_add_attr(power_config_cluster_attributes, ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_MIN_THRESHOLD_ID, ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &boot_thresholds.critical_100mv));

    ESP_ERROR_CHECK(esp_zb_cluster_add_attr(power_config_cluster_attributes, ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_THRESHOLD1_ID, ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &boot_thresholds.low_100mv));

    uint32_t initial_alarm_bitmap = (uint32_t)previous_alarm_state;
    ESP_ERROR_CHECK(esp_zb_power_config_cluster_add_attr(power_config_cluster_attributes, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_ALARM_STATE_ID, &initial_alarm_bitmap));

    ESP_ERROR_CHECK(esp_zb_cluster_list_add_power_config_cluster(clusters, power_config_cluster_attributes, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    // Analog Input: PresentValue is the voltage as a float, in volts. The only
    // full-precision, reportable voltage the device exposes.
    esp_zb_analog_input_cluster_cfg_t analog_input_cfg = {
        .out_of_service = false,
        .present_value = 0.0f,
        .status_flags = 0
    };
    esp_zb_attribute_list_t *analog_input_attributes = esp_zb_analog_input_cluster_create(&analog_input_cfg);
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_analog_input_cluster(clusters, analog_input_attributes, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    esp_zb_ep_list_t *endpoints = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t endpoint_config = {
        .endpoint = HA_ESP_VOLTAGE_SENSOR_ENDPOINT,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID,
        .app_device_version = 0
    };
    ESP_ERROR_CHECK(esp_zb_ep_list_add_ep(endpoints, clusters, endpoint_config));

    // --- Register and start ---
    ESP_ERROR_CHECK(esp_zb_device_register(endpoints));
    esp_zb_identify_notify_handler_register(HA_ESP_VOLTAGE_SENSOR_ENDPOINT, identify_notify_handler);
    esp_zb_core_action_handler_register(zb_action_handler);
    register_threshold_validation();
    ESP_ERROR_CHECK(esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK));

    ESP_LOGI(TAG, "Starting Zigbee stack...");
    // false: no autostart. Commissioning begins from esp_zb_app_signal_handler() on SKIP_STARTUP.
    ESP_ERROR_CHECK(esp_zb_start(false));
    ESP_LOGI(TAG, "Zigbee stack started, waiting for network events...");

    xTaskCreate(voltage_measurement_task, "voltage_measurement", 4096, NULL, 2, NULL);

    esp_zb_stack_main_loop();
}

void app_main(void)
{
    // --- Platform, NVS and Power Management ---
    esp_zb_platform_config_t platform_config = {
        .radio_config = {
            .radio_mode = ZB_RADIO_MODE_NATIVE,
        },
        .host_config = {
            .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE,
        },
    };

    // NVS holds our thresholds. Zigbee network state lives in the zb_storage partition.
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // Erasing loses stored thresholds; the defaults apply until they are set again.
        ESP_LOGW(TAG, "NVS corrupted or new version found, erasing...");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_LOGI(TAG, "NVS init result: %s", esp_err_to_name(ret));

    ESP_ERROR_CHECK(esp_zb_platform_config(&platform_config));
#if !ROUTER_MODE
    ESP_ERROR_CHECK(power_save_init());
#endif
    adc_sensor_init();
    led_status_init();

    ESP_LOGI(TAG, "ESP32-H2 Zigbee Battery Monitor starting...");
    xTaskCreate(esp_zb_task, "zigbee_main", 6144, NULL, 5, NULL);
}