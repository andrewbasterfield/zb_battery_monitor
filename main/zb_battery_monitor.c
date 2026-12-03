/**
 * @file zb_battery_monitor.c
 * @brief Application entry: builds the Zigbee device, then runs the main loop.
 *
 * Two tasks:
 * - voltage_measurement_task reads the ADC every MEASUREMENT_INTERVAL_MS and
 *   posts to voltage_queue.
 * - app_main owns the Zigbee stack. It drives the stack with
 *   esp_zb_stack_main_loop_iteration() and handles readings between iterations,
 *   so attribute access here needs no esp_zb_lock. Stack callbacks
 *   (zigbee-protocol.c) run on this task too.
 */
#include "adc-sensor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include <math.h>

#include "zigbee-protocol.h"

#define TAG "ZB_BATTERY_MONITOR"

// Last value written to BatteryAlarmState: 0, ALARM_LOW or ALARM_CRITICAL.
// Also feeds the hysteresis in compute_alarm_state().
static uint32_t previous_alarm_state = 0;

static QueueHandle_t voltage_queue;                // float volts, measurement task -> app_main

// Separate task so ADC sampling never delays stack processing.
static void voltage_measurement_task(void *pvParameters)
{
    float current_voltage = 0.0f;
    while (1) {
        current_voltage = adc_sensor_read_voltage();
        xQueueSend(voltage_queue, &current_voltage, 0);   // Drop the reading if the queue is full
        vTaskDelay(pdMS_TO_TICKS(MEASUREMENT_INTERVAL_MS));
    }
}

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

// BatteryAlarmState bits. Exactly one is set at a time; the Z2M converter maps
// 0/1/2 to ok/critical/low, and its battery_low is true for either.
#define ALARM_CRITICAL (1u << ESP_ZB_ZCL_POWER_CONFIG_BATTERY_ALARM_MASK_VOLTAGE_LOW) // Bit 0: below MinThreshold
#define ALARM_LOW      (1u << ESP_ZB_ZCL_POWER_CONFIG_BATTERY_ALARM_MASK_ALARM1)      // Bit 1: below Threshold1

/**
 * @brief Maps a voltage to a batteryAlarmState bitmap, with hysteresis.
 *
 * Alarms raise as soon as voltage drops below a threshold, but only clear once
 * it rises ALARM_HYSTERESIS_V above it. Stops noise near a threshold from
 * toggling the alarm, and sending a report, on every reading.
 *
 * @param voltage Measured voltage.
 * @param critical_v Critical threshold (batteryVoltageMinThreshold).
 * @param low_v Low threshold (batteryVoltageThreshold1).
 * @param prev_state Alarm state from the previous reading.
 * @return ALARM_CRITICAL, ALARM_LOW or 0.
 */
static uint32_t compute_alarm_state(float voltage, float critical_v, float low_v, uint32_t prev_state)
{
    float critical_exit = (prev_state == ALARM_CRITICAL) ? critical_v + ALARM_HYSTERESIS_V : critical_v;
    float low_exit = (prev_state != 0) ? low_v + ALARM_HYSTERESIS_V : low_v;

    if (voltage < critical_exit) {
        return ALARM_CRITICAL;
    }
    if (voltage < low_exit) {
        return ALARM_LOW;
    }
    return 0;
}

// 1 = Router (relays for other devices), 0 = End Device.
// Router mode also needs CONFIG_ZB_ZCZR=y in place of CONFIG_ZB_ZED in sdkconfig.
// Neither mode sleeps yet: power management is off, so the radio is always on.
#define ROUTER_MODE 0

void app_main(void)
{
    // --- Platform and NVS ---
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

    adc_sensor_init();

    ESP_LOGI(TAG, "ESP32-H2 Zigbee Battery Monitor starting...");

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
    ESP_LOGI(TAG, "Configuring as End Device");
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
#endif
    ESP_LOGI(TAG, "Initializing Zigbee stack...");
    esp_zb_init(&network_config);

    // Verbose stack logging for development. Noisy; lower before deployment.
    esp_log_level_set("ESP_ZB", ESP_LOG_DEBUG);
    esp_log_level_set("ESP_ZB_ZCL", ESP_LOG_DEBUG);
    esp_log_level_set("ESP_ZB_ZDO", ESP_LOG_DEBUG);
    
#if ROUTER_MODE
    ESP_LOGI(TAG, "Zigbee stack initialized with role: Router");
#else
    ESP_LOGI(TAG, "Zigbee stack initialized with role: End Device");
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
    //char sw_version[] = "1.0.0";
    //ESP_ERROR_CHECK(esp_zb_basic_cluster_add_attr(basic_cluster_attributes, ESP_ZB_ZCL_ATTR_BASIC_SW_BUILD_ID, sw_version));

    ESP_ERROR_CHECK(esp_zb_cluster_list_add_basic_cluster(clusters, basic_cluster_attributes, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    // Identify: required by the HA profile. There is no LED, so it does nothing visible.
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

    uint8_t battery_low_threshold = DEFAULT_CRITICAL_100MV;
    uint8_t battery_threshold1 = DEFAULT_LOW_100MV;

    if (err == ESP_OK) {
        uint8_t stored_val;
        // Stored thresholds may predate validation; ignore anything out of range.
        if (nvs_get_u8(my_handle, "min_thresh", &stored_val) == ESP_OK) {
            if (THRESHOLD_IN_RANGE(stored_val)) {
                battery_low_threshold = stored_val;
                ESP_LOGI(TAG, "Loaded Min Threshold from NVS: %d", battery_low_threshold);
            } else {
                ESP_LOGW(TAG, "Ignoring out-of-range Min Threshold in NVS: %d", stored_val);
            }
        }
        if (nvs_get_u8(my_handle, "thresh1", &stored_val) == ESP_OK) {
            if (THRESHOLD_IN_RANGE(stored_val)) {
                battery_threshold1 = stored_val;
                ESP_LOGI(TAG, "Loaded Threshold1 from NVS: %d", battery_threshold1);
            } else {
                ESP_LOGW(TAG, "Ignoring out-of-range Threshold1 in NVS: %d", stored_val);
            }
        }
        nvs_close(my_handle);
    } else {
        ESP_LOGW(TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
    }

    // The stack copies each initial value at registration. These locals are not
    // linked to the live attributes afterwards; see the measurement loop.

    // BatteryVoltage, 100mV units. Readable but not reportable: the SDK omits the
    // REPORTING flag (see README Known Issues). Analog Input carries the live value.
    uint8_t battery_voltage_zb = 120;
    ESP_ERROR_CHECK(esp_zb_power_config_cluster_add_attr(power_config_cluster_attributes, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID, &battery_voltage_zb));

    // BatteryPercentageRemaining, 0.5% units (200 = 100%).
    uint8_t battery_percent_zb = 100;
    ESP_ERROR_CHECK(esp_zb_power_config_cluster_add_attr(power_config_cluster_attributes, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID, &battery_percent_zb));

    // Thresholds added by hand with READ_WRITE access so the coordinator can set them.
    ESP_ERROR_CHECK(esp_zb_cluster_add_attr(power_config_cluster_attributes, ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_MIN_THRESHOLD_ID, ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &battery_low_threshold));

    ESP_ERROR_CHECK(esp_zb_cluster_add_attr(power_config_cluster_attributes, ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_THRESHOLD1_ID, ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &battery_threshold1));

    ESP_ERROR_CHECK(esp_zb_power_config_cluster_add_attr(power_config_cluster_attributes, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_ALARM_STATE_ID, &previous_alarm_state));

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
    esp_zb_core_action_handler_register(zb_action_handler);
    register_threshold_validation();
    ESP_ERROR_CHECK(esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK));


    ESP_LOGI(TAG, "Starting Zigbee stack...");
    // false: no autostart. Commissioning begins from esp_zb_app_signal_handler() on SKIP_STARTUP.
    ESP_ERROR_CHECK(esp_zb_start(false));
    ESP_LOGI(TAG, "Zigbee stack started, waiting for network events...");


    // --- Measurement task and main loop ---
    voltage_queue = xQueueCreate(4, sizeof(float));
    xTaskCreate(voltage_measurement_task, "voltage_measurement", 4096, NULL, 2, NULL);

    // Each pass waits up to 50 ms for a reading, then runs one stack iteration.
    // That timeout bounds Zigbee latency; keep it short.
    while (1) {

        float battery_voltage;
        if (xQueueReceive(voltage_queue, &battery_voltage, pdMS_TO_TICKS(50))) {
            ESP_LOGI(TAG, "Battery Voltage: %.2f V", battery_voltage);

            // Re-read the thresholds each time: the coordinator may have changed them,
            // and the stack keeps its own copy rather than the locals registered above.
            battery_low_threshold = read_zcl_attribute_uint8(HA_ESP_VOLTAGE_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_MIN_THRESHOLD_ID);
            battery_threshold1 = read_zcl_attribute_uint8(HA_ESP_VOLTAGE_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_THRESHOLD1_ID);

            // Backstop in case a write got past register_threshold_validation().
            if (!THRESHOLD_IN_RANGE(battery_low_threshold)) {
                ESP_LOGW(TAG, "Min Threshold %d out of range, using default", battery_low_threshold);
                battery_low_threshold = DEFAULT_CRITICAL_100MV;
            }
            if (!THRESHOLD_IN_RANGE(battery_threshold1)) {
                ESP_LOGW(TAG, "Threshold1 %d out of range, using default", battery_threshold1);
                battery_threshold1 = DEFAULT_LOW_100MV;
            }
            // Inverted pair: collapse the LOW band instead of rejecting either write.
            // Lets the user raise both thresholds in either order.
            if (battery_threshold1 < battery_low_threshold) {
                ESP_LOGW(TAG, "Threshold1 %d below Min Threshold %d, treating as equal", battery_threshold1, battery_low_threshold);
                battery_threshold1 = battery_low_threshold;
            }

            float min_threshold_v = battery_low_threshold / 10.0f;
            float threshold1_v = battery_threshold1 / 10.0f;

            uint32_t current_alarm_state = compute_alarm_state(battery_voltage, min_threshold_v, threshold1_v, previous_alarm_state);

            // Round, don't truncate: 12.19V must read 12.2V, not 12.1V.
            battery_voltage_zb = (uint8_t)lroundf(battery_voltage * 10.0f);

            // Linear between EMPTY and FULLY_CHARGED, in 0.5% units. Floor is 1, not 0,
            // because Z2M ignores a 0 report. Only meaningful at rest: a charging
            // battery reads 100%.
            battery_percent_zb = (battery_voltage <= EMPTY_VOLTAGE_THRESHOLD) ? 1 :
                              (battery_voltage >= FULLY_CHARGED_VOLTAGE_THRESHOLD) ? 200 :
                              (uint8_t)(((battery_voltage - EMPTY_VOLTAGE_THRESHOLD) /
                              (FULLY_CHARGED_VOLTAGE_THRESHOLD - EMPTY_VOLTAGE_THRESHOLD)) * 200);
            ESP_LOGI(TAG, "Battery Percentage ZB: %d, Battery Voltage ZB: %d, Thresholds: %.1fV/%.1fV", 
                     battery_percent_zb, battery_voltage_zb, min_threshold_v, threshold1_v);

            // Reportable attributes are sent by the stack per configure_reporting().
            set_zcl_attribute(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID, &battery_voltage_zb);
            set_zcl_attribute(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID, &battery_percent_zb);

            set_zcl_attribute(ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, &battery_voltage);

            if (current_alarm_state != previous_alarm_state) {
                previous_alarm_state = current_alarm_state;
                ESP_LOGI(TAG, "Voltage alarm state changed to: %s",
                         (current_alarm_state == 0) ? "OK" :
                         (current_alarm_state == 1) ? "CRITICAL" :
                         (current_alarm_state == 2) ? "LOW" : "UNSUPPORTED");

                set_zcl_attribute(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_ALARM_STATE_ID, &current_alarm_state);

                // Report now rather than waiting for the reporting interval. Before joining
                // this is skipped; the periodic report picks the state up after join.
                if (zigbee_connected) {
                    esp_err_t ret = esp_zb_zcl_manual_report(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_ALARM_STATE_ID);
                    if (ret == ESP_OK) {
                        ESP_LOGI(TAG, "Alarm state report sent to coordinator");
                    } else {
                        ESP_LOGW(TAG, "Failed to send alarm state report (error: %s)", esp_err_to_name(ret));
                    }
                }
            }
        }
        // Must run every pass: all network traffic, callbacks and reports happen here.
        esp_zb_stack_main_loop_iteration();
    }
}