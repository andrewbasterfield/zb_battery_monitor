/**
 * @file zb_device.c
 * @brief Zigbee stack task, cluster setup, binding, reporting, and ZCL callbacks.
 *
 * All esp_zb_* types and stack lock acquisitions live inside this module.
 */
#include "zb_device.h"

#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_zigbee_core.h"
#include "zcl/esp_zigbee_zcl_power_config.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "led_status.h"

#if !defined(CONFIG_ZB_ZCZR) && !defined(CONFIG_ZB_ZED)
#error "Select either CONFIG_ZB_ZED (End Device) or CONFIG_ZB_ZCZR (Router) in sdkconfig"
#endif

// Ensure domain alarm enum values match ZCL Power Configuration BatteryAlarmState bits.
_Static_assert(BATTERY_ALARM_CRITICAL == (1u << ESP_ZB_ZCL_POWER_CONFIG_BATTERY_ALARM_MASK_VOLTAGE_LOW),
               "BATTERY_ALARM_CRITICAL must match ZCL Power Config bit 0");
_Static_assert(BATTERY_ALARM_LOW == (1u << ESP_ZB_ZCL_POWER_CONFIG_BATTERY_ALARM_MASK_ALARM1),
               "BATTERY_ALARM_LOW must match ZCL Power Config bit 1");

#define TAG "ZB_DEVICE"

#define MANUFACTURER_NAME "andrewbasterfield"
#define MODEL_IDENTIFIER "zb-battery-monitor" // Matched by esp_voltmeter.mjs

#define COORDINATOR_ADDR 0x0000
#define HA_VOLTAGE_SENSOR_ENDPOINT 1
#define INSTALLCODE_POLICY_ENABLE false
#define ED_AGING_TIMEOUT ESP_ZB_ED_AGING_TIMEOUT_64MIN
#define PRIMARY_CHANNEL_MASK ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK

#define ZB_TASK_STACK_BYTES 6144
#define ZB_TASK_PRIORITY 5

// Default device-side attribute reporting intervals (Z2M may override during interview).
#define REPORT_PERCENT_MIN_INTERVAL_S 60
#define REPORT_PERCENT_MAX_INTERVAL_S 600
#define REPORT_PERCENT_DELTA_HALF_PCT 2 // 1.0% in 0.5% ZCL units

#define REPORT_ALARM_MIN_INTERVAL_S 5
#define REPORT_ALARM_MAX_INTERVAL_S 900

#define REPORT_ANALOG_MIN_INTERVAL_S 60
#define REPORT_ANALOG_MAX_INTERVAL_S 600
#define REPORT_ANALOG_DELTA_V 0.1f

static bool s_connected = false;
static battery_thresholds_t s_boot_thresholds;
static zb_threshold_write_cb_t s_on_threshold_write = NULL;
static TaskHandle_t s_startup_waiter = NULL;

/**
 * @brief Pre-write range check for Power Configuration threshold attributes.
 *
 * Ordering between the two thresholds is deliberately not enforced here so the
 * coordinator can raise or lower both attributes in either order.
 */
static signed int power_config_check_value(uint16_t attr_id, uint8_t endpoint, uint8_t *value)
{
    (void)endpoint;
    if (attr_id == ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_MIN_THRESHOLD_ID ||
        attr_id == ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_THRESHOLD1_ID) {
        if (!value || !battery_threshold_is_valid(*value)) {
            ESP_LOGW(TAG, "Rejected write to attribute 0x%04x: %d outside %d-%d", attr_id, value ? *value : -1,
                     BATTERY_THRESHOLD_MIN_100MV, BATTERY_THRESHOLD_MAX_100MV);
            return ESP_ERR_INVALID_ARG;
        }
    }
    return ESP_OK;
}

// No-op required because esp-zigbee-lib rejects a NULL write_attr_cb with ESP_ERR_INVALID_ARG.
static void power_config_write_attr(uint8_t endpoint, uint16_t attr_id, uint8_t *new_value, uint16_t manuf_code)
{
    (void)endpoint;
    (void)attr_id;
    (void)new_value;
    (void)manuf_code;
}

static void register_threshold_validation(void)
{
    esp_zb_zcl_custom_cluster_handlers_t handlers = {
        .cluster_id = ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .check_value_cb = power_config_check_value,
        .write_attr_cb = power_config_write_attr,
    };
    esp_err_t err = esp_zb_zcl_custom_cluster_handlers_update(handlers);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Threshold write validation not registered: %s", esp_err_to_name(err));
    }
}

static uint8_t read_zcl_attribute_uint8_locked(uint16_t cluster_id, uint16_t attr_id)
{
    esp_zb_zcl_attr_t *attr =
        esp_zb_zcl_get_attribute(HA_VOLTAGE_SENSOR_ENDPOINT, cluster_id, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr_id);
    if (attr && attr->data_p) {
        return *(const uint8_t *)attr->data_p;
    }
    return 0;
}

static void set_zcl_attribute_locked(uint16_t cluster_id, uint16_t attr_id, void *value)
{
    esp_zb_zcl_status_t status = esp_zb_zcl_set_attribute_val(
        HA_VOLTAGE_SENSOR_ENDPOINT, cluster_id, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr_id, value, false);
    if (status != ESP_ZB_ZCL_STATUS_SUCCESS) {
        ESP_LOGW(TAG, "Set attribute 0x%04x on cluster 0x%04x failed: ZCL status 0x%02x", attr_id, cluster_id, status);
    }
}

static esp_err_t send_bound_report_locked(uint16_t cluster_id, uint16_t attr_id)
{
    esp_zb_zcl_report_attr_cmd_t report_cmd = {
        .address_mode = ESP_ZB_APS_ADDR_MODE_DST_ADDR_ENDP_NOT_PRESENT,
        .zcl_basic_cmd.src_endpoint = HA_VOLTAGE_SENSOR_ENDPOINT,
        .clusterID = cluster_id,
        .attributeID = attr_id,
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI,
    };
    return esp_zb_zcl_report_attr_cmd_req(&report_cmd);
}

static void retry_steering_cb(uint8_t param)
{
    (void)param;
    ESP_LOGI(TAG, "Retrying network steering...");
    esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
}

static void bind_callback(esp_zb_zdp_status_t zdo_status, void *user_ctx)
{
    esp_zb_zdo_bind_req_param_t *bind_req = (esp_zb_zdo_bind_req_param_t *)user_ctx;
    if (zdo_status == ESP_ZB_ZDP_STATUS_SUCCESS) {
        ESP_LOGI(TAG, "Bound cluster 0x%04x on endpoint %d", bind_req->cluster_id, bind_req->src_endp);
    }
    free(bind_req);
}

static void bind_cluster_to_coordinator(uint16_t cluster_id)
{
    esp_zb_zdo_bind_req_param_t *bind_req = calloc(1, sizeof(esp_zb_zdo_bind_req_param_t));
    if (!bind_req) {
        ESP_LOGE(TAG, "Out of memory binding cluster 0x%04x", cluster_id);
        return;
    }
    bind_req->req_dst_addr = esp_zb_get_short_address();
    bind_req->src_endp = HA_VOLTAGE_SENSOR_ENDPOINT;
    bind_req->dst_endp = HA_VOLTAGE_SENSOR_ENDPOINT;
    bind_req->cluster_id = cluster_id;
    bind_req->dst_addr_mode = ESP_ZB_ZDO_BIND_DST_ADDR_MODE_64_BIT_EXTENDED;

    // The coordinator's IEEE may not be in the address table immediately after join.
    // Skip rather than abort; Z2M/ZHA establish their own binding during interview.
    esp_err_t err = esp_zb_ieee_address_by_short(COORDINATOR_ADDR, bind_req->dst_address_u.addr_long);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Coordinator IEEE unknown (%s), skipping self-bind for cluster 0x%04x", esp_err_to_name(err),
                 cluster_id);
        free(bind_req);
        return;
    }
    esp_zb_get_long_address(bind_req->src_address);
    esp_zb_zdo_device_bind_req(bind_req, bind_callback, bind_req);
}

static void configure_binding(void)
{
    bind_cluster_to_coordinator(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG);
    bind_cluster_to_coordinator(ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT);
}

static void configure_reporting(void)
{
    // Destination is our own short address: installs local reporting entries.
    esp_zb_zcl_config_report_cmd_t report_cmd = {
        .zcl_basic_cmd.dst_addr_u.addr_short = esp_zb_get_short_address(),
        .zcl_basic_cmd.dst_endpoint = HA_VOLTAGE_SENSOR_ENDPOINT,
        .zcl_basic_cmd.src_endpoint = HA_VOLTAGE_SENSOR_ENDPOINT,
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .clusterID = ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
    };

    static uint8_t reportable_change_percentage = REPORT_PERCENT_DELTA_HALF_PCT;
    static uint32_t reportable_change_alarm = 1; // Ignored for bitmaps; any change reports

    esp_zb_zcl_config_report_record_t records[] = {
        {
            .direction = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
            .attributeID = ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID,
            .attrType = ESP_ZB_ZCL_ATTR_TYPE_U8,
            .min_interval = REPORT_PERCENT_MIN_INTERVAL_S,
            .max_interval = REPORT_PERCENT_MAX_INTERVAL_S,
            .reportable_change = &reportable_change_percentage,
        },
        {
            .direction = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
            .attributeID = ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_ALARM_STATE_ID,
            .attrType = ESP_ZB_ZCL_ATTR_TYPE_32BITMAP,
            .min_interval = REPORT_ALARM_MIN_INTERVAL_S,
            .max_interval = REPORT_ALARM_MAX_INTERVAL_S,
            .reportable_change = &reportable_change_alarm,
        },
    };

    report_cmd.record_number = sizeof(records) / sizeof(records[0]);
    report_cmd.record_field = records;
    esp_zb_zcl_config_report_cmd_req(&report_cmd);

    esp_zb_zcl_config_report_cmd_t report_cmd_analog = {
        .zcl_basic_cmd.dst_addr_u.addr_short = esp_zb_get_short_address(),
        .zcl_basic_cmd.dst_endpoint = HA_VOLTAGE_SENSOR_ENDPOINT,
        .zcl_basic_cmd.src_endpoint = HA_VOLTAGE_SENSOR_ENDPOINT,
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .clusterID = ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
    };

    static float reportable_change_analog = REPORT_ANALOG_DELTA_V;

    esp_zb_zcl_config_report_record_t records_analog[] = {
        {
            .direction = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
            .attributeID = ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID,
            .attrType = ESP_ZB_ZCL_ATTR_TYPE_SINGLE,
            .min_interval = REPORT_ANALOG_MIN_INTERVAL_S,
            .max_interval = REPORT_ANALOG_MAX_INTERVAL_S,
            .reportable_change = &reportable_change_analog,
        },
    };

    report_cmd_analog.record_number = sizeof(records_analog) / sizeof(records_analog[0]);
    report_cmd_analog.record_field = records_analog;
    esp_zb_zcl_config_report_cmd_req(&report_cmd_analog);

    ESP_LOGI(TAG, "Configured reporting for Power Config and Analog Input");
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p = signal_struct->p_app_signal;
    esp_err_t err_status = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig_type = *p_sg_p;

    switch (sig_type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Zigbee stack initialized");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Device started up in %s factory-reset mode", esp_zb_bdb_is_factory_new() ? "" : "non");
            if (esp_zb_bdb_is_factory_new()) {
                led_status_set_joining(true);
                ESP_LOGI(TAG, "Factory new device - starting network steering");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            } else {
#if CONFIG_ZB_ZCZR
                // Per Zigbee BDB spec, Network Steering on a joined Router opens Permit
                // Joining for 180 s instead of rejoining; resume directly from stored NVRAM.
                ESP_LOGI(TAG, "Router rebooted on existing network");
                s_connected = true;
                led_status_set_joining(false);
                led_status_pulse(LED_PULSE_OK);
                configure_reporting();
                configure_binding();
#else
                led_status_set_joining(true);
                ESP_LOGI(TAG, "Non-factory End Device - attempting to rejoin network");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
#endif
            }
            ESP_LOGI(TAG, "PAN ID: 0x%04hx, Channel: %d", esp_zb_get_pan_id(), esp_zb_get_current_channel());
        } else {
            ESP_LOGE(TAG, "Failed to initialize Zigbee stack (status: %s, code: 0x%x)", esp_err_to_name(err_status),
                     err_status);
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Successfully joined network");
            s_connected = true;
            led_status_set_joining(false);
            led_status_pulse(LED_PULSE_OK);
            configure_reporting();
            configure_binding();
            esp_zb_ieee_addr_t extended_pan_id;
            esp_zb_get_extended_pan_id(extended_pan_id);
            ESP_LOGI(TAG,
                     "Joined network (Extended PAN ID: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x, PAN ID: 0x%04hx, "
                     "Channel: %d)",
                     extended_pan_id[7], extended_pan_id[6], extended_pan_id[5], extended_pan_id[4], extended_pan_id[3],
                     extended_pan_id[2], extended_pan_id[1], extended_pan_id[0], esp_zb_get_pan_id(),
                     esp_zb_get_current_channel());
        } else {
            ESP_LOGI(TAG, "Network steering failed (%s), retrying in 1 second...", esp_err_to_name(err_status));
            esp_zb_scheduler_alarm(retry_steering_cb, 0, 1000);
        }
        break;
    case ESP_ZB_COMMON_SIGNAL_CAN_SLEEP:
        ESP_LOGD(TAG, "Zigbee can sleep");
        esp_zb_sleep_now();
        break;
    case ESP_ZB_ZDO_SIGNAL_LEAVE:
        ESP_LOGI(TAG, "Left network, retrying steering in 3 seconds...");
        s_connected = false;
        led_status_set_joining(true);
        esp_zb_scheduler_alarm(retry_steering_cb, 0, 3000);
        break;
    default:
        ESP_LOGI(TAG, "ZDO signal: %s (0x%x), status: %s", esp_zb_zdo_signal_to_string(sig_type), sig_type,
                 esp_err_to_name(err_status));
        break;
    }
}

static esp_err_t zb_attribute_handler(const esp_zb_zcl_set_attr_value_message_t *message)
{
    ESP_RETURN_ON_FALSE(message, ESP_FAIL, TAG, "Empty attribute message");
    ESP_RETURN_ON_FALSE(message->info.status == ESP_ZB_ZCL_STATUS_SUCCESS, ESP_ERR_INVALID_ARG, TAG,
                        "Received attribute write with error status(%d)", message->info.status);

    ESP_LOGI(TAG, "Received ZCL attribute(0x%04x) write on cluster(0x%04x)", message->attribute.id,
             message->info.cluster);

    if (message->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG && message->attribute.data.value) {
        bool is_critical = (message->attribute.id == ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_MIN_THRESHOLD_ID);
        bool is_low = (message->attribute.id == ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_THRESHOLD1_ID);

        if (is_critical || is_low) {
            uint8_t val = *(const uint8_t *)message->attribute.data.value;
            if (s_on_threshold_write) {
                s_on_threshold_write(is_critical, val);
            }
        }
    }

    return ESP_OK;
}

static esp_err_t zb_read_attr_resp_handler(const esp_zb_zcl_cmd_read_attr_resp_message_t *message)
{
    ESP_RETURN_ON_FALSE(message, ESP_FAIL, TAG, "Empty read response");
    ESP_RETURN_ON_FALSE(message->info.status == ESP_ZB_ZCL_STATUS_SUCCESS, ESP_ERR_INVALID_ARG, TAG,
                        "Read response error status(%d)", message->info.status);

    if (message->variables) {
        ESP_LOGI(TAG, "Read attribute response: cluster(0x%x), attribute(0x%x), type(0x%x), value(%d)",
                 message->info.cluster, message->variables->attribute.id, message->variables->attribute.data.type,
                 message->variables->attribute.data.value ? *(const uint8_t *)message->variables->attribute.data.value
                                                          : 0);
    }
    return ESP_OK;
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    esp_err_t ret = ESP_OK;
    switch (callback_id) {
    case ESP_ZB_CORE_SET_ATTR_VALUE_CB_ID:
        ret = zb_attribute_handler((const esp_zb_zcl_set_attr_value_message_t *)message);
        break;
    case ESP_ZB_CORE_IDENTIFY_EFFECT_CB_ID: {
        const esp_zb_zcl_identify_effect_message_t *effect = (const esp_zb_zcl_identify_effect_message_t *)message;
        ESP_LOGI(TAG, "Identify trigger effect: id=0x%02x variant=0x%02x", effect->effect_id, effect->effect_variant);
        if (effect->effect_id == ESP_ZB_ZCL_IDENTIFY_EFFECT_ID_STOP ||
            effect->effect_id == ESP_ZB_ZCL_IDENTIFY_EFFECT_ID_FINISH_EFFECT) {
            led_status_set_identifying(false);
        } else {
            led_status_pulse(LED_PULSE_OK);
        }
        break;
    }
    case ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID:
        ret = zb_read_attr_resp_handler((const esp_zb_zcl_cmd_read_attr_resp_message_t *)message);
        break;
    case ESP_ZB_CORE_CMD_DEFAULT_RESP_CB_ID: {
        const esp_zb_zcl_cmd_default_resp_message_t *resp = (const esp_zb_zcl_cmd_default_resp_message_t *)message;
        ESP_LOGD(TAG, "Default Response: cluster=0x%04X resp_to=0x%02X status=0x%02X", resp->info.cluster,
                 resp->resp_to_cmd, resp->status_code);
        if (resp->status_code != ESP_ZB_ZCL_STATUS_SUCCESS) {
            ESP_LOGW(TAG, "ZCL command 0x%02X on cluster 0x%04X failed with status=0x%02X", resp->resp_to_cmd,
                     resp->info.cluster, resp->status_code);
        }
        break;
    }
    case ESP_ZB_CORE_CMD_REPORT_CONFIG_RESP_CB_ID: {
        const esp_zb_zcl_cmd_config_report_resp_message_t *resp =
            (const esp_zb_zcl_cmd_config_report_resp_message_t *)message;
        const esp_zb_zcl_config_report_resp_variable_t *record = resp->variables;
        ESP_LOGI(TAG, "Config Report Response: cluster_id=0x%04X", resp->info.cluster);
        while (record) {
            ESP_LOGI(TAG, "  attribute_id=0x%04X, direction=0x%02X, status=0x%02X", record->attribute_id,
                     record->direction, record->status);
            record = record->next;
        }
        break;
    }
    default:
        ESP_LOGW(TAG, "Unhandled Zigbee action callback (0x%x)", callback_id);
        break;
    }
    return ret;
}

static void identify_notify_handler(uint8_t identify_on)
{
    ESP_LOGI(TAG, "Zigbee Identify: %s", identify_on ? "start" : "stop");
    led_status_set_identifying(identify_on != 0);
}

static esp_err_t add_basic_zcl_string(esp_zb_attribute_list_t *attr_list, uint16_t attr_id, const char *str)
{
    size_t len = strlen(str);
    if (len > 254) {
        return ESP_ERR_INVALID_SIZE;
    }
    uint8_t zcl_str[256];
    zcl_str[0] = (uint8_t)len;
    memcpy(&zcl_str[1], str, len);
    return esp_zb_basic_cluster_add_attr(attr_list, attr_id, zcl_str);
}

static esp_zb_ep_list_t *create_device_endpoints(battery_thresholds_t boot_thresholds)
{
    esp_zb_cluster_list_t *clusters = esp_zb_zcl_cluster_list_create();

    // Basic cluster: identity and power source.
    esp_zb_attribute_list_t *basic_attrs = esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_BASIC);
    uint8_t zcl_version = ESP_ZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE;
#if CONFIG_ZB_ZCZR
    uint8_t power_source = 0x01; // ZCL: mains, single phase
#else
    uint8_t power_source = 0x03; // ZCL: battery
#endif
    ESP_ERROR_CHECK(esp_zb_basic_cluster_add_attr(basic_attrs, ESP_ZB_ZCL_ATTR_BASIC_ZCL_VERSION_ID, &zcl_version));
    ESP_ERROR_CHECK(esp_zb_basic_cluster_add_attr(basic_attrs, ESP_ZB_ZCL_ATTR_BASIC_POWER_SOURCE_ID, &power_source));
    ESP_ERROR_CHECK(add_basic_zcl_string(basic_attrs, ESP_ZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, MANUFACTURER_NAME));
    ESP_ERROR_CHECK(add_basic_zcl_string(basic_attrs, ESP_ZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID, MODEL_IDENTIFIER));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_basic_cluster(clusters, basic_attrs, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    // Identify cluster: blinks onboard RGB LED white while identify_time > 0.
    esp_zb_attribute_list_t *identify_attrs = esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_IDENTIFY);
    uint16_t identify_time = 0;
    ESP_ERROR_CHECK(
        esp_zb_identify_cluster_add_attr(identify_attrs, ESP_ZB_ZCL_ATTR_IDENTIFY_IDENTIFY_TIME_ID, &identify_time));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_identify_cluster(clusters, identify_attrs, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    // Power Configuration cluster: voltage (100 mV), percentage (0.5%), writable thresholds, and alarm bitmap.
    esp_zb_attribute_list_t *power_attrs = esp_zb_power_config_cluster_create(NULL);
    uint8_t initial_voltage_zb = 120;
    uint8_t initial_percent_zb = 100;
    uint8_t initial_critical = boot_thresholds.critical_100mv;
    uint8_t initial_low = boot_thresholds.low_100mv;
    uint32_t initial_alarm = (uint32_t)BATTERY_ALARM_OK;

    ESP_ERROR_CHECK(esp_zb_power_config_cluster_add_attr(
        power_attrs, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID, &initial_voltage_zb));
    ESP_ERROR_CHECK(esp_zb_power_config_cluster_add_attr(
        power_attrs, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID, &initial_percent_zb));
    ESP_ERROR_CHECK(esp_zb_cluster_add_attr(power_attrs, ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
                                            ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_MIN_THRESHOLD_ID,
                                            ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE,
                                            &initial_critical));
    ESP_ERROR_CHECK(esp_zb_cluster_add_attr(power_attrs, ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
                                            ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_THRESHOLD1_ID,
                                            ESP_ZB_ZCL_ATTR_TYPE_U8, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &initial_low));
    ESP_ERROR_CHECK(esp_zb_power_config_cluster_add_attr(
        power_attrs, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_ALARM_STATE_ID, &initial_alarm));
    ESP_ERROR_CHECK(
        esp_zb_cluster_list_add_power_config_cluster(clusters, power_attrs, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    // Analog Input cluster: full-precision float voltage with automatic reporting.
    esp_zb_analog_input_cluster_cfg_t analog_cfg = {
        .out_of_service = false,
        .present_value = 0.0f,
        .status_flags = 0,
    };
    esp_zb_attribute_list_t *analog_attrs = esp_zb_analog_input_cluster_create(&analog_cfg);
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_analog_input_cluster(clusters, analog_attrs, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    esp_zb_ep_list_t *endpoints = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t ep_cfg = {
        .endpoint = HA_VOLTAGE_SENSOR_ENDPOINT,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID,
        .app_device_version = 0,
    };
    ESP_ERROR_CHECK(esp_zb_ep_list_add_ep(endpoints, clusters, ep_cfg));
    return endpoints;
}

static void esp_zb_task(void *pvParameters)
{
    (void)pvParameters;

    // Fixed IEEE address for deterministic pairing; change before putting two boards on one network.
    uint8_t custom_ieee_addr[8] = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x00, 0x00, 0x01};
    esp_zb_set_long_address(custom_ieee_addr);

    esp_zb_ieee_addr_t ieee_addr;
    esp_zb_get_long_address(ieee_addr);
    ESP_LOGI(TAG, "Device IEEE Address: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x", ieee_addr[7], ieee_addr[6],
             ieee_addr[5], ieee_addr[4], ieee_addr[3], ieee_addr[2], ieee_addr[1], ieee_addr[0]);

#if CONFIG_ZB_ZCZR
    esp_zb_cfg_t network_config = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ROUTER,
        .install_code_policy = INSTALLCODE_POLICY_ENABLE,
        .nwk_cfg = {
            .zczr_cfg = {
                .max_children = CONFIG_VOLTMETER_ROUTER_MAX_CHILDREN,
            },
        },
    };
#else
    esp_zb_cfg_t network_config = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ED,
        .install_code_policy = INSTALLCODE_POLICY_ENABLE,
        .nwk_cfg = {
            .zed_cfg = {
                .ed_timeout = ED_AGING_TIMEOUT,
                .keep_alive = CONFIG_VOLTMETER_ED_KEEP_ALIVE_MS,
            },
        },
    };
    // Must precede esp_zb_init() so ZBOSS initializes as a Sleepy End Device.
    esp_zb_sleep_enable(true);
#endif

    esp_zb_init(&network_config);

#if CONFIG_ZB_ZCZR
    ESP_LOGI(TAG, "Initialized Zigbee Router (max children: %d, channel mask: 0x%08x)",
             CONFIG_VOLTMETER_ROUTER_MAX_CHILDREN, (unsigned int)PRIMARY_CHANNEL_MASK);
#else
    ESP_LOGI(TAG, "Initialized Sleepy End Device (timeout: %d, keep alive: %d ms, channel mask: 0x%08x)",
             ED_AGING_TIMEOUT, CONFIG_VOLTMETER_ED_KEEP_ALIVE_MS, (unsigned int)PRIMARY_CHANNEL_MASK);
#endif

    esp_zb_ep_list_t *endpoints = create_device_endpoints(s_boot_thresholds);
    ESP_ERROR_CHECK(esp_zb_device_register(endpoints));
    esp_zb_identify_notify_handler_register(HA_VOLTAGE_SENSOR_ENDPOINT, identify_notify_handler);
    esp_zb_core_action_handler_register(zb_action_handler);
    register_threshold_validation();
    ESP_ERROR_CHECK(esp_zb_set_primary_network_channel_set(PRIMARY_CHANNEL_MASK));

    ESP_ERROR_CHECK(esp_zb_start(false));
    ESP_LOGI(TAG, "Zigbee stack started");

    // Release zb_device_start() now that the stack lock and ZCL attribute tables are ready.
    if (s_startup_waiter) {
        xTaskNotifyGive(s_startup_waiter);
        s_startup_waiter = NULL;
    }

    esp_zb_stack_main_loop();
}

esp_err_t zb_device_init_platform(void)
{
    esp_zb_platform_config_t platform_config = {
        .radio_config = {
            .radio_mode = ZB_RADIO_MODE_NATIVE,
        },
        .host_config = {
            .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE,
        },
    };
    return esp_zb_platform_config(&platform_config);
}

esp_err_t zb_device_start(battery_thresholds_t initial_thresholds, zb_threshold_write_cb_t on_threshold_write)
{
    s_boot_thresholds = initial_thresholds;
    s_on_threshold_write = on_threshold_write;
    s_startup_waiter = xTaskGetCurrentTaskHandle();

    BaseType_t created = xTaskCreate(esp_zb_task, "zigbee_main", ZB_TASK_STACK_BYTES, NULL, ZB_TASK_PRIORITY, NULL);
    if (created != pdPASS) {
        s_startup_waiter = NULL;
        return ESP_ERR_NO_MEM;
    }

    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    return ESP_OK;
}

battery_thresholds_t zb_device_get_thresholds(void)
{
    esp_zb_lock_acquire(portMAX_DELAY);
    uint8_t raw_critical = read_zcl_attribute_uint8_locked(
        ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_MIN_THRESHOLD_ID);
    uint8_t raw_low = read_zcl_attribute_uint8_locked(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
                                                      ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_THRESHOLD1_ID);
    esp_zb_lock_release();

    if (!battery_threshold_is_valid(raw_critical)) {
        ESP_LOGW(TAG, "Min Threshold %u out of range, using default", raw_critical);
    }
    if (!battery_threshold_is_valid(raw_low)) {
        ESP_LOGW(TAG, "Threshold1 %u out of range, using default", raw_low);
    }
    if (battery_threshold_is_valid(raw_critical) && battery_threshold_is_valid(raw_low) && raw_low < raw_critical) {
        ESP_LOGW(TAG, "Threshold1 %u below Min Threshold %u, treating as equal", raw_low, raw_critical);
    }

    return battery_thresholds_sanitize(raw_critical, raw_low);
}

void zb_device_publish_reading(const battery_reading_t *reading, bool alarm_changed)
{
    if (!reading) {
        return;
    }

    uint8_t volt_100mv = reading->zcl_voltage_100mv;
    uint8_t pct_half = reading->zcl_percent_half;
    float volt_v = reading->voltage_v;
    uint32_t alarm_bitmap = (uint32_t)reading->alarm;

    esp_zb_lock_acquire(portMAX_DELAY);

    set_zcl_attribute_locked(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG, ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_ID,
                             &volt_100mv);
    set_zcl_attribute_locked(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
                             ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID, &pct_half);
    set_zcl_attribute_locked(ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID,
                             &volt_v);

    if (alarm_changed) {
        set_zcl_attribute_locked(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
                                 ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_ALARM_STATE_ID, &alarm_bitmap);

        if (s_connected) {
            esp_err_t ret = send_bound_report_locked(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
                                                     ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_ALARM_STATE_ID);
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "Queued immediate alarm state report (%s)", battery_alarm_to_string(reading->alarm));
            } else {
                ESP_LOGW(TAG, "Failed queuing alarm state report: %s", esp_err_to_name(ret));
            }
        }
    }

    esp_zb_lock_release();
}
