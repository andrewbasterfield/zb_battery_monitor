/**
 * @file zigbee-protocol.c
 * @brief Zigbee network lifecycle, binding, reporting and attribute persistence.
 *
 * Everything here runs in the Zigbee stack context (under esp_zb_stack_main_loop()
 * with the stack lock held), except esp_zb_zcl_manual_report() whose callers must
 * hold esp_zb_lock.
 */

// Works around a circular include in the esp-zigbee-lib headers.
// Must precede the SDK includes.
typedef struct esp_zb_zcl_command_send_status_s esp_zb_zcl_command_send_status_message_t;
typedef void (*esp_zb_zcl_command_send_status_callback_t)(esp_zb_zcl_command_send_status_message_t message);

#include "esp_zigbee_core.h"
#include "zcl/esp_zigbee_zcl_common.h"
#include "esp_check.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "battery_model.h"
#include "zigbee-protocol.h"
#include "led-status.h"
#include "zcl/esp_zigbee_zcl_command.h"  // Last; see the workaround above

bool zigbee_connected = false;

#define TAG "ZB_BATTERY_MONITOR_ZIGBEE"
#define COORDINATOR_ADDR 0x0000

/**
 * @brief Pre-write check for the Power Configuration cluster.
 *
 * Range check only. Ordering between the two thresholds is handled where they
 * are used, so raising both does not depend on which one is written first.
 *
 * @return ESP_OK to accept; anything else refuses the write.
 */
static signed int power_config_check_value(uint16_t attr_id, uint8_t endpoint, uint8_t *value)
{
    if (attr_id == ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_MIN_THRESHOLD_ID ||
        attr_id == ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_THRESHOLD1_ID) {
        if (!value || !battery_threshold_is_valid(*value)) {
            ESP_LOGW(TAG, "Rejected write to attribute 0x%04x: %d outside %d-%d",
                     attr_id, value ? *value : -1, BATTERY_THRESHOLD_MIN_100MV, BATTERY_THRESHOLD_MAX_100MV);
            return ESP_ERR_INVALID_ARG;
        }
    }
    return ESP_OK;
}

// No-op. The SDK rejects a NULL write_attr_cb with ESP_ERR_INVALID_ARG (seen in
// esp-zigbee-lib 1.6.8 disassembly). Persistence happens in zb_attribute_handler.
static void power_config_write_attr(uint8_t endpoint, uint16_t attr_id, uint8_t *new_value, uint16_t manuf_code)
{
}

void register_threshold_validation(void)
{
    esp_zb_zcl_custom_cluster_handlers_t handlers = {
        .cluster_id = ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .check_value_cb = power_config_check_value,
        .write_attr_cb = power_config_write_attr,
    };
    // Not fatal: the NVS load and measurement loop range-check thresholds as well.
    esp_err_t err = esp_zb_zcl_custom_cluster_handlers_update(handlers);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Threshold write validation not registered: %s", esp_err_to_name(err));
    }
}

static void retry_steering_cb(uint8_t param)
{
    ESP_LOGI(TAG, "Retrying network steering...");
    esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
}

// Owns and frees the request allocated in bind_cluster_to_coordinator().
static void bind_callback(esp_zb_zdp_status_t zdo_status, void *user_ctx) {
    esp_zb_zdo_bind_req_param_t *bind_req = (esp_zb_zdo_bind_req_param_t *)user_ctx;

    if (zdo_status == ESP_ZB_ZDP_STATUS_SUCCESS) {
        ESP_LOGI(TAG, "Successful bind from address(0x%x) on endpoint(%d)", bind_req->req_dst_addr, bind_req->dst_endp);
    }
    free(bind_req);
}

/**
 * @brief Binds one of our server clusters to the coordinator so reports have a destination.
 *
 * Z2M also binds during its interview; doing it here covers coordinators that do not.
 */
static void bind_cluster_to_coordinator(uint16_t cluster_id) {
    esp_zb_zdo_bind_req_param_t *bind_req = calloc(1, sizeof(esp_zb_zdo_bind_req_param_t));
    if (!bind_req) {
        ESP_LOGE(TAG, "Out of memory binding cluster 0x%04x", cluster_id);
        return;
    }
    bind_req->req_dst_addr = esp_zb_get_short_address();
    bind_req->src_endp = HA_ESP_VOLTAGE_SENSOR_ENDPOINT;
    bind_req->dst_endp = HA_ESP_VOLTAGE_SENSOR_ENDPOINT;
    bind_req->cluster_id = cluster_id;
    bind_req->dst_addr_mode = ESP_ZB_ZDO_BIND_DST_ADDR_MODE_64_BIT_EXTENDED;

    // The coordinator's IEEE may not be in the address table straight after joining.
    // Skip rather than abort; the coordinator sets up its own binding during interview.
    esp_err_t err = esp_zb_ieee_address_by_short(COORDINATOR_ADDR, bind_req->dst_address_u.addr_long);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Coordinator IEEE unknown (%s), skipping bind for cluster 0x%04x",
                 esp_err_to_name(err), cluster_id);
        free(bind_req);
        return;
    }
    esp_zb_get_long_address(bind_req->src_address);
    esp_zb_zdo_device_bind_req(bind_req, bind_callback, bind_req);
}

static void configure_binding(void) {
    bind_cluster_to_coordinator(ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG);
    bind_cluster_to_coordinator(ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT);
}

// Intervals and thresholds are documented in zigbee-protocol.h.
void configure_reporting(void) {
    // Destination is our own address: this installs local reporting config.
    // reportable_change must outlive the request, hence static.
    esp_zb_zcl_config_report_cmd_t report_cmd = {
        .zcl_basic_cmd.dst_addr_u.addr_short = esp_zb_get_short_address(),
        .zcl_basic_cmd.dst_endpoint = HA_ESP_VOLTAGE_SENSOR_ENDPOINT,
        .zcl_basic_cmd.src_endpoint = HA_ESP_VOLTAGE_SENSOR_ENDPOINT,
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .clusterID = ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG,
    };

    static uint8_t reportable_change_percentage = 2; // 1%; attribute is in 0.5% units
    static uint32_t reportable_change_alarm = 1;     // Ignored for bitmaps; any change reports

    esp_zb_zcl_config_report_record_t records[] = {
        {
            .direction = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
            .attributeID = ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_PERCENTAGE_REMAINING_ID,
            .attrType = ESP_ZB_ZCL_ATTR_TYPE_U8,
            .min_interval = 60,
            .max_interval = 600,
            .reportable_change = &reportable_change_percentage,
        },
        {
            .direction = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
            .attributeID = ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_ALARM_STATE_ID,
            .attrType = ESP_ZB_ZCL_ATTR_TYPE_32BITMAP,
            .min_interval = 5,
            .max_interval = 900,
            .reportable_change = &reportable_change_alarm,
        },
    };

    report_cmd.record_number = sizeof(records) / sizeof(esp_zb_zcl_config_report_record_t);
    report_cmd.record_field = records;
    esp_zb_zcl_config_report_cmd_req(&report_cmd);

    esp_zb_zcl_config_report_cmd_t report_cmd_analog = {
        .zcl_basic_cmd.dst_addr_u.addr_short = esp_zb_get_short_address(),
        .zcl_basic_cmd.dst_endpoint = HA_ESP_VOLTAGE_SENSOR_ENDPOINT,
        .zcl_basic_cmd.src_endpoint = HA_ESP_VOLTAGE_SENSOR_ENDPOINT,
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .clusterID = ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
    };

    static float reportable_change_analog = 0.1f;     // Volts

    esp_zb_zcl_config_report_record_t records_analog[] = {
        {
            .direction = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
            .attributeID = ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID,
            .attrType = ESP_ZB_ZCL_ATTR_TYPE_SINGLE,
            .min_interval = 60,
            .max_interval = 600,
            .reportable_change = &reportable_change_analog,
        },
    };

    report_cmd_analog.record_number = sizeof(records_analog) / sizeof(esp_zb_zcl_config_report_record_t);
    report_cmd_analog.record_field = records_analog;
    esp_zb_zcl_config_report_cmd_req(&report_cmd_analog);

    ESP_LOGI(TAG, "Configured reporting for Power Config and Analog Input");
}

esp_err_t esp_zb_zcl_manual_report(uint16_t cluster_id, uint16_t attr_id)
{
    esp_zb_zcl_report_attr_cmd_t report_attr_cmd = {
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .zcl_basic_cmd.dst_addr_u.addr_short = COORDINATOR_ADDR,
        .zcl_basic_cmd.dst_endpoint = HA_ESP_VOLTAGE_SENSOR_ENDPOINT,
        .zcl_basic_cmd.src_endpoint = HA_ESP_VOLTAGE_SENSOR_ENDPOINT,
        .clusterID = cluster_id,
        .attributeID = attr_id,
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI, // Server (us) to client (coordinator)
    };

    return esp_zb_zcl_report_attr_cmd_req(&report_attr_cmd);
}

/**
 * @brief Zigbee stack signal handler (name required by the SDK).
 *
 * Startup sequence: SKIP_STARTUP -> BDB initialisation -> FIRST_START or REBOOT
 * -> network steering -> STEERING. Steering is retried forever on failure and
 * after a leave.
 */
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
            ESP_LOGI(TAG, "Device started up in %s factory-reset mode",
                     esp_zb_bdb_is_factory_new() ? "" : "non");
            led_status_set_joining(true);
            if (esp_zb_bdb_is_factory_new()) {
                ESP_LOGI(TAG, "Factory new device - starting network steering");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            } else {
                // Steer rather than rely on the stored network: zigbee_connected and
                // the reporting/binding setup only happen on a STEERING success.
                ESP_LOGI(TAG, "Non-factory device - attempting to rejoin network");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            }
            ESP_LOGI(TAG, "PAN ID: 0x%04hx, Channel: %d", esp_zb_get_pan_id(), esp_zb_get_current_channel());
        } else {
            ESP_LOGE(TAG, "Failed to initialize Zigbee stack (status: %s, code: 0x%x)", esp_err_to_name(err_status), err_status);
            ESP_LOGE(TAG, "Stack initialization error - device may need reset");
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Successfully joined network");
            zigbee_connected = true;
            led_status_set_joining(false);
            led_status_pulse(LED_PULSE_OK);
            // Device-side reporting so reports flow even if the coordinator never
            // configures them. Z2M overwrites these with its own settings.
            configure_reporting();
            configure_binding();
            esp_zb_ieee_addr_t extended_pan_id;
            esp_zb_get_extended_pan_id(extended_pan_id);
            ESP_LOGI(TAG, "Joined network (Extended PAN ID: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x, PAN ID: 0x%04hx, Channel:%d)",
                     extended_pan_id[7], extended_pan_id[6], extended_pan_id[5], extended_pan_id[4],
                     extended_pan_id[3], extended_pan_id[2], extended_pan_id[1], extended_pan_id[0],
                     esp_zb_get_pan_id(), esp_zb_get_current_channel());
        } else {
            ESP_LOGI(TAG, "Network steering failed (status: %s), retrying in 1 second...", esp_err_to_name(err_status));
            esp_zb_scheduler_alarm(retry_steering_cb, 0, 1000);
        }
        break;
    case ESP_ZB_COMMON_SIGNAL_CAN_SLEEP:
        ESP_LOGD(TAG, "Zigbee can sleep");
        esp_zb_sleep_now();
        break;
    case ESP_ZB_ZDO_SIGNAL_LEAVE:
        ESP_LOGI(TAG, "Leave network, retrying in 3 seconds...");
        zigbee_connected = false;
        led_status_set_joining(true);
        esp_zb_scheduler_alarm(retry_steering_cb, 0, 3000);
        break;
    default:
        ESP_LOGI(TAG, "ZDO signal: %s (0x%x), status: %s, code: 0x%x", esp_zb_zdo_signal_to_string(sig_type), sig_type,
                 esp_err_to_name(err_status), err_status);
        break;
    }
}

/**
 * @brief Persists threshold writes to NVS.
 *
 * Called for each accepted remote write. Threshold values have already passed
 * power_config_check_value(). NVS layout (namespace "storage"):
 * "min_thresh" and "thresh1", both u8 in 100mV units. app_main loads them at boot.
 *
 * An NVS failure is logged but not returned: the attribute still takes the new
 * value and the device uses it until the next reboot.
 */
static esp_err_t zb_attribute_handler(const esp_zb_zcl_set_attr_value_message_t *message)
{
    esp_err_t ret = ESP_OK;
    ESP_RETURN_ON_FALSE(message, ESP_FAIL, TAG, "Empty message");
    ESP_RETURN_ON_FALSE(message->info.status == ESP_ZB_ZCL_STATUS_SUCCESS, ESP_ERR_INVALID_ARG, TAG, "Received message: error status(%d)",
                        message->info.status);

    ESP_LOGI(TAG, "Received ZCL attribute(0x%x) set to cluster(0x%x)",
             message->attribute.id, message->info.cluster);

    if (message->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG) {
        if (message->attribute.id == ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_MIN_THRESHOLD_ID ||
            message->attribute.id == ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_THRESHOLD1_ID) {

            nvs_handle_t my_handle;
            esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
            if (err == ESP_OK) {
                uint8_t val = *(uint8_t*)message->attribute.data.value;
                const char* key = "";
                if (message->attribute.id == ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_MIN_THRESHOLD_ID) key = "min_thresh";
                else if (message->attribute.id == ESP_ZB_ZCL_ATTR_POWER_CONFIG_BATTERY_VOLTAGE_THRESHOLD1_ID) key = "thresh1";

                err = nvs_set_u8(my_handle, key, val);
                if (err == ESP_OK) {
                    err = nvs_commit(my_handle);
                    if (err == ESP_OK) {
                        ESP_LOGI(TAG, "Saved attribute 0x%x value %d to NVS key '%s'", message->attribute.id, val, key);
                    }
                }
                nvs_close(my_handle);
            }
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "Failed to save attribute to NVS: %s", esp_err_to_name(err));
            } else {
                led_status_pulse(LED_PULSE_OK);
            }
        }
    }

    return ret;
}

/**
 * @brief Logs Read Attributes responses. The device sends no reads itself, so
 * this is diagnostic only. The value is printed as a u8 whatever its real type.
 */
static esp_err_t zb_read_attr_resp_handler(const esp_zb_zcl_cmd_read_attr_resp_message_t *message)
{
    ESP_RETURN_ON_FALSE(message, ESP_FAIL, TAG, "Empty message");
    ESP_RETURN_ON_FALSE(message->info.status == ESP_ZB_ZCL_STATUS_SUCCESS, ESP_ERR_INVALID_ARG, TAG, "Received message: error status(%d)",
                        message->info.status);

    ESP_LOGI(TAG, "Read attribute response: cluster(0x%x), attribute(0x%x), type(0x%x), value(%d)",
             message->info.cluster, message->variables->attribute.id, message->variables->attribute.data.type,
             message->variables->attribute.data.value ? *(uint8_t*)message->variables->attribute.data.value : 0);

    return ESP_OK;
}

esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    esp_err_t ret = ESP_OK;
    switch (callback_id) {
    case ESP_ZB_CORE_SET_ATTR_VALUE_CB_ID:
        ret = zb_attribute_handler((esp_zb_zcl_set_attr_value_message_t *)message);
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
        ret = zb_read_attr_resp_handler((esp_zb_zcl_cmd_read_attr_resp_message_t *)message);
        break;
    case ESP_ZB_CORE_CMD_DEFAULT_RESP_CB_ID:
        // Replies to our reports and configure-reporting commands; logged for debugging.
        esp_zb_zcl_cmd_default_resp_message_t *cmd_default_resp_msg = (esp_zb_zcl_cmd_default_resp_message_t *)message;
        ESP_LOGI(TAG,
            "Default Response: cluster_id=0x%04X cmd_id=0x%02X cmd_dir=0x%02X cmd_is_common=0x%02X resp_to_cmd=0x%02X status=0x%02X",
            cmd_default_resp_msg->info.cluster,
            cmd_default_resp_msg->info.command.id,
            cmd_default_resp_msg->info.command.direction,
            cmd_default_resp_msg->info.command.is_common,
            cmd_default_resp_msg->resp_to_cmd,
            cmd_default_resp_msg->status_code
        );

        if (cmd_default_resp_msg->status_code == ESP_ZB_ZCL_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Command succeeded");
        } else {
            ESP_LOGW(TAG, "Command failed with status=0x%02X", cmd_default_resp_msg->status_code);
        }
        break;
    case ESP_ZB_CORE_CMD_REPORT_CONFIG_RESP_CB_ID:
        esp_zb_zcl_cmd_config_report_resp_message_t *cmd_config_report_resp_msg = (esp_zb_zcl_cmd_config_report_resp_message_t *)message;
        esp_zb_zcl_config_report_resp_variable_t *record = cmd_config_report_resp_msg->variables;
        ESP_LOGI(TAG, "Config Report Response: cluster_id=0x%04X, cmd_id=0x%02X, cmd_dir=0x%02X",
                cmd_config_report_resp_msg->info.cluster, cmd_config_report_resp_msg->info.command.id, cmd_config_report_resp_msg->info.command.direction);
        while (record) {
            ESP_LOGI(TAG, "  attribute_id=0x%04X, direction=0x%02X, status=0x%02X",
                        record->attribute_id,
                        record->direction,
                        record->status);
            record = record->next;
        }
        break;
    default:
        ESP_LOGW(TAG, "Receive Unhandled Zigbee action (0x%x) callback", callback_id);
        break;
    }
    return ret;
}
