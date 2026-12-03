#pragma once

#include "esp_zigbee_core.h"
#include "zcl/esp_zigbee_zcl_power_config.h"
#include "zcl/esp_zigbee_zcl_analog_input.h"
#include "zcl/esp_zigbee_zcl_common.h"

#define MANUFACTURER_NAME "\x09""ESPRESSIF"
#define MODEL_IDENTIFIER "\x07" CONFIG_IDF_TARGET

// --- Hardware Configuration ---
#define MEASUREMENT_INTERVAL_MS 7500           // Interval between voltage measurements in milliseconds

// --- Zigbee Configuration ---
#define INSTALLCODE_POLICY_ENABLE false // Set to true to enable install code policy for joining, false to disable
#define ED_AGING_TIMEOUT ESP_ZB_ED_AGING_TIMEOUT_64MIN // Timeout for end device to be considered aged out by parent
#define ED_KEEP_ALIVE 3000              // Keep-alive interval for end device in milliseconds
#define HA_ESP_VOLTAGE_SENSOR_ENDPOINT 1 // Zigbee endpoint for this device
#define ESP_ZB_PRIMARY_CHANNEL_MASK ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK // Scan all channels to find a network

// These thresholds define the different voltage states (in volts).
#define LOW_VOLTAGE_THRESHOLD 12.2f    // Below this, voltage is considered "low"
#define FULLY_CHARGED_VOLTAGE_THRESHOLD 12.8f   // Fully charged at rest. Above this we are likely charging
#define EMPTY_VOLTAGE_THRESHOLD 11.8f  // 0% for the percentage estimate. Fixed, independent of the alarm thresholds
#define ALARM_HYSTERESIS_V 0.1f        // An alarm clears only once voltage rises this far above its threshold

// Accepted range for the configurable thresholds, in 100mV units (10.0V to 15.0V).
// Applied to Zigbee writes, NVS loads and every read in the measurement loop.
#define THRESHOLD_MIN_100MV 100
#define THRESHOLD_MAX_100MV 150
#define DEFAULT_CRITICAL_100MV 118     // CRITICAL_LOW_VOLTAGE_THRESHOLD as an integer, avoids float truncation
#define DEFAULT_LOW_100MV 122          // LOW_VOLTAGE_THRESHOLD as an integer
#define THRESHOLD_IN_RANGE(v) ((v) >= THRESHOLD_MIN_100MV && (v) <= THRESHOLD_MAX_100MV)

/**
 * @brief Registers a pre-write check that rejects out-of-range threshold writes.
 *
 * Call after esp_zb_device_register(). Rejected writes return an error status
 * to the sender and never reach attribute storage or NVS.
 */
void register_threshold_validation(void);
#define CRITICAL_LOW_VOLTAGE_THRESHOLD 11.8f // Below this, voltage is critically low

/**
 * @brief Configures automatic attribute reporting to the coordinator.
 *
 * This function sets up the device to automatically report voltage and battery percentage
 * based on time intervals and value changes.
 */
void configure_reporting(void);

/**
 * @brief Dispatches Zigbee action callbacks to the appropriate handlers.
 *
 * This function acts as a router for different Zigbee core actions, calling
 * the relevant handler based on the callback ID.
 *
 * @param callback_id The ID of the callback being invoked.
 * @param message A pointer to the message data associated with the callback.
 * @return ESP_OK on success, or an error code from the handler.
 */
esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message);

/**
 * @brief Manually sends a ZCL attribute report to the coordinator.
 *
 * This function first updates the local attribute value and then sends a
 * report command to the coordinator (address 0x0000). This is used to proactively
 * send data without waiting for a poll or request.
 *
 * @param cluster_id The cluster ID of the attribute.
 * @param attr_id The attribute ID to report.
 * @param value A pointer to the attribute's value.
 */
esp_err_t esp_zb_zcl_manual_report(uint16_t cluster_id, uint16_t attr_id);

extern bool zigbee_connected;              // Flag to indicate if connected to a Zigbee network
