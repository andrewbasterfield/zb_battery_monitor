/**
 * @file zigbee-protocol.h
 * @brief Device configuration and the Zigbee glue in zigbee-protocol.c.
 *
 * Voltages are in volts unless the name ends in _100MV, which matches the ZCL
 * Power Configuration encoding (uint8, 118 = 11.8V).
 */
#pragma once

#include "esp_zigbee_core.h"
#include "zcl/esp_zigbee_zcl_power_config.h"
#include "zcl/esp_zigbee_zcl_analog_input.h"
#include "zcl/esp_zigbee_zcl_common.h"

// Basic cluster strings are ZCL character strings: first byte is the length.
#define MANUFACTURER_NAME "\x09""ESPRESSIF"
#define MODEL_IDENTIFIER "\x07" CONFIG_IDF_TARGET   // "esp32h2"; the Z2M converter matches on this

#define MEASUREMENT_INTERVAL_MS 7500

// --- Zigbee network ---
#define INSTALLCODE_POLICY_ENABLE false
#define ED_AGING_TIMEOUT ESP_ZB_ED_AGING_TIMEOUT_64MIN  // Parent drops us after this long without contact
#define ED_KEEP_ALIVE 3000                              // ms between keep-alives to the parent
#define HA_ESP_VOLTAGE_SENSOR_ENDPOINT 1
#define ESP_ZB_PRIMARY_CHANNEL_MASK ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK

// --- Voltage model (12V lead-acid, resting voltage) ---
#define CRITICAL_LOW_VOLTAGE_THRESHOLD 11.8f    // Default critical alarm point
#define LOW_VOLTAGE_THRESHOLD 12.2f             // Default low alarm point
#define FULLY_CHARGED_VOLTAGE_THRESHOLD 12.8f   // 100%. Anything above is probably charging
#define EMPTY_VOLTAGE_THRESHOLD 11.8f           // 0%. Fixed; moving the alarm thresholds does not rescale it
#define ALARM_HYSTERESIS_V 0.1f                 // An alarm clears only once voltage is this far above its threshold

// --- Configurable thresholds, 100mV units ---
// Written by the coordinator, persisted to NVS. The range is enforced on Zigbee
// write, on NVS load and on every read in the measurement loop.
#define THRESHOLD_MIN_100MV 100                 // 10.0V
#define THRESHOLD_MAX_100MV 150                 // 15.0V
#define DEFAULT_CRITICAL_100MV 118              // Integer copies of the float defaults above,
#define DEFAULT_LOW_100MV 122                   // so no float-to-uint8 truncation. Keep in sync
#define THRESHOLD_IN_RANGE(v) ((v) >= THRESHOLD_MIN_100MV && (v) <= THRESHOLD_MAX_100MV)

/** True once network steering has succeeded; false after leaving. Gates manual reports. */
extern bool zigbee_connected;

/**
 * @brief Registers a pre-write range check on the two threshold attributes.
 *
 * Call after esp_zb_device_register(). Out-of-range writes are refused with an
 * error status and never reach attribute storage or NVS. Ordering between the
 * two thresholds is deliberately not checked here; see the measurement loop.
 * Failure to register is logged, not fatal.
 */
void register_threshold_validation(void);

/**
 * @brief Sets up attribute reporting from the device side.
 *
 * Sends Configure Reporting to our own short address, which installs the
 * reporting entries locally. Reports go to whatever is bound (the coordinator).
 * Z2M may overwrite these when it configures the device; that is fine.
 *
 * - BatteryPercentageRemaining: 5-60 s, change >= 1%
 * - BatteryAlarmState: 1-300 s, any change
 * - Analog Input PresentValue: 5-60 s, change >= 0.1V
 *
 * BatteryVoltage is absent: the SDK does not mark it reportable.
 */
void configure_reporting(void);

/**
 * @brief Core action callback; register with esp_zb_core_action_handler_register().
 *
 * Persists threshold writes to NVS and logs responses. Runs in the Zigbee
 * stack context.
 */
esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message);

/**
 * @brief Sends the current value of a local attribute to the coordinator now.
 *
 * Does not change the attribute; set it first with esp_zb_zcl_set_attribute_val().
 * Use for events that should not wait for the reporting interval.
 *
 * @return Result of queuing the report, not of delivery.
 */
esp_err_t esp_zb_zcl_manual_report(uint16_t cluster_id, uint16_t attr_id);
