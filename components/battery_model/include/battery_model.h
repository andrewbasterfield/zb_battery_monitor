/**
 * @file battery_model.h
 * @brief Pure 12V lead-acid battery domain logic (thresholds, hysteresis, SoC, ZCL scaling).
 *
 * Free of ESP-IDF and Zigbee SDK headers so it can be compiled and unit-tested on the host.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Minimum configurable alarm threshold in 100 mV units (10.0 V). */
#define BATTERY_THRESHOLD_MIN_100MV 100

/** Maximum configurable alarm threshold in 100 mV units (15.0 V). */
#define BATTERY_THRESHOLD_MAX_100MV 150

/** Default critical-low alarm threshold in 100 mV units (11.8 V). */
#define BATTERY_DEFAULT_CRITICAL_100MV 118

/** Default low-voltage alarm threshold in 100 mV units (12.2 V). */
#define BATTERY_DEFAULT_LOW_100MV 122

/** Hysteresis required above a threshold before an active alarm clears (100 mV = 0.1 V). */
#define BATTERY_ALARM_HYSTERESIS_100MV 1
#define BATTERY_ALARM_HYSTERESIS_V 0.1f

/** Resting 12V AGM/lead-acid voltage floor (0% SoC). Fixed independently of alarm thresholds. */
#define BATTERY_EMPTY_VOLTAGE_V 11.8f

/** Resting 12V AGM/lead-acid voltage ceiling (100% SoC). */
#define BATTERY_FULL_VOLTAGE_V 12.8f

/** Voltages at or above this indicate an active alternator or external charger. */
#define BATTERY_CHARGING_VOLTAGE_V 13.2f

/** Maximum valid uint8 ZCL BatteryVoltage value (0xFF is ZCL "invalid/unknown"). */
#define BATTERY_ZCL_VOLTAGE_MAX_100MV 254

/** Minimum reported ZCL BatteryPercentageRemaining value (0.5% units; Z2M ignores 0). */
#define BATTERY_ZCL_PERCENT_MIN_HALF 1

/** Maximum ZCL BatteryPercentageRemaining value (200 * 0.5% = 100.0%). */
#define BATTERY_ZCL_PERCENT_MAX_HALF 200

/**
 * @brief Battery alarm state.
 *
 * Values match the single-bit encoding used on ZCL Power Configuration
 * BatteryAlarmState (bit 0 = below MinThreshold, bit 1 = below Threshold1).
 */
typedef enum {
    BATTERY_ALARM_OK = 0,
    BATTERY_ALARM_CRITICAL = 1,
    BATTERY_ALARM_LOW = 2,
} battery_alarm_t;

/** @brief Pair of alarm thresholds in 100 mV units (e.g. 118 = 11.8 V). */
typedef struct {
    uint8_t critical_100mv;
    uint8_t low_100mv;
} battery_thresholds_t;

/** @brief Evaluated domain result for a single voltage measurement. */
typedef struct {
    float voltage_v;           /**< Clamped finite voltage in volts (>= 0.0 V). */
    uint8_t zcl_voltage_100mv; /**< Rounded 100 mV units for ZCL BatteryVoltage, [0, 254]. */
    uint8_t zcl_percent_half;  /**< Rounded 0.5% units for ZCL BatteryPercentageRemaining, [1, 200]. */
    battery_alarm_t alarm;     /**< Alarm state after applying thresholds and hysteresis. */
    bool is_charging;          /**< True if voltage_v >= BATTERY_CHARGING_VOLTAGE_V. */
} battery_reading_t;

/** @brief Returns true if @p val_100mv is within [BATTERY_THRESHOLD_MIN_100MV, BATTERY_THRESHOLD_MAX_100MV]. */
bool battery_threshold_is_valid(uint8_t val_100mv);

/** @brief Returns the default threshold pair (11.8 V critical, 12.2 V low). */
battery_thresholds_t battery_thresholds_defaults(void);

/**
 * @brief Normalizes raw threshold bytes into a valid ordered pair.
 *
 * Out-of-range values fall back to their respective defaults. If @p raw_low_100mv
 * is below the resulting critical threshold, it is raised to match critical_100mv
 * (collapsing the LOW band rather than rejecting sequential multi-attribute writes).
 */
battery_thresholds_t battery_thresholds_sanitize(uint8_t raw_critical_100mv, uint8_t raw_low_100mv);

/**
 * @brief Evaluates a raw battery voltage measurement into ZCL-ready encodings and alarm state.
 *
 * Thresholds are sanitized defensively before evaluation. Non-finite or negative
 * voltages clamp to 0.0 V.
 */
battery_reading_t battery_evaluate(float voltage_v, battery_thresholds_t thresholds, battery_alarm_t prev_alarm);

/** @brief Human-readable name for logging ("OK", "LOW", "CRITICAL", or "UNKNOWN"). */
const char *battery_alarm_to_string(battery_alarm_t alarm);

#ifdef __cplusplus
}
#endif
