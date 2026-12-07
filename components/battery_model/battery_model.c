/**
 * @file battery_model.c
 * @brief Pure 12V lead-acid battery domain logic implementation.
 */
#include "battery_model.h"

#include <math.h>

bool battery_threshold_is_valid(uint8_t val_100mv)
{
    return val_100mv >= BATTERY_THRESHOLD_MIN_100MV && val_100mv <= BATTERY_THRESHOLD_MAX_100MV;
}

battery_thresholds_t battery_thresholds_defaults(void)
{
    battery_thresholds_t defaults = {
        .critical_100mv = BATTERY_DEFAULT_CRITICAL_100MV,
        .low_100mv = BATTERY_DEFAULT_LOW_100MV,
    };
    return defaults;
}

battery_thresholds_t battery_thresholds_sanitize(uint8_t raw_critical_100mv, uint8_t raw_low_100mv)
{
    battery_thresholds_t out = {
        .critical_100mv = battery_threshold_is_valid(raw_critical_100mv) ? raw_critical_100mv
                                                                         : BATTERY_DEFAULT_CRITICAL_100MV,
        .low_100mv = battery_threshold_is_valid(raw_low_100mv) ? raw_low_100mv : BATTERY_DEFAULT_LOW_100MV,
    };

    if (out.low_100mv < out.critical_100mv) {
        out.low_100mv = out.critical_100mv;
    }

    return out;
}

static uint8_t encode_zcl_voltage_100mv(float clamped_v)
{
    long scaled = lroundf(clamped_v * 10.0f);
    if (scaled <= 0) {
        return 0;
    }
    if (scaled >= BATTERY_ZCL_VOLTAGE_MAX_100MV) {
        return BATTERY_ZCL_VOLTAGE_MAX_100MV;
    }
    return (uint8_t)scaled;
}

static uint8_t encode_zcl_percent_half(float clamped_v)
{
    if (clamped_v <= BATTERY_EMPTY_VOLTAGE_V) {
        return BATTERY_ZCL_PERCENT_MIN_HALF;
    }
    if (clamped_v >= BATTERY_FULL_VOLTAGE_V) {
        return BATTERY_ZCL_PERCENT_MAX_HALF;
    }

    float ratio = (clamped_v - BATTERY_EMPTY_VOLTAGE_V) / (BATTERY_FULL_VOLTAGE_V - BATTERY_EMPTY_VOLTAGE_V);
    long half_pct = lroundf(ratio * (float)BATTERY_ZCL_PERCENT_MAX_HALF);
    if (half_pct < BATTERY_ZCL_PERCENT_MIN_HALF) {
        return BATTERY_ZCL_PERCENT_MIN_HALF;
    }
    if (half_pct > BATTERY_ZCL_PERCENT_MAX_HALF) {
        return BATTERY_ZCL_PERCENT_MAX_HALF;
    }
    return (uint8_t)half_pct;
}

static battery_alarm_t compute_alarm(float clamped_v, battery_thresholds_t clean, battery_alarm_t prev_alarm)
{
    uint16_t critical_exit_100mv = clean.critical_100mv +
                                   ((prev_alarm == BATTERY_ALARM_CRITICAL) ? BATTERY_ALARM_HYSTERESIS_100MV : 0);
    bool was_in_alarm = (prev_alarm == BATTERY_ALARM_CRITICAL || prev_alarm == BATTERY_ALARM_LOW);
    uint16_t low_exit_100mv = clean.low_100mv + (was_in_alarm ? BATTERY_ALARM_HYSTERESIS_100MV : 0);

    float critical_exit_v = (float)critical_exit_100mv / 10.0f;
    float low_exit_v = (float)low_exit_100mv / 10.0f;

    if (clamped_v < critical_exit_v) {
        return BATTERY_ALARM_CRITICAL;
    }
    if (clamped_v < low_exit_v) {
        return BATTERY_ALARM_LOW;
    }
    return BATTERY_ALARM_OK;
}

battery_reading_t battery_evaluate(float voltage_v, battery_thresholds_t thresholds, battery_alarm_t prev_alarm)
{
    float clamped_v = (isfinite(voltage_v) && voltage_v > 0.0f) ? voltage_v : 0.0f;
    battery_thresholds_t clean = battery_thresholds_sanitize(thresholds.critical_100mv, thresholds.low_100mv);

    battery_reading_t reading = {
        .voltage_v = clamped_v,
        .zcl_voltage_100mv = encode_zcl_voltage_100mv(clamped_v),
        .zcl_percent_half = encode_zcl_percent_half(clamped_v),
        .alarm = compute_alarm(clamped_v, clean, prev_alarm),
        .is_charging = (clamped_v >= BATTERY_CHARGING_VOLTAGE_V),
    };
    return reading;
}

const char *battery_alarm_to_string(battery_alarm_t alarm)
{
    switch (alarm) {
    case BATTERY_ALARM_OK:
        return "OK";
    case BATTERY_ALARM_LOW:
        return "LOW";
    case BATTERY_ALARM_CRITICAL:
        return "CRITICAL";
    default:
        return "UNKNOWN";
    }
}
