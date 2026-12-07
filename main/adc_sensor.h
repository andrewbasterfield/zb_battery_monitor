/**
 * @file adc_sensor.h
 * @brief Battery voltage measurement. Configuration lives in Kconfig (Automotive Voltmeter menu).
 */
#pragma once

#include "esp_err.h"

/**
 * @brief Initializes ADC1 channel and eFuse calibration (no-op in simulated mode).
 *
 * @return ESP_OK on success, or an ESP-IDF error code if ADC unit/channel setup fails.
 */
esp_err_t adc_sensor_init(void);

/**
 * @brief Samples battery voltage in volts into @p out_voltage_v.
 *
 * Averages CONFIG_VOLTMETER_ADC_SAMPLE_COUNT readings (or steps the simulated
 * sawtooth when CONFIG_VOLTMETER_SIMULATED_VOLTAGE is enabled).
 * Returns errors rather than aborting so callers can log and skip transient failures.
 */
esp_err_t adc_sensor_read_voltage(float *out_voltage_v);
