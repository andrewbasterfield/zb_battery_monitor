/**
 * @file adc-sensor.h
 * @brief Battery voltage measurement. Configuration lives in Kconfig (Automotive Voltmeter menu).
 */
#pragma once

#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"

/** @brief Sets up ADC1 and calibration (no-op when simulated voltage is enabled). */
void adc_sensor_init(void);

/**
 * @brief Returns battery voltage in volts, averaged over CONFIG_VOLTMETER_ADC_SAMPLE_COUNT samples.
 *
 * Returns the simulated sawtooth instead when CONFIG_VOLTMETER_SIMULATED_VOLTAGE is enabled.
 * Blocks for the duration of the sampling.
 */
float adc_sensor_read_voltage(void);
