/**
 * @file adc-sensor.h
 * @brief Battery voltage measurement. Configuration lives in adc-sensor.c.
 */
#pragma once

#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"

/** @brief Sets up ADC1 and calibration. Aborts on failure. Call once before reading. */
void adc_sensor_init(void);

/**
 * @brief Returns battery voltage in volts, averaged over SAMPLE_COUNT samples.
 *
 * Returns the simulated sawtooth instead when USE_SIMULATED_VOLTAGE is 1.
 * Blocks for the duration of the sampling.
 */
float adc_sensor_read_voltage(void);
