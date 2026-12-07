/**
 * @file adc_sensor.c
 * @brief Battery voltage via a resistor divider on ADC1, or a simulated sawtooth.
 *
 * Read-only after init; called from the measurement task only.
 */
#include "adc_sensor.h"

#include <stdbool.h>
#include <stdint.h>

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "sdkconfig.h"

#define TAG "ADC_SENSOR"

#if CONFIG_VOLTMETER_SIMULATED_VOLTAGE

static float s_simulated_voltage = 14.0f;

esp_err_t adc_sensor_init(void)
{
    ESP_LOGI(TAG, "Simulated voltage mode enabled; skipping ADC hardware init");
    return ESP_OK;
}

esp_err_t adc_sensor_read_voltage(float *out_voltage_v)
{
    if (!out_voltage_v) {
        return ESP_ERR_INVALID_ARG;
    }

    s_simulated_voltage -= 0.1f;
    if (s_simulated_voltage < 11.5f) {
        s_simulated_voltage = 15.0f;
    }
    ESP_LOGI(TAG, "Using simulated voltage: %.2f V", s_simulated_voltage);
    *out_voltage_v = s_simulated_voltage;
    return ESP_OK;
}

#else // !CONFIG_VOLTMETER_SIMULATED_VOLTAGE

#define VOLTAGE_DIVIDER_CHANNEL ((adc_channel_t)CONFIG_VOLTMETER_ADC_CHANNEL)
#define SAMPLE_COUNT CONFIG_VOLTMETER_ADC_SAMPLE_COUNT
#define VOLTAGE_DIVIDER_RATIO ((float)CONFIG_VOLTMETER_DIVIDER_RATIO_MILLI / 1000.0f)

// Nominal 12-bit 12 dB full-scale fallback (mV); only used if factory eFuse calibration is missing.
#define ADC_UNCALIBRATED_FS_MV 3100

static adc_oneshot_unit_handle_t s_adc1_handle = NULL;
static adc_cali_handle_t s_adc1_cali_handle = NULL;
static bool s_calibrated = false;

/**
 * @brief Creates an ADC calibration scheme from factory eFuse data.
 *
 * Tries curve fitting, then line fitting, whichever the chip supports.
 * Without one, readings fall back to a linear raw-to-mV estimate.
 */
static bool adc_calibration_init(adc_unit_t unit, adc_channel_t channel, adc_atten_t atten,
                                 adc_cali_handle_t *out_handle)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "Calibration scheme: Curve Fitting");
        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = unit,
            .chan = channel,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_cali_create_scheme_curve_fitting(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "Calibration scheme: Line Fitting");
        adc_cali_line_fitting_config_t cali_config = {
            .unit_id = unit,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_cali_create_scheme_line_fitting(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

    *out_handle = handle;
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "ADC eFuse calibration succeeded");
    } else if (ret == ESP_ERR_NOT_SUPPORTED || !calibrated) {
        ESP_LOGW(TAG, "eFuse calibration unavailable; falling back to linear estimate");
    } else {
        ESP_LOGE(TAG, "ADC calibration error: %s", esp_err_to_name(ret));
    }

    return calibrated;
}

esp_err_t adc_sensor_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    esp_err_t err = adc_oneshot_new_unit(&unit_cfg, &s_adc1_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADC1 unit init failed: %s", esp_err_to_name(err));
        return err;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12, // Widest input range; divider keeps the pin below 3 V
    };
    err = adc_oneshot_config_channel(s_adc1_handle, VOLTAGE_DIVIDER_CHANNEL, &chan_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADC1 channel %d config failed: %s", CONFIG_VOLTMETER_ADC_CHANNEL, esp_err_to_name(err));
        adc_oneshot_del_unit(s_adc1_handle);
        s_adc1_handle = NULL;
        return err;
    }

    s_calibrated = adc_calibration_init(ADC_UNIT_1, VOLTAGE_DIVIDER_CHANNEL, ADC_ATTEN_DB_12, &s_adc1_cali_handle);
    ESP_LOGI(TAG, "ADC1 channel %d ready (samples=%d, divider_ratio=%.3f)", CONFIG_VOLTMETER_ADC_CHANNEL, SAMPLE_COUNT,
             VOLTAGE_DIVIDER_RATIO);
    return ESP_OK;
}

esp_err_t adc_sensor_read_voltage(float *out_voltage_v)
{
    if (!out_voltage_v) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_adc1_handle) {
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t raw_sum = 0;
    for (int i = 0; i < SAMPLE_COUNT; i++) {
        int adc_raw = 0;
        esp_err_t err = adc_oneshot_read(s_adc1_handle, VOLTAGE_DIVIDER_CHANNEL, &adc_raw);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "ADC oneshot read failed on sample %d: %s", i, esp_err_to_name(err));
            return err;
        }
        raw_sum += (uint32_t)adc_raw;
    }
    int raw_avg = (int)(raw_sum / SAMPLE_COUNT);

    int pin_mv = 0;
    if (s_calibrated) {
        esp_err_t err = adc_cali_raw_to_voltage(s_adc1_cali_handle, raw_avg, &pin_mv);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "ADC raw-to-voltage conversion failed: %s", esp_err_to_name(err));
            return err;
        }
    } else {
        pin_mv = (raw_avg * ADC_UNCALIBRATED_FS_MV) / 4095;
    }

    *out_voltage_v = ((float)pin_mv * VOLTAGE_DIVIDER_RATIO) / 1000.0f;
    return ESP_OK;
}

#endif // CONFIG_VOLTMETER_SIMULATED_VOLTAGE
