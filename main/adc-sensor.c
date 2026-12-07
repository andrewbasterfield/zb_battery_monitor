/**
 * @file adc-sensor.c
 * @brief Battery voltage via a resistor divider on ADC1, or a simulated sawtooth.
 *
 * Read-only after init; called from the measurement task only.
 */
#include "adc-sensor.h"

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "sdkconfig.h"

#define TAG "ADC_SENSOR"

#if CONFIG_VOLTMETER_SIMULATED_VOLTAGE

static float simulated_voltage = 14.0f;

void adc_sensor_init(void)
{
    ESP_LOGI(TAG, "Simulated voltage mode enabled; skipping ADC hardware init");
}

float adc_sensor_read_voltage(void)
{
    simulated_voltage -= 0.1f;
    if (simulated_voltage < 11.5f) {
        simulated_voltage = 15.0f;
    }
    ESP_LOGI(TAG, "Using simulated voltage: %.2f V", simulated_voltage);
    return simulated_voltage;
}

#else // !CONFIG_VOLTMETER_SIMULATED_VOLTAGE

#define VOLTAGE_DIVIDER_CHANNEL ((adc_channel_t)CONFIG_VOLTMETER_ADC_CHANNEL)
#define SAMPLE_COUNT CONFIG_VOLTMETER_ADC_SAMPLE_COUNT
#define VOLTAGE_DIVIDER_RATIO ((float)CONFIG_VOLTMETER_DIVIDER_RATIO_MILLI / 1000.0f)
#define ADC_VREF 3300 // mV full scale; only used when calibration is unavailable

static adc_oneshot_unit_handle_t adc1_handle;
static adc_cali_handle_t adc1_cali_handle = NULL;
static bool do_calibration = false; // True if an eFuse calibration scheme was created

/**
 * @brief Creates an ADC calibration scheme from factory eFuse data.
 *
 * Tries curve fitting, then line fitting, whichever the chip supports.
 * Without one, readings fall back to a linear raw-to-mV estimate.
 *
 * @return true if a scheme was created and *out_handle is valid.
 */
static bool adc_calibration_init(adc_unit_t unit, adc_channel_t channel, adc_atten_t atten,
                                 adc_cali_handle_t *out_handle)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "calibration scheme version is %s", "Curve Fitting");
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
        ESP_LOGI(TAG, "calibration scheme version is %s", "Line Fitting");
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
        ESP_LOGI(TAG, "Calibration Success");
    } else if (ret == ESP_ERR_NOT_SUPPORTED || !calibrated) {
        ESP_LOGW(TAG, "eFuse not burnt, skip software calibration");
    } else {
        ESP_LOGE(TAG, "Invalid arg or no memory");
    }

    return calibrated;
}

void adc_sensor_init(void)
{
    adc_oneshot_unit_init_cfg_t init_config1 = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12, // Widest input range; the divider keeps the pin below 3V
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, VOLTAGE_DIVIDER_CHANNEL, &config));

    do_calibration = adc_calibration_init(ADC_UNIT_1, VOLTAGE_DIVIDER_CHANNEL, ADC_ATTEN_DB_12, &adc1_cali_handle);
    ESP_LOGI(TAG, "ADC1 channel %d ready (samples=%d, divider_ratio=%.3f)", CONFIG_VOLTMETER_ADC_CHANNEL, SAMPLE_COUNT,
             VOLTAGE_DIVIDER_RATIO);
}

float adc_sensor_read_voltage(void)
{
    uint32_t adc_reading = 0;
    int adc_raw;

    for (int i = 0; i < SAMPLE_COUNT; i++) {
        ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, VOLTAGE_DIVIDER_CHANNEL, &adc_raw));
        adc_reading += adc_raw;
    }
    adc_reading /= SAMPLE_COUNT;

    int voltage_mv = 0;
    if (do_calibration) {
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc1_cali_handle, adc_reading, &voltage_mv));
    } else {
        voltage_mv = (adc_reading * ADC_VREF) / 4095; // 12-bit, uncalibrated estimate
    }

    float battery_voltage = (voltage_mv * VOLTAGE_DIVIDER_RATIO) / 1000.0f;

    return battery_voltage;
}

#endif // CONFIG_VOLTMETER_SIMULATED_VOLTAGE
