/**
 * @file settings_store.c
 * @brief NVS flash persistence for configurable battery alarm thresholds.
 */
#include "settings_store.h"

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#define TAG "SETTINGS_STORE"

#define NVS_NAMESPACE "storage"
#define KEY_CRITICAL "min_thresh"
#define KEY_LOW "thresh1"

esp_err_t settings_store_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition full or new version found; erasing...");
        esp_err_t erase_err = nvs_flash_erase();
        if (erase_err != ESP_OK) {
            return erase_err;
        }
        ret = nvs_flash_init();
    }
    return ret;
}

static void load_validated_key(nvs_handle_t handle, const char *key, uint8_t *inout_val)
{
    uint8_t stored = 0;
    esp_err_t err = nvs_get_u8(handle, key, &stored);
    if (err == ESP_OK) {
        if (battery_threshold_is_valid(stored)) {
            *inout_val = stored;
            ESP_LOGI(TAG, "Loaded '%s' from NVS: %u (%.1f V)", key, stored, stored / 10.0f);
        } else {
            ESP_LOGW(TAG, "Ignoring out-of-range '%s' in NVS: %u", key, stored);
        }
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "Failed reading '%s' from NVS: %s", key, esp_err_to_name(err));
    }
}

battery_thresholds_t settings_store_load_thresholds(void)
{
    battery_thresholds_t out = battery_thresholds_defaults();
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "No saved thresholds in NVS; using defaults (%.1f V / %.1f V)", out.critical_100mv / 10.0f,
                 out.low_100mv / 10.0f);
        return out;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed opening NVS namespace '%s': %s; using defaults", NVS_NAMESPACE, esp_err_to_name(err));
        return out;
    }

    load_validated_key(handle, KEY_CRITICAL, &out.critical_100mv);
    load_validated_key(handle, KEY_LOW, &out.low_100mv);
    nvs_close(handle);
    return out;
}

static esp_err_t save_threshold_key(const char *key, uint8_t val_100mv)
{
    if (!battery_threshold_is_valid(val_100mv)) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed opening NVS for write: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_u8(handle, key, val_100mv);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Saved '%s' = %u (%.1f V) to NVS", key, val_100mv, val_100mv / 10.0f);
    } else {
        ESP_LOGE(TAG, "Failed saving '%s' to NVS: %s", key, esp_err_to_name(err));
    }
    return err;
}

esp_err_t settings_store_save_critical_threshold(uint8_t critical_100mv)
{
    return save_threshold_key(KEY_CRITICAL, critical_100mv);
}

esp_err_t settings_store_save_low_threshold(uint8_t low_100mv)
{
    return save_threshold_key(KEY_LOW, low_100mv);
}
