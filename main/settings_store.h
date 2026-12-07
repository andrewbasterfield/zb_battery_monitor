/**
 * @file settings_store.h
 * @brief NVS initialization and persistence for configurable battery alarm thresholds.
 *
 * Uses NVS namespace "storage" with keys "min_thresh" (critical) and "thresh1" (low),
 * both stored as uint8 in 100 mV units.
 */
#pragma once

#include <stdint.h>

#include "battery_model.h"
#include "esp_err.h"

/**
 * @brief Initializes NVS flash, erasing and retrying if full or version-mismatched.
 */
esp_err_t settings_store_init(void);

/**
 * @brief Loads persisted thresholds from NVS, falling back to defaults for missing or invalid entries.
 */
battery_thresholds_t settings_store_load_thresholds(void);

/**
 * @brief Persists the critical-low threshold (100 mV units) to NVS key "min_thresh".
 */
esp_err_t settings_store_save_critical_threshold(uint8_t critical_100mv);

/**
 * @brief Persists the low-voltage threshold (100 mV units) to NVS key "thresh1".
 */
esp_err_t settings_store_save_low_threshold(uint8_t low_100mv);
