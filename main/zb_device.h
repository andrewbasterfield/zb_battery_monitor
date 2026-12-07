/**
 * @file zb_device.h
 * @brief Zigbee stack lifecycle, ZCL endpoint/clusters, attribute publishing, and write callbacks.
 *
 * Encapsulates all esp_zb_* types, the Zigbee FreeRTOS task, and stack lock ownership.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "battery_model.h"
#include "esp_err.h"

/**
 * @brief Callback invoked (on the Zigbee task) after a valid remote threshold write.
 *
 * @param is_critical True if BatteryVoltageMinThreshold changed; false if BatteryVoltageThreshold1 changed.
 * @param new_val_100mv Accepted threshold value in 100 mV units (validated in [100, 150]).
 */
typedef void (*zb_threshold_write_cb_t)(bool is_critical, uint8_t new_val_100mv);

/**
 * @brief Configures the native 802.15.4 Zigbee radio/host platform before starting the stack.
 */
esp_err_t zb_device_init_platform(void);

/**
 * @brief Registers clusters with @p initial_thresholds, starts the Zigbee task, and blocks until ready.
 *
 * @param initial_thresholds Boot threshold values loaded from NVS (or defaults).
 * @param on_threshold_write Optional callback notified when the coordinator writes a threshold attribute.
 */
esp_err_t zb_device_start(battery_thresholds_t initial_thresholds, zb_threshold_write_cb_t on_threshold_write);

/**
 * @brief Thread-safely reads and sanitizes the active threshold pair from ZCL attribute storage.
 */
battery_thresholds_t zb_device_get_thresholds(void);

/**
 * @brief Thread-safely updates ZCL voltage, percentage, and alarm attributes.
 *
 * When @p alarm_changed is true and the device is joined, also queues an immediate
 * BatteryAlarmState report to bound destinations.
 */
void zb_device_publish_reading(const battery_reading_t *reading, bool alarm_changed);
