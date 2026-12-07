/**
 * @file led_status.h
 * @brief Status LED contract for the onboard WS2812 RGB LED (GPIO8 on ESP32-H2 devkits).
 *
 * Contract (highest priority first):
 *   1. Identify active: fast white blink (150 ms ON / 150 ms OFF) until stopped.
 *   2. Joining / disconnected: slow blue pulse (200 ms ON / 1800 ms OFF).
 *   3. Activity pulse: single 200 ms flash (green = OK / joined / write,
 *      amber = LOW alarm, red = CRITICAL alarm), then OFF.
 *   4. Idle / sleeping: OFF with RMT disabled so light sleep is never blocked.
 *
 * Note: The separate red power LED on ESP32-H2-MINI-1-N4 dev boards is hardwired
 * to the 3.3 V rail and cannot be controlled by firmware.
 */
#pragma once

#include <stdbool.h>

typedef enum {
    LED_PULSE_OK = 0,       // Green 200 ms: normal reading, join success, or config write
    LED_PULSE_LOW,          // Amber 200 ms: LOW battery alarm state
    LED_PULSE_CRITICAL,     // Red 200 ms: CRITICAL battery alarm state
} led_pulse_t;

/** @brief Initializes GPIO8 WS2812 RMT output, blanks the LED, and starts the LED task. */
void led_status_init(void);

/** @brief Enables or disables the slow blue joining blink. */
void led_status_set_joining(bool joining);

/** @brief Enables or disables the fast white Zigbee Identify blink. */
void led_status_set_identifying(bool identifying);

/** @brief Triggers a single 200 ms activity pulse (no-op if Identify or Joining is active). */
void led_status_pulse(led_pulse_t pulse);
