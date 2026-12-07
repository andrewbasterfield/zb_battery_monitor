/**
 * @file led_status.c
 * @brief Low-power-safe WS2812 status LED controller using ESP-IDF RMT TX.
 *
 * RMT is enabled only for the ~30 us frame transmission and disabled immediately
 * after the WS2812 latch delay so it never holds an ESP-IDF PM lock during light sleep.
 */
#include "led_status.h"
#include "sdkconfig.h"

#if CONFIG_VOLTMETER_LED_STATUS_ENABLE

#include <stdatomic.h>
#include <stdint.h>

#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "LED_STATUS"

#define LED_STATUS_GPIO         CONFIG_VOLTMETER_LED_STATUS_GPIO
#define LED_RMT_RESOLUTION_HZ   (8 * 1000 * 1000)   // 8 MHz -> 125 ns/tick (divides 32 MHz XTAL & 96 MHz PLL cleanly)

#define LED_PULSE_MS            200
#define LED_JOIN_ON_MS          200
#define LED_JOIN_OFF_MS         1800
#define LED_IDENTIFY_HALF_MS    150

// Modest RGB brightness (out of 255): clearly visible without blinding or high peak current.
typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} led_rgb_t;

static const led_rgb_t RGB_OFF      = {0,  0,  0};
static const led_rgb_t RGB_OK       = {0,  20, 0};
static const led_rgb_t RGB_LOW      = {24, 10, 0};
static const led_rgb_t RGB_CRITICAL = {24, 0,  0};
static const led_rgb_t RGB_JOIN     = {0,  0,  22};
static const led_rgb_t RGB_IDENTIFY = {18, 18, 18};

static rmt_channel_handle_t led_chan = NULL;
static rmt_encoder_handle_t led_encoder = NULL;
static TaskHandle_t led_task_handle = NULL;

static atomic_bool state_identifying = false;
static atomic_bool state_joining = false;
static atomic_int pending_pulse = -1;   // -1 = none, otherwise led_pulse_t

static void led_write_rgb(led_rgb_t color)
{
    if (!led_chan || !led_encoder) {
        return;
    }

    // WS2812 expects GRB byte order.
    uint8_t grb[3] = {color.g, color.r, color.b};
    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags.eot_level = 0,
    };

    if (rmt_enable(led_chan) != ESP_OK) {
        return;
    }
    if (rmt_transmit(led_chan, led_encoder, grb, sizeof(grb), &tx_cfg) == ESP_OK) {
        // Second argument is milliseconds (not ticks); 100 ms is well above one 10 ms tick.
        rmt_tx_wait_all_done(led_chan, 100);
        // >50 us low time latches the WS2812 pixel before releasing RMT.
        esp_rom_delay_us(60);
    }
    rmt_disable(led_chan);
}

static led_rgb_t rgb_for_pulse(led_pulse_t pulse)
{
    switch (pulse) {
    case LED_PULSE_LOW:
        return RGB_LOW;
    case LED_PULSE_CRITICAL:
        return RGB_CRITICAL;
    case LED_PULSE_OK:
    default:
        return RGB_OK;
    }
}

static void led_status_task(void *pvParameters)
{
    bool currently_lit = false;

    while (1) {
        // Priority 1: Zigbee Identify (fast white blink).
        if (atomic_load(&state_identifying)) {
            led_write_rgb(RGB_IDENTIFY);
            currently_lit = true;
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(LED_IDENTIFY_HALF_MS));
            led_write_rgb(RGB_OFF);
            currently_lit = false;
            if (!atomic_load(&state_identifying)) {
                continue;
            }
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(LED_IDENTIFY_HALF_MS));
            continue;
        }

        // Priority 2: Joining / not connected (slow blue pulse).
        if (atomic_load(&state_joining)) {
            led_write_rgb(RGB_JOIN);
            currently_lit = true;
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(LED_JOIN_ON_MS));
            led_write_rgb(RGB_OFF);
            currently_lit = false;
            if (!atomic_load(&state_joining) || atomic_load(&state_identifying)) {
                continue;
            }
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(LED_JOIN_OFF_MS));
            continue;
        }

        // Priority 3: One-shot 200 ms activity pulse.
        int pulse = atomic_exchange(&pending_pulse, -1);
        if (pulse >= 0) {
            led_write_rgb(rgb_for_pulse((led_pulse_t)pulse));
            currently_lit = true;
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(LED_PULSE_MS));
            led_write_rgb(RGB_OFF);
            currently_lit = false;
            continue;
        }

        // Idle: ensure LED is off and block indefinitely so light sleep is undisturbed.
        if (currently_lit) {
            led_write_rgb(RGB_OFF);
            currently_lit = false;
        }
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

static void wake_led_task(void)
{
    if (led_task_handle) {
        xTaskNotifyGive(led_task_handle);
    }
}

void led_status_init(void)
{
    rmt_tx_channel_config_t tx_chan_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = LED_STATUS_GPIO,
        .mem_block_symbols = 48,
        .resolution_hz = LED_RMT_RESOLUTION_HZ,
        .trans_queue_depth = 2,
#if CONFIG_PM_POWER_DOWN_PERIPHERAL_IN_LIGHT_SLEEP
        .flags.allow_pd = 1,
#endif
    };
    esp_err_t err = rmt_new_tx_channel(&tx_chan_cfg, &led_chan);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "RMT TX init failed (%s); status LED disabled", esp_err_to_name(err));
        return;
    }

    // WS2812B timing at 8 MHz (125 ns/tick):
    //   0-bit: 375 ns high (3), 875 ns low (7)
    //   1-bit: 750 ns high (6), 500 ns low (4)
    rmt_bytes_encoder_config_t bytes_enc_cfg = {
        .bit0 = {
            .level0 = 1,
            .duration0 = 3,
            .level1 = 0,
            .duration1 = 7,
        },
        .bit1 = {
            .level0 = 1,
            .duration0 = 6,
            .level1 = 0,
            .duration1 = 4,
        },
        .flags.msb_first = 1,
    };
    err = rmt_new_bytes_encoder(&bytes_enc_cfg, &led_encoder);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "RMT encoder init failed (%s); status LED disabled", esp_err_to_name(err));
        rmt_del_channel(led_chan);
        led_chan = NULL;
        return;
    }

    // Explicitly blank the RGB LED on boot.
    led_write_rgb(RGB_OFF);

    xTaskCreate(led_status_task, "led_status", 2560, NULL, 1, &led_task_handle);
    ESP_LOGI(TAG, "Status LED ready on GPIO%d", LED_STATUS_GPIO);
}

void led_status_set_joining(bool joining)
{
    bool prev = atomic_exchange(&state_joining, joining);
    if (prev != joining) {
        wake_led_task();
    }
}

void led_status_set_identifying(bool identifying)
{
    bool prev = atomic_exchange(&state_identifying, identifying);
    if (prev != identifying) {
        wake_led_task();
    }
}

void led_status_pulse(led_pulse_t pulse)
{
    // Don't queue pulses while higher-priority states own the LED.
    if (atomic_load(&state_identifying) || atomic_load(&state_joining)) {
        return;
    }
    atomic_store(&pending_pulse, (int)pulse);
    wake_led_task();
}

#else // !CONFIG_VOLTMETER_LED_STATUS_ENABLE

void led_status_init(void)
{
}

void led_status_set_joining(bool joining)
{
    (void)joining;
}

void led_status_set_identifying(bool identifying)
{
    (void)identifying;
}

void led_status_pulse(led_pulse_t pulse)
{
    (void)pulse;
}

#endif // CONFIG_VOLTMETER_LED_STATUS_ENABLE
