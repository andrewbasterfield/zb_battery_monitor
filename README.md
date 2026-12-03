# Zigbee Battery Monitor (WIP)

A Zigbee-enabled battery monitor based on the ESP32-H2. This device monitors 12V lead-acid battery voltage and reports it to a Zigbee Coordinator (such as Home Assistant via ZHA or Zigbee2MQTT).

## Features

-   **Voltage Monitoring:** Measures 12V lead-acid battery voltage via a voltage divider connected to the ADC.
-   **Zigbee Reporting:**
    -   **Battery Voltage (Precise):** Automatically reports precise voltage (float) via the **Analog Input** cluster (0x000C).
    -   **Battery Percentage:** Automatically reports estimated percentage based on AGM discharge curve (11.8V - 12.8V).
    -   **Battery Voltage (Legacy):** Reports via Power Configuration cluster (requires polling due to SDK limitations).
    -   **Battery Alarms:** Detects and reports Critical Low and Low voltage states with real-time notifications to coordinator.
    -   **Dynamic Configuration:** Alarm thresholds are configurable via Zigbee and persist across reboots (saved to NVS).
-   **Device Roles:** Configurable as a **Router** (always on, relays messages) or **End Device** (sleeps, low power).
-   **Simulation Mode:** Includes a software simulation mode for testing without hardware.

## Hardware Requirements

-   **Microcontroller:** Espressif ESP32-H2 (supports Zigbee).
-   **Voltage Divider:** A resistive voltage divider to scale the 12V-15V battery voltage down to the ESP32's ADC range (0-3.3V).
    -   Default configuration assumes a ratio of ~5.7 (e.g., 47kΩ / 10kΩ).

## Wiring

This section shows how to connect the board to a 12V car battery. Cars produce voltage spikes: cranking, alternator ripple and load-dump transients can reach 40V or more. Both the power path and the sense line need protection.

### Power Path

```
                        +12V_F (to sense line)
                        ^
             F1 0.5-1A  │            D1 Schottky       ┌──────────────┐
 BATT + ────[ FUSE ]────┴──────┬──────────>|───────────┤ VIN     VOUT ├──── ESP32-H2 3V3 / 5V
        (near battery)         │                       │     BUCK     │
                             ──┴──                     │  36V+ input  │
                              /_\  D2 TVS              │              │
                               │   SMBJ24A        ┌────┤ GND          │
                               │                  │    └──────────────┘
                               │                  │
 BATT − ───────────────────────┴──────────────────┴─────────────────────── ESP32-H2 GND
```

> [!IMPORTANT]
> Take the sense line (`+12V_F`) from the fused +12V **before** the reverse-polarity diode D1. If you take it after D1, readings will be 0.3-0.7V low.

### Sense Line

```
     +12V_F
        │
       ┌┴┐
       │ │ R1
       │ │ 47kΩ 1%
       └┬┘                       R3 1kΩ
        ├───────────────┬───────[  R  ]─────┬───── GPIO1 (ADC1_CH0)
       ┌┴┐              │                   │
       │ │ R2         ──┴──               ──┴──  D3 3.3V zener
       │ │ 10kΩ 1%    ──┬──  C1 100nF      /_\   (or BAT54S
       └┬┘              │                   │     to 3V3/GND)
        │               │                   │
 GND ───┴───────────────┴───────────────────┴───── ESP32-H2 GND
```

With 47k/10k (ratio 5.7), 16V at the battery becomes about 2.8V at the pin. This keeps the pin within the ADC's 12dB attenuation range.

### Parts

| Part | Purpose |
|---|---|
| Fuse (0.5-1A) at the battery | A car battery can deliver hundreds of amps. Without a fuse, a pinched wire is a fire risk. |
| TVS diode (e.g. SMBJ24A) | Absorbs cranking and load-dump spikes. |
| Reverse-polarity protection | Survives swapped leads. A Schottky diode is simplest; a P-MOSFET wastes less power. |
| Buck converter | Use a buck rated for 36V input or more, with low quiescent current. Don't use a linear regulator from 12V. A 12V-to-5V USB car adapter feeding the 5V pin also works. |
| 47k / 10k divider | Scales battery voltage down to the ADC range. Use 1% resistors. |
| 100nF across R2 | Filters ripple and gives the ADC a low-impedance source to sample. |
| 1k series resistor + clamp | Protects GPIO1 during spikes. At 40V, the pin would otherwise see about 7V. |

### Notes

-   **Common ground:** battery negative and ESP32-H2 GND must be connected together.
-   **Parked-car drain:** the divider draws about 0.2mA. Router mode (`ROUTER_MODE 1`) keeps the radio on and draws roughly 20-30mA, about 0.5-0.7Ah/day. Use End Device mode on a car that sits. Dev boards also waste several mA on their LDO, USB-UART chip and power LED.
-   **Before deploying:** confirm `USE_SIMULATED_VOLTAGE` is `0` in `main/adc-sensor.c` (default). Then compare the reported voltage with a multimeter at the battery terminals, and adjust `VOLTAGE_DIVIDER_RATIO` until they match.
-   **Bench test first:** step a variable bench supply from 11V to 15V to check readings and alarm thresholds before connecting to the car.

## Software Requirements

-   **ESP-IDF:** Version 5.1 or newer (required for ESP32-H2 and Zigbee support).

## Project Structure

-   `main/zb_battery_monitor.c`: Main application logic. Handles power management, Zigbee stack initialization (`esp_zb_task`), measurement task, and attribute updates.
-   `main/adc-sensor.c` / `.h`: Handles ADC initialization, calibration, and reading. Includes a voltage simulation mode.
-   `main/led-status.c` / `.h`: Onboard WS2812 RGB status LED controller (GPIO8) with light-sleep-safe RMT TX.
-   `main/zigbee-protocol.c` / `.h`: Manages Zigbee stack configuration, binding, reporting setup, sleep signal handling, and callbacks.
-   `main/idf_component.yml`: Project dependencies (`esp-zigbee-lib`, `esp-zboss-lib`).
-   `esp_voltmeter.mjs`: Custom zigbee2mqtt converter file. Copy this to your zigbee2mqtt `external_converters` directory.

## Installation & Build

1.  **Set up ESP-IDF:** Ensure you have the ESP-IDF environment set up.
    ```bash
    . $HOME/esp/esp-idf/export.sh
    ```

2.  **Set Target:**
    ```bash
    idf.py set-target esp32h2
    ```

3.  **Configuration (Optional):**
    You can adjust settings in the code macros (see [Configuration](#configuration) below).

4.  **Build:**
    ```bash
    idf.py build
    ```

5.  **Flash & Monitor:**
    ```bash
    idf.py flash monitor
    ```
    > [!NOTE]
    > In End Device mode, ESP32-H2 light sleep disconnects USB-Serial-JTAG once the device sleeps. `idf.py monitor` will drop after startup/joining, and reflashing later may require holding **BOOT**, pressing **RESET**, then running `idf.py flash`.

## Configuration

Key settings can be modified in the source files:

**`main/zb_battery_monitor.c`:**
-   `ROUTER_MODE`: Set to `0` for Sleepy End Device (default, light sleep enabled) or `1` for Router (also requires `CONFIG_ZB_ZCZR=y` instead of `CONFIG_ZB_ZED=y` in `sdkconfig.defaults`).
-   `custom_ieee_addr`: Set a custom MAC address if needed.

**`main/adc-sensor.c`:**
-   `USE_SIMULATED_VOLTAGE`: Default `0` (real ADC). Set to `1` to simulate voltage readings without a voltage divider.
-   `VOLTAGE_DIVIDER_CHANNEL`: The ADC channel used (default `ADC_CHANNEL_0`, GPIO1 on ESP32-H2).
-   `VOLTAGE_DIVIDER_RATIO`: Adjust this float value to match your specific resistor values.

**`main/zigbee-protocol.h`:**
-   `CRITICAL_LOW_VOLTAGE_THRESHOLD`: Default 11.8V (configurable via Zigbee).
-   `LOW_VOLTAGE_THRESHOLD`: Default 12.2V (configurable via Zigbee).
-   `FULLY_CHARGED_VOLTAGE_THRESHOLD`: 12.8V - Reference point for 100% charge calculation.
-   `MEASUREMENT_INTERVAL_MS`: How often to read the sensor (default `60000` ms / 60s).
-   `ED_KEEP_ALIVE`: Parent poll interval in ms (default `5000` ms / 5s; keeps Z2M threshold writes within the ~7.6s parent buffer window while keeping the radio asleep >99% of the time).

## Status LED Contract

The firmware drives the onboard WS2812 RGB LED on **GPIO8** (standard on ESP32-H2-MINI-1-N4 dev boards). RMT is enabled only for the ~30 µs frame update and immediately disabled so light sleep is never blocked.

| Priority | State / Event | Color & Pattern |
| --- | --- | --- |
| 1 | **Zigbee Identify** (from Z2M `identify`) | Fast **white** blink (150 ms on / 150 ms off) until identify ends |
| 2 | **Joining / disconnected** | Slow **blue** pulse (200 ms on / 1800 ms off) |
| 3 | **Activity pulse** (measurement, join complete, threshold write) | Single **200 ms** flash — **green** (`OK` / joined / config saved), **amber** (`LOW`), **red** (`CRITICAL`) |
| 4 | **Idle / sleeping** | **OFF** |

> [!NOTE]
> The separate red **PWR** LED on ESP32-H2-MINI-1-N4 dev boards is hardwired directly to the 3.3 V rail and stays on whenever the board has power; it cannot be turned off in firmware (physically remove it or its series resistor for minimum parked-car draw).

## Dynamic Configuration (Zigbee2MQTT)

The device supports changing alarm thresholds at runtime. These settings are saved to non-volatile storage (NVS) and persist after a reboot.

-   **`critical_threshold`**: Critical alarm threshold in volts, 10.0 to 15.0. Default 11.8.
-   **`low_threshold`**: Low alarm threshold in volts, 10.0 to 15.0. Default 12.2.

To change these, go to the **Exposes** tab in Zigbee2MQTT (or use the Dev Console to write to the `genPowerCfg` cluster).

## How It Works

1.  **Initialization:** The app initializes NVS, configures ESP-IDF power management (light sleep + tickless idle in End Device mode), sets up the ADC, loads stored thresholds (or defaults), and starts the Zigbee stack in a dedicated task (`esp_zb_task`).
2.  **Zigbee Setup:** It registers Basic, Identify, Power Configuration, and Analog Input clusters, then configures binding and reporting once joined.
3.  **Measurement & Sleep Loop:** Between events, the ESP32-H2 enters light sleep (CPU and flash powered down, radio off). It wakes briefly every `ED_KEEP_ALIVE` (5s) to poll its Zigbee parent, and every `MEASUREMENT_INTERVAL_MS` (60s) in `voltage_measurement_task` to read the ADC and update attributes.
4.  **Data Processing:** The raw voltage is converted to a percentage (11.8V–12.8V) and checked against the *current* alarm thresholds with 0.1V hysteresis.
5.  **Persistence:** If you update a threshold via Zigbee, the device picks up the write on its next parent poll, updates the active value, and saves it to NVS.
6.  **Reporting:**
    -   **Battery Percentage:** Automatically reports to the coordinator (min 60s, max 600s, change ≥1%).
    -   **Battery Alarm State:** Automatically reports when voltage crosses thresholds (min 5s, max 900s). Immediate manual report sent to coordinator on state change.
    -   **Analog Voltage:** Automatically reports from Analog Input cluster (min 60s, max 600s, change ≥0.1V).
    -   **Battery Voltage (Legacy):** Updated locally every 60s; cannot auto-report due to SDK limitation and is not polled automatically to save power.

## Zigbee2MQTT Configuration

This project includes a custom converter file (`esp_voltmeter.mjs`) for use with zigbee2mqtt. 

**Setup:**
1. Copy `esp_voltmeter.mjs` from the project root to your zigbee2mqtt `external_converters` directory.
   - Typical location: `/opt/zigbee2mqtt/data/external_converters/` or `/var/lib/iot-stack/zigbee2mqtt-data/external_converters/`
   - Check your zigbee2mqtt configuration for the exact path.
2. Restart zigbee2mqtt to load the new converter.

**Converter Configuration:**
- `identify` - Flashes the onboard RGB LED white to locate the device (picked up on the next 5 s poll).
- `battery` - Battery percentage (0-100%) with automatic reporting (60–600s, ≥1% change).
- `battery_low` - Binary indicator of low battery condition (true when alarm state bits are set).
- `battery_alarm_state` - Enum alarm state (`ok`, `low`, `critical`) with automatic reporting (5–900s, plus immediate report on change).
- `voltage_analog` - **Primary voltage reading**: Displays precise voltage from Analog Input cluster (60–600s, ≥0.1V change). Read-only sensor, updates automatically.
- `voltage` - Legacy voltage attribute in mV (on-demand read only; not polled to avoid waking the sleeping device).

## Known Issues

### Battery Voltage Reporting Limitation

**Issue:** The `BatteryVoltage` attribute cannot be configured for automatic reporting. The coordinator will receive `UNREPORTABLE_ATTRIBUTE` errors when attempting to configure reporting.

**Root Cause:** This is a limitation of the ESP Zigbee SDK. The SDK defines `BATTERY_VOLTAGE` as `READ_ONLY` without the `REPORTING` access flag, while `BATTERY_PERCENTAGE_REMAINING` is correctly defined as `READ_ONLY | REPORTING`. The SDK's `esp_zb_power_config_cluster_add_attr()` function doesn't allow overriding the attribute access flags.

**Impact:**
- ✅ Battery voltage is readable by the coordinator (can be polled/read on demand)
- ✅ Battery percentage reports automatically
- ❌ Battery voltage does not update automatically (requires manual read/poll)

**Workarounds:**
- **[Implemented]** Use the **Analog Input** cluster (`voltage_analog`) which supports automatic reporting.
- The legacy voltage attribute is updated in the device's local storage and can be read by the coordinator when requested.
- zigbee2mqtt can be configured to poll the legacy voltage attribute periodically if needed.

**Technical Details:**
- See `managed_components/espressif__esp-zboss-lib/include/zcl/zb_zcl_power_config.h` lines 474-480 (voltage) vs 529-536 (percentage)
- Voltage: `ZB_ZCL_ATTR_ACCESS_READ_ONLY`
- Percentage: `ZB_ZCL_ATTR_ACCESS_READ_ONLY | ZB_ZCL_ATTR_ACCESS_REPORTING`
