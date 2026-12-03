import * as m from 'zigbee-herdsman-converters/lib/modernExtend';
import { presets as e, access as ea } from 'zigbee-herdsman-converters/lib/exposes';

// Z2M key -> genPowerCfg attribute
const thresholdAttrs = {critical_threshold: 'batteryVoltMinThres', low_threshold: 'batteryVoltThres1'};

export default {
    zigbeeModel: ['esp32h2'],
    model: 'esp32h2',
    vendor: 'ESPRESSIF',
    description: 'Automotive Voltmeter Thingy',
    extend: [
        m.battery({
            voltage: true,                    // expose voltage in mV
            voltageReporting: false,          // disable reporting - SDK doesn't support it for voltage
            percentage: true,
            percentageReporting: true,        // percentage reporting works fine
            percentageReportingConfig: {min: 5, max: 60, change: 1},
            lowStatus: true,                  // enable battery_low from batteryAlarmState
            lowStatusReportingConfig: {min: 1, max: 300, change: 1},
        }),
        m.poll({
            key: 'legacy_battery_voltage',
            defaultIntervalSeconds: 60,
            poll: async (device) => {
                try {
                    await device.getEndpoint(1).read('genPowerCfg', ['batteryVoltage']);
                } catch (error) {
                    // Fail silently to avoid log spam
                }
            },
        }),
        m.enumLookup({
            name: 'battery_alarm_state',
            cluster: 'genPowerCfg',
            attribute: 'batteryAlarmState',
            // Firmware sets one bit at a time: bit 0 = critical (below min threshold), bit 1 = low (below threshold1)
            lookup: {ok: 0, critical: 1, low: 2},
            description: 'Battery alarm: ok, low (below threshold 1) or critical (below minimum threshold)',
            access: 'STATE_GET',
        }),
        {
            isModernExtend: true,
            exposes: [
                // Device stores 100mV units (118 = 11.8V); exposed in volts. Range matches firmware (100-150).
                e.numeric('critical_threshold', ea.ALL).withUnit('V').withValueMin(10).withValueMax(15).withValueStep(0.1)
                    .withDescription('Critical alarm below this voltage'),
                e.numeric('low_threshold', ea.ALL).withUnit('V').withValueMin(10).withValueMax(15).withValueStep(0.1)
                    .withDescription('Low alarm below this voltage'),
            ],
            fromZigbee: [{
                cluster: 'genPowerCfg',
                type: ['attributeReport', 'readResponse'],
                convert: (model, msg, publish, options, meta) => {
                    const payload = {};
                    for (const [key, attr] of Object.entries(thresholdAttrs)) {
                        if (msg.data[attr] !== undefined) payload[key] = msg.data[attr] / 10;
                    }
                    return payload;
                },
            }],
            toZigbee: [{
                key: Object.keys(thresholdAttrs),
                convertGet: async (entity, key, meta) => {
                    await entity.read('genPowerCfg', [thresholdAttrs[key]]);
                },
                convertSet: async (entity, key, value, meta) => {
                    const raw = Math.round(Number(value) * 10);
                    await entity.write('genPowerCfg', {[thresholdAttrs[key]]: raw});
                    return {state: {[key]: raw / 10}};
                },
            }],
            configure: [
                m.setupConfigureForReading('genPowerCfg', ['batteryVoltMinThres', 'batteryVoltThres1']),
            ],
        },
        m.numeric({
            name: 'voltage_analog',
            cluster: 'genAnalogInput',
            attribute: 'presentValue',
            description: 'Voltage (Analog Input)',
            unit: 'V',
            precision: 2,
            access: 'STATE',  // Read-only sensor that auto-reports changes (not user-editable)
            reporting: {min: 5, max: 60, change: 0.1},
        }),
    ],
    meta: {},
};