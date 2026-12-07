/**
 * @file test_battery_model.c
 * @brief Native host unit tests for components/battery_model.
 */
#include "battery_model.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int tests_run = 0;
static int assertions_run = 0;

#define ASSERT_TRUE(expr)                                                                                              \
    do {                                                                                                               \
        assertions_run++;                                                                                              \
        if (!(expr)) {                                                                                                 \
            fprintf(stderr, "FAIL [%s:%d]: expected %s\n", __FILE__, __LINE__, #expr);                                 \
            exit(1);                                                                                                   \
        }                                                                                                              \
    } while (0)

#define ASSERT_EQ_INT(actual, expected)                                                                                \
    do {                                                                                                               \
        assertions_run++;                                                                                              \
        long long _a = (long long)(actual);                                                                            \
        long long _e = (long long)(expected);                                                                          \
        if (_a != _e) {                                                                                                \
            fprintf(stderr, "FAIL [%s:%d]: %s == %lld, expected %lld\n", __FILE__, __LINE__, #actual, _a, _e);         \
            exit(1);                                                                                                   \
        }                                                                                                              \
    } while (0)

#define ASSERT_NEAR(actual, expected, tol)                                                                             \
    do {                                                                                                               \
        assertions_run++;                                                                                              \
        double _a = (double)(actual);                                                                                  \
        double _e = (double)(expected);                                                                                \
        if (fabs(_a - _e) > (double)(tol)) {                                                                           \
            fprintf(stderr, "FAIL [%s:%d]: %s == %.6f, expected %.6f (+/- %.6f)\n", __FILE__, __LINE__, #actual, _a,   \
                    _e, (double)(tol));                                                                                \
            exit(1);                                                                                                   \
        }                                                                                                              \
    } while (0)

#define RUN_TEST(fn)                                                                                                   \
    do {                                                                                                               \
        fn();                                                                                                          \
        tests_run++;                                                                                                   \
    } while (0)

static void test_threshold_validation_and_defaults(void)
{
    ASSERT_TRUE(!battery_threshold_is_valid(0));
    ASSERT_TRUE(!battery_threshold_is_valid(99));
    ASSERT_TRUE(battery_threshold_is_valid(100));
    ASSERT_TRUE(battery_threshold_is_valid(125));
    ASSERT_TRUE(battery_threshold_is_valid(150));
    ASSERT_TRUE(!battery_threshold_is_valid(151));
    ASSERT_TRUE(!battery_threshold_is_valid(255));

    battery_thresholds_t def = battery_thresholds_defaults();
    ASSERT_EQ_INT(def.critical_100mv, 118);
    ASSERT_EQ_INT(def.low_100mv, 122);
}

static void test_threshold_sanitization(void)
{
    // Valid ordered pair is preserved.
    battery_thresholds_t clean = battery_thresholds_sanitize(115, 124);
    ASSERT_EQ_INT(clean.critical_100mv, 115);
    ASSERT_EQ_INT(clean.low_100mv, 124);

    // Out-of-range values fall back to defaults.
    clean = battery_thresholds_sanitize(0, 255);
    ASSERT_EQ_INT(clean.critical_100mv, 118);
    ASSERT_EQ_INT(clean.low_100mv, 122);

    // Inverted valid pair collapses LOW up to CRITICAL.
    clean = battery_thresholds_sanitize(126, 122);
    ASSERT_EQ_INT(clean.critical_100mv, 126);
    ASSERT_EQ_INT(clean.low_100mv, 126);

    // High valid critical + invalid low defaults low (122) then clamps up to critical (130).
    clean = battery_thresholds_sanitize(130, 0);
    ASSERT_EQ_INT(clean.critical_100mv, 130);
    ASSERT_EQ_INT(clean.low_100mv, 130);
}

static void test_voltage_rounding_and_zcl_saturation(void)
{
    battery_thresholds_t def = battery_thresholds_defaults();

    // Rounding to nearest 100 mV (never truncating 12.19 V to 12.1 V).
    ASSERT_EQ_INT(battery_evaluate(12.14f, def, BATTERY_ALARM_OK).zcl_voltage_100mv, 121);
    ASSERT_EQ_INT(battery_evaluate(12.15f, def, BATTERY_ALARM_OK).zcl_voltage_100mv, 122);
    ASSERT_EQ_INT(battery_evaluate(12.19f, def, BATTERY_ALARM_OK).zcl_voltage_100mv, 122);

    // Saturates at 254 (0xFE) so 0xFF (ZCL invalid/unknown) is never emitted.
    ASSERT_EQ_INT(battery_evaluate(25.4f, def, BATTERY_ALARM_OK).zcl_voltage_100mv, 254);
    ASSERT_EQ_INT(battery_evaluate(25.5f, def, BATTERY_ALARM_OK).zcl_voltage_100mv, 254);
    ASSERT_EQ_INT(battery_evaluate(40.0f, def, BATTERY_ALARM_OK).zcl_voltage_100mv, 254);

    // Negative and non-finite inputs clamp cleanly to 0.0 V.
    battery_reading_t neg = battery_evaluate(-1.2f, def, BATTERY_ALARM_OK);
    ASSERT_NEAR(neg.voltage_v, 0.0f, 1e-6);
    ASSERT_EQ_INT(neg.zcl_voltage_100mv, 0);
    ASSERT_EQ_INT(neg.alarm, BATTERY_ALARM_CRITICAL);

    battery_reading_t nan_r = battery_evaluate(NAN, def, BATTERY_ALARM_OK);
    ASSERT_NEAR(nan_r.voltage_v, 0.0f, 1e-6);
    ASSERT_EQ_INT(nan_r.zcl_voltage_100mv, 0);
    ASSERT_EQ_INT(nan_r.zcl_percent_half, 1);

    battery_reading_t inf_r = battery_evaluate(INFINITY, def, BATTERY_ALARM_OK);
    ASSERT_NEAR(inf_r.voltage_v, 0.0f, 1e-6);
    ASSERT_EQ_INT(inf_r.zcl_voltage_100mv, 0);
}

static void test_soc_percentage_limits_and_decoupling(void)
{
    battery_thresholds_t def = battery_thresholds_defaults();

    // Floor is 1 (0.5%), including voltages barely above 11.80 V that would truncate to 0.
    ASSERT_EQ_INT(battery_evaluate(10.50f, def, BATTERY_ALARM_OK).zcl_percent_half, 1);
    ASSERT_EQ_INT(battery_evaluate(11.80f, def, BATTERY_ALARM_OK).zcl_percent_half, 1);
    ASSERT_EQ_INT(battery_evaluate(11.802f, def, BATTERY_ALARM_OK).zcl_percent_half, 1);

    // Exact linear points without IEEE-754 float truncation bias (12.2 V == 40% == 80 half-%).
    ASSERT_EQ_INT(battery_evaluate(12.20f, def, BATTERY_ALARM_OK).zcl_percent_half, 80);
    ASSERT_EQ_INT(battery_evaluate(12.30f, def, BATTERY_ALARM_OK).zcl_percent_half, 100);
    ASSERT_EQ_INT(battery_evaluate(12.80f, def, BATTERY_ALARM_OK).zcl_percent_half, 200);
    ASSERT_EQ_INT(battery_evaluate(14.40f, def, BATTERY_ALARM_OK).zcl_percent_half, 200);

    // Moving alarm thresholds does not rescale SoC percentage.
    battery_thresholds_t custom = {.critical_100mv = 105, .low_100mv = 145};
    ASSERT_EQ_INT(battery_evaluate(12.30f, custom, BATTERY_ALARM_OK).zcl_percent_half, 100);
}

static void test_alarm_transitions_and_hysteresis(void)
{
    battery_thresholds_t def = battery_thresholds_defaults(); // critical 11.8 V, low 12.2 V
    battery_alarm_t state = BATTERY_ALARM_OK;

    // Falling voltage: triggers immediately below threshold.
    state = battery_evaluate(12.50f, def, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_OK);

    state = battery_evaluate(12.20f, def, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_OK);

    state = battery_evaluate(12.19f, def, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_LOW);

    state = battery_evaluate(11.80f, def, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_LOW);

    state = battery_evaluate(11.79f, def, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_CRITICAL);

    // Rising voltage: requires +0.1 V hysteresis to step out of CRITICAL and LOW.
    state = battery_evaluate(11.85f, def, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_CRITICAL);

    state = battery_evaluate(11.89f, def, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_CRITICAL);

    state = battery_evaluate(11.90f, def, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_LOW);

    state = battery_evaluate(12.25f, def, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_LOW);

    state = battery_evaluate(12.29f, def, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_LOW);

    state = battery_evaluate(12.30f, def, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_OK);
}

static void test_collapsed_alarm_band(void)
{
    // Equal thresholds (or inverted pair sanitized to equal): LOW band is collapsed.
    battery_thresholds_t equal = {.critical_100mv = 120, .low_100mv = 115};
    battery_alarm_t state = BATTERY_ALARM_OK;

    state = battery_evaluate(12.00f, equal, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_OK);

    state = battery_evaluate(11.99f, equal, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_CRITICAL);

    state = battery_evaluate(12.09f, equal, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_CRITICAL);

    state = battery_evaluate(12.10f, equal, state).alarm;
    ASSERT_EQ_INT(state, BATTERY_ALARM_OK);
}

static void test_charging_flag_and_alarm_strings(void)
{
    battery_thresholds_t def = battery_thresholds_defaults();

    ASSERT_TRUE(!battery_evaluate(13.19f, def, BATTERY_ALARM_OK).is_charging);
    ASSERT_TRUE(battery_evaluate(13.20f, def, BATTERY_ALARM_OK).is_charging);
    ASSERT_TRUE(battery_evaluate(14.40f, def, BATTERY_ALARM_OK).is_charging);

    ASSERT_TRUE(strcmp(battery_alarm_to_string(BATTERY_ALARM_OK), "OK") == 0);
    ASSERT_TRUE(strcmp(battery_alarm_to_string(BATTERY_ALARM_LOW), "LOW") == 0);
    ASSERT_TRUE(strcmp(battery_alarm_to_string(BATTERY_ALARM_CRITICAL), "CRITICAL") == 0);
    ASSERT_TRUE(strcmp(battery_alarm_to_string((battery_alarm_t)99), "UNKNOWN") == 0);
}

int main(void)
{
    RUN_TEST(test_threshold_validation_and_defaults);
    RUN_TEST(test_threshold_sanitization);
    RUN_TEST(test_voltage_rounding_and_zcl_saturation);
    RUN_TEST(test_soc_percentage_limits_and_decoupling);
    RUN_TEST(test_alarm_transitions_and_hysteresis);
    RUN_TEST(test_collapsed_alarm_band);
    RUN_TEST(test_charging_flag_and_alarm_strings);

    printf("All %d test suites (%d assertions) passed.\n", tests_run, assertions_run);
    return 0;
}
