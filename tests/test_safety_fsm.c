#include "safety_fsm.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(cond)                                                             \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "FAIL: %s (%s:%d)\n", #cond, __FILE__, __LINE__);   \
            exit(EXIT_FAILURE);                                                 \
        }                                                                       \
    } while (0)

static TelemetryInput make_nominal_input(void)
{
    TelemetryInput in;
    in.roll_deg = 0.0f;
    in.pitch_deg = 1.5f;
    in.yaw_deg = 90.0f;
    in.altitude_ft = 10000.0f;
    in.terrain_elevation_ft = 0.0f;
    in.airspeed_kts = 250.0f;
    in.vertical_speed_fpm = 0.0f;
    in.engine1_n1 = 82.0f;
    in.engine2_n1 = 82.0f;
    in.pilot_heart_rate_bpm = 74.0f;
    in.stick_input_x = 0.02f;
    in.stick_input_y = 0.02f;
    in.fuel_cutoff_cmd_1 = false;
    in.fuel_cutoff_cmd_2 = false;
    in.challenge_ack = false;
    in.dt_sec = 0.02f;
    return in;
}

static void test_null_guards(void)
{
    SafetyContext ctx;
    TelemetryInput in = make_nominal_input();
    ControlOutput out;

    CHECK(safety_fsm_step(NULL, &in, &out) == -1);
    CHECK(safety_fsm_step(&ctx, NULL, &out) == -1);
    CHECK(safety_fsm_step(&ctx, &in, NULL) == -1);
}

static void test_normal_passthrough(void)
{
    SafetyContext ctx;
    TelemetryInput in = make_nominal_input();
    ControlOutput out;

    safety_fsm_init(&ctx, 10000.0f);
    CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    CHECK(out.current_state == STATE_NORMAL);
    CHECK(out.active_alarm_code == ALARM_NONE);
    CHECK(!out.override_active);
    CHECK(fabsf(out.aileron_cmd - 0.02f) < 1e-5f);
    CHECK(fabsf(out.elevator_cmd - 0.02f) < 1e-5f);
    CHECK(fabsf(out.rudder_cmd) < 1e-5f);
}

static void test_engine_panic_lockout_and_rudder_comp(void)
{
    SafetyContext ctx;
    TelemetryInput in = make_nominal_input();
    ControlOutput out;

    safety_fsm_init(&ctx, 8000.0f);
    in.engine1_n1 = 92.0f;
    in.engine2_n1 = 12.0f;
    in.fuel_cutoff_cmd_1 = true;

    CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    CHECK(out.safe_fuel_cutoff_1 == false);
    CHECK(out.safe_fuel_cutoff_2 == false);
    CHECK(out.active_alarm_code == ALARM_ENGINE_PANIC_LOCKOUT);
    CHECK(out.current_state == STATE_WARNING);
    CHECK(fabsf(out.rudder_cmd - (0.0065f * 80.0f)) < 1e-4f);
}

static void test_hypoxia_challenge_ack_and_recovery(void)
{
    SafetyContext ctx;
    TelemetryInput in = make_nominal_input();
    ControlOutput out;
    int i;

    safety_fsm_init(&ctx, 10000.0f);
    in.altitude_ft = 32000.0f;
    in.stick_input_x = 0.0f;
    in.stick_input_y = 0.0f;
    in.pilot_heart_rate_bpm = 40.0f;
    in.roll_deg = 28.0f;

    /* 15.0s inactivity at dt=0.1s -> 150 steps */
    in.dt_sec = 0.1f;
    for (i = 0; i < 150; ++i) {
        CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    }
    CHECK(out.current_state == STATE_CHALLENGE_PILOT);
    CHECK(fabsf(ctx.challenge_timer_sec - 8.0f) < 0.2f);

    /* Pilot acknowledges challenge -> returns to ADVISORY (roll still excessive) */
    in.challenge_ack = true;
    CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    CHECK(out.current_state == STATE_ADVISORY);
    CHECK(!out.override_active);

    /* Reset and let challenge expire -> latches into AUTONOMOUS_RECOVERY */
    safety_fsm_reset(&ctx);
    in.challenge_ack = false;
    for (i = 0; i < 150; ++i) {
        CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    }
    CHECK(out.current_state == STATE_CHALLENGE_PILOT);

    for (i = 0; i < 82; ++i) {
        CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    }
    CHECK(out.current_state == STATE_AUTONOMOUS_RECOVERY);
    CHECK(out.override_active == true);
    CHECK(out.aileron_cmd < -0.5f);
}

static void test_cfit_challenge_and_bank_pitch_limiting(void)
{
    SafetyContext ctx;
    TelemetryInput in = make_nominal_input();
    ControlOutput out;
    int i;

    safety_fsm_init(&ctx, 3500.0f);
    in.altitude_ft = 800.0f;
    in.terrain_elevation_ft = 0.0f;
    in.vertical_speed_fpm = -4200.0f; /* TTI ~= 11.4s < 12.0s */
    in.pitch_deg = -18.0f;
    in.roll_deg = 45.0f; /* Exceeds 35 deg bank limit */
    in.stick_input_y = -0.95f;
    in.dt_sec = 0.1f;

    CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    CHECK(out.current_state == STATE_CHALLENGE_PILOT);
    CHECK(out.active_alarm_code == ALARM_CFIT_IMMINENT);
    CHECK(fabsf(ctx.challenge_timer_sec - 1.5f) < 0.15f);

    for (i = 0; i < 16; ++i) {
        CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    }
    CHECK(out.current_state == STATE_AUTONOMOUS_RECOVERY);
    CHECK(out.override_active == true);

    /* While roll > 35 deg, target pitch is capped at 0 deg; once wings <= 35 deg, +12 deg pull-up increases pitch command */
    in.pitch_deg = -4.0f;
    CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    float elev_while_steep_bank = out.elevator_cmd;
    in.roll_deg = 10.0f;
    CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    CHECK(out.elevator_cmd > elev_while_steep_bank);
    CHECK(out.elevator_cmd > 0.4f);
}

static void test_symmetric_engine1_lockout_and_cfit_preempt(void)
{
    SafetyContext ctx;
    TelemetryInput in = make_nominal_input();
    ControlOutput out;
    int i;

    /* Engine 1 failed, pilot mistakenly cuts healthy Engine 2 */
    safety_fsm_init(&ctx, 8000.0f);
    in.engine1_n1 = 12.0f;
    in.engine2_n1 = 92.0f;
    in.fuel_cutoff_cmd_2 = true;
    CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    CHECK(out.safe_fuel_cutoff_2 == false);
    CHECK(out.active_alarm_code == ALARM_ENGINE_PANIC_LOCKOUT);
    CHECK(fabsf(out.rudder_cmd - (-0.0065f * 80.0f)) < 1e-4f);

    /* Hypoxia 8.0s challenge gets shortened to 1.5s when CFIT becomes imminent */
    safety_fsm_init(&ctx, 10000.0f);
    in = make_nominal_input();
    in.altitude_ft = 32000.0f;
    in.stick_input_x = 0.0f;
    in.stick_input_y = 0.0f;
    in.pilot_heart_rate_bpm = 40.0f;
    in.dt_sec = 0.1f;
    for (i = 0; i < 150; ++i) {
        CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    }
    CHECK(out.current_state == STATE_CHALLENGE_PILOT);
    CHECK(ctx.challenge_timer_sec > 7.5f);

    in.altitude_ft = 800.0f;
    in.vertical_speed_fpm = -4200.0f;
    CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    CHECK(out.active_alarm_code == ALARM_CFIT_IMMINENT);
    CHECK(ctx.challenge_timer_sec <= 1.5f);

    /* NaN resilience check */
    in.roll_deg = NAN;
    in.pitch_deg = NAN;
    in.dt_sec = 0.0f;
    CHECK(safety_fsm_step(&ctx, &in, &out) == 0);
    CHECK(isfinite(out.aileron_cmd));
    CHECK(isfinite(out.elevator_cmd));
    CHECK(isfinite(out.rudder_cmd));
}

int main(void)
{
    test_null_guards();
    test_normal_passthrough();
    test_engine_panic_lockout_and_rudder_comp();
    test_hypoxia_challenge_ack_and_recovery();
    test_cfit_challenge_and_bank_pitch_limiting();
    test_symmetric_engine1_lockout_and_cfit_preempt();
    printf("All C11 safety_fsm unit tests PASSED.\n");
    return 0;
}
