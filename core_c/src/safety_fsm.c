#include "safety_fsm.h"

#include <math.h>
#include <stddef.h>

/* Roll PD controller gains (Target roll = 0.0 deg) */
static const float KP_ROLL = 0.045f;
static const float KD_ROLL = 0.022f;

/* Pitch PID controller gains */
static const float KP_PITCH = 0.055f;
static const float KD_PITCH = 0.028f;
static const float KI_PITCH = 0.004f;

/* Asymmetric thrust yaw compensation gain */
static const float KP_RUDDER_ASYM = 0.0065f;

/* Envelope & physiological thresholds */
static const float STICK_DEADBAND = 0.01f;
static const float INACTIVITY_ADVISORY_SEC = 5.0f;
static const float INACTIVITY_WARNING_SEC = 10.0f;
static const float INACTIVITY_CHALLENGE_SEC = 15.0f;

static const float HR_HIGH_BPM = 135.0f;
static const float HR_LOW_BPM = 45.0f;

static const float ROLL_ADVISORY_DEG = 20.0f;
static const float ROLL_EXCESSIVE_DEG = 25.0f;
static const float ROLL_PITCH_LIMIT_DEG = 35.0f;
static const float PITCH_HIGH_LIMIT_DEG = 25.0f;
static const float PITCH_LOW_LIMIT_DEG = -15.0f;

static const float CHALLENGE_HYPOXIA_SEC = 8.0f;
static const float CHALLENGE_CFIT_SEC = 1.5f;
static const float CFIT_TTI_SEC = 12.0f;
static const float CFIT_PULL_UP_AGL_FT = 2000.0f;
static const float CFIT_PULL_UP_PITCH_DEG = 12.0f;

static const float HYPOXIA_BREATHABLE_ALT_FT = 10000.0f;
static const float DEFAULT_SAFE_ALT_OFFSET_FT = 2500.0f;
static const float MIN_SAFE_RECOVERY_ALT_FT = 3500.0f;

static const float ENGINE_HEALTHY_N1_PCT = 40.0f;
static const float ENGINE_FAILED_N1_PCT = 35.0f;
static const float ENGINE_ASYM_DEADBAND_PCT = 2.0f;

static const float DEFAULT_DT_SEC = 0.02f;
static const float MIN_DT_SEC = 0.001f;
static const float MAX_DT_SEC = 0.5f;
static const float PITCH_INTEGRAL_LIMIT = 50.0f;

static float clamp_f(float val, float min_val, float max_val)
{
    if (!isfinite(val)) {
        return 0.0f;
    }
    if (val < min_val) {
        return min_val;
    }
    if (val > max_val) {
        return max_val;
    }
    return val;
}

static float sanitize_f(float val, float fallback)
{
    return isfinite(val) ? val : fallback;
}

void safety_fsm_init(SafetyContext *ctx, float target_altitude_ft)
{
    if (ctx == NULL) {
        return;
    }

    ctx->state = (int32_t)STATE_NORMAL;
    ctx->challenge_timer_sec = 0.0f;
    ctx->inactivity_timer_sec = 0.0f;
    ctx->prev_roll_err = 0.0f;
    ctx->prev_pitch_err = 0.0f;
    ctx->pitch_integral = 0.0f;
    ctx->target_altitude_ft = (isfinite(target_altitude_ft) && (target_altitude_ft > 0.0f))
        ? target_altitude_ft
        : HYPOXIA_BREATHABLE_ALT_FT;
    ctx->initialized = true;
}

void safety_fsm_reset(SafetyContext *ctx)
{
    float preserved_target;

    if (ctx == NULL) {
        return;
    }

    preserved_target = ctx->target_altitude_ft;
    safety_fsm_init(ctx, preserved_target);
}

static float compute_recovery_target_altitude(float altitude_ft, float terrain_ft, bool cfit)
{
    float terrain_clearance_alt = terrain_ft + DEFAULT_SAFE_ALT_OFFSET_FT;

    if (terrain_clearance_alt < MIN_SAFE_RECOVERY_ALT_FT) {
        terrain_clearance_alt = MIN_SAFE_RECOVERY_ALT_FT;
    }

    if (cfit || ((altitude_ft - terrain_ft) < CFIT_PULL_UP_AGL_FT)) {
        return terrain_clearance_alt;
    }

    if (altitude_ft > (HYPOXIA_BREATHABLE_ALT_FT + 500.0f)) {
        return HYPOXIA_BREATHABLE_ALT_FT;
    }

    return (altitude_ft > terrain_clearance_alt) ? altitude_ft : terrain_clearance_alt;
}

int32_t safety_fsm_step(
    SafetyContext *ctx,
    const TelemetryInput *in,
    ControlOutput *out
)
{
    float dt;
    float roll_deg;
    float pitch_deg;
    float altitude_ft;
    float terrain_ft;
    float agl_ft;
    float vs_fpm;
    float eng1_n1;
    float eng2_n1;
    float heart_rate;
    float stick_x;
    float stick_y;
    float tti_sec;
    float n1_diff;
    float rudder_cmd;

    bool inactive_now;
    bool biometric_anomaly;
    bool excessive_attitude;
    bool cfit_imminent;
    bool eng1_healthy;
    bool eng2_healthy;
    bool eng1_failed;
    bool eng2_failed;
    bool lockout_1;
    bool lockout_2;
    bool panic_lockout;
    bool entering_recovery;
    int32_t alarm_code;

    if ((ctx == NULL) || (in == NULL) || (out == NULL)) {
        return -1;
    }

    if (!ctx->initialized) {
        safety_fsm_init(ctx, HYPOXIA_BREATHABLE_ALT_FT);
    }

    dt = sanitize_f(in->dt_sec, DEFAULT_DT_SEC);
    if (dt < MIN_DT_SEC) {
        dt = DEFAULT_DT_SEC;
    } else if (dt > MAX_DT_SEC) {
        dt = MAX_DT_SEC;
    }

    roll_deg = clamp_f(in->roll_deg, -180.0f, 180.0f);
    pitch_deg = clamp_f(in->pitch_deg, -90.0f, 90.0f);
    altitude_ft = sanitize_f(in->altitude_ft, 0.0f);
    terrain_ft = sanitize_f(in->terrain_elevation_ft, 0.0f);
    agl_ft = altitude_ft - terrain_ft;
    vs_fpm = sanitize_f(in->vertical_speed_fpm, 0.0f);
    eng1_n1 = clamp_f(in->engine1_n1, 0.0f, 110.0f);
    eng2_n1 = clamp_f(in->engine2_n1, 0.0f, 110.0f);
    heart_rate = sanitize_f(in->pilot_heart_rate_bpm, 75.0f);
    stick_x = clamp_f(in->stick_input_x, -1.0f, 1.0f);
    stick_y = clamp_f(in->stick_input_y, -1.0f, 1.0f);

    /* 1. Pilot inactivity timer */
    inactive_now = (fabsf(stick_x) < STICK_DEADBAND) && (fabsf(stick_y) < STICK_DEADBAND);
    if (ctx->state != (int32_t)STATE_AUTONOMOUS_RECOVERY) {
        if (inactive_now) {
            ctx->inactivity_timer_sec += dt;
        } else {
            ctx->inactivity_timer_sec = 0.0f;
        }
    }

    /* 2. Biometric & attitude anomaly detection */
    biometric_anomaly = (heart_rate > HR_HIGH_BPM) || (heart_rate < HR_LOW_BPM);
    excessive_attitude = (fabsf(roll_deg) > ROLL_EXCESSIVE_DEG)
        || (pitch_deg > PITCH_HIGH_LIMIT_DEG)
        || (pitch_deg < PITCH_LOW_LIMIT_DEG);

    /* 3. Controlled Flight Into Terrain (CFIT) time-to-impact assessment */
    if (vs_fpm < -300.0f) {
        if (agl_ft > 0.0f) {
            tti_sec = (agl_ft * 60.0f) / (-vs_fpm);
        } else {
            tti_sec = 0.0f;
        }
    } else {
        tti_sec = 9999.0f;
    }

    cfit_imminent = ((tti_sec < CFIT_TTI_SEC) && (agl_ft < 5000.0f) && (vs_fpm < -800.0f))
        || ((agl_ft <= 500.0f) && (vs_fpm < -500.0f));

    /* 4. Deterministic fuel-cutoff panic lockout during single-engine failure */
    eng1_healthy = (eng1_n1 >= ENGINE_HEALTHY_N1_PCT);
    eng2_healthy = (eng2_n1 >= ENGINE_HEALTHY_N1_PCT);
    eng1_failed = (eng1_n1 < ENGINE_FAILED_N1_PCT);
    eng2_failed = (eng2_n1 < ENGINE_FAILED_N1_PCT);

    lockout_1 = in->fuel_cutoff_cmd_1 && eng1_healthy
        && (eng2_failed || (in->fuel_cutoff_cmd_2 && (agl_ft > 50.0f)));
    lockout_2 = in->fuel_cutoff_cmd_2 && eng2_healthy
        && (eng1_failed || (in->fuel_cutoff_cmd_1 && (agl_ft > 50.0f)));
    panic_lockout = lockout_1 || lockout_2;

    out->safe_fuel_cutoff_1 = lockout_1 ? false : in->fuel_cutoff_cmd_1;
    out->safe_fuel_cutoff_2 = lockout_2 ? false : in->fuel_cutoff_cmd_2;

    /* 5. Finite State Machine transitions */
    entering_recovery = false;
    if (ctx->state == (int32_t)STATE_AUTONOMOUS_RECOVERY) {
        /* Latched in autonomous recovery until explicit reset */
        ctx->challenge_timer_sec = 0.0f;
    } else if (ctx->state == (int32_t)STATE_CHALLENGE_PILOT) {
        if (in->challenge_ack) {
            ctx->challenge_timer_sec = 0.0f;
            ctx->inactivity_timer_sec = 0.0f;
            if (excessive_attitude || biometric_anomaly || panic_lockout) {
                ctx->state = (int32_t)STATE_ADVISORY;
            } else {
                ctx->state = (int32_t)STATE_NORMAL;
            }
        } else {
            if (cfit_imminent && (ctx->challenge_timer_sec > CHALLENGE_CFIT_SEC)) {
                ctx->challenge_timer_sec = CHALLENGE_CFIT_SEC;
            }
            ctx->challenge_timer_sec -= dt;
            if (ctx->challenge_timer_sec <= 0.0f) {
                ctx->challenge_timer_sec = 0.0f;
                ctx->state = (int32_t)STATE_AUTONOMOUS_RECOVERY;
                ctx->prev_roll_err = 0.0f - roll_deg;
                ctx->prev_pitch_err = 0.0f;
                ctx->pitch_integral = 0.0f;
                entering_recovery = true;
                ctx->target_altitude_ft = compute_recovery_target_altitude(
                    altitude_ft,
                    terrain_ft,
                    cfit_imminent
                );
            }
        }
    } else {
        if (cfit_imminent) {
            ctx->state = (int32_t)STATE_CHALLENGE_PILOT;
            ctx->challenge_timer_sec = CHALLENGE_CFIT_SEC;
        } else if ((ctx->inactivity_timer_sec >= INACTIVITY_CHALLENGE_SEC)
            && (biometric_anomaly || excessive_attitude)) {
            ctx->state = (int32_t)STATE_CHALLENGE_PILOT;
            ctx->challenge_timer_sec = CHALLENGE_HYPOXIA_SEC;
        } else if (panic_lockout || excessive_attitude
            || ((ctx->inactivity_timer_sec >= INACTIVITY_WARNING_SEC) && biometric_anomaly)) {
            ctx->state = (int32_t)STATE_WARNING;
        } else if (biometric_anomaly
            || (ctx->inactivity_timer_sec >= INACTIVITY_ADVISORY_SEC)
            || (fabsf(roll_deg) > ROLL_ADVISORY_DEG)) {
            ctx->state = (int32_t)STATE_ADVISORY;
        } else {
            ctx->state = (int32_t)STATE_NORMAL;
        }
    }

    /* 6. Highest-priority diagnostic alarm code */
    if (panic_lockout) {
        alarm_code = (int32_t)ALARM_ENGINE_PANIC_LOCKOUT;
    } else if (cfit_imminent) {
        alarm_code = (int32_t)ALARM_CFIT_IMMINENT;
    } else if (excessive_attitude) {
        alarm_code = (int32_t)ALARM_EXCESSIVE_ATTITUDE;
    } else if (biometric_anomaly) {
        alarm_code = (int32_t)ALARM_BIOMETRIC_ANOMALY;
    } else if (ctx->inactivity_timer_sec >= INACTIVITY_ADVISORY_SEC) {
        alarm_code = (int32_t)ALARM_PILOT_INACTIVITY;
    } else if ((ctx->state == (int32_t)STATE_AUTONOMOUS_RECOVERY)
        && (agl_ft < CFIT_PULL_UP_AGL_FT)) {
        alarm_code = (int32_t)ALARM_CFIT_IMMINENT;
    } else {
        alarm_code = (int32_t)ALARM_NONE;
    }

    /* 7. Automatic asymmetric thrust yaw compensation (active across all modes) */
    n1_diff = eng1_n1 - eng2_n1;
    if (fabsf(n1_diff) > ENGINE_ASYM_DEADBAND_PCT) {
        rudder_cmd = clamp_f(KP_RUDDER_ASYM * n1_diff, -1.0f, 1.0f);
    } else {
        rudder_cmd = 0.0f;
    }
    out->rudder_cmd = rudder_cmd;

    /* 8. Flight surface and throttle outputs */
    if (ctx->state == (int32_t)STATE_AUTONOMOUS_RECOVERY) {
        float roll_err;
        float d_roll_err;
        float target_pitch_deg;
        float pitch_err;
        float d_pitch_err;
        float alt_err_ft;
        float throttle_cmd;

        out->override_active = true;

        /* PD controller for Wings Level (target roll = 0.0 deg) */
        roll_err = 0.0f - roll_deg;
        d_roll_err = entering_recovery ? 0.0f : ((roll_err - ctx->prev_roll_err) / dt);
        out->aileron_cmd = clamp_f(
            (KP_ROLL * roll_err) + (KD_ROLL * d_roll_err),
            -1.0f,
            1.0f
        );
        ctx->prev_roll_err = roll_err;

        /* Altitude & terrain recovery profile */
        if (agl_ft < CFIT_PULL_UP_AGL_FT) {
            target_pitch_deg = CFIT_PULL_UP_PITCH_DEG;
            throttle_cmd = 1.0f;
        } else {
            alt_err_ft = ctx->target_altitude_ft - altitude_ft;
            if (alt_err_ft < -500.0f) {
                /* Controlled emergency descent toward breathable altitude */
                target_pitch_deg = -4.5f;
                throttle_cmd = 0.35f;
            } else if (alt_err_ft > 500.0f) {
                target_pitch_deg = 8.0f;
                throttle_cmd = 0.90f;
            } else {
                /* Smooth altitude capture around level cruise trim */
                target_pitch_deg = clamp_f(
                    1.5f + (0.010f * alt_err_ft) - (0.0015f * vs_fpm),
                    -4.0f,
                    6.0f
                );
                throttle_cmd = 0.65f;
            }
        }

        /* Pitch-up limiting while bank angle exceeds 35 deg */
        if ((fabsf(roll_deg) > ROLL_PITCH_LIMIT_DEG) && (target_pitch_deg > 0.0f)) {
            target_pitch_deg = 0.0f;
        }

        /* PID controller for Pitch Recovery */
        pitch_err = target_pitch_deg - pitch_deg;
        ctx->pitch_integral = clamp_f(
            ctx->pitch_integral + (pitch_err * dt),
            -PITCH_INTEGRAL_LIMIT,
            PITCH_INTEGRAL_LIMIT
        );
        d_pitch_err = entering_recovery ? 0.0f : ((pitch_err - ctx->prev_pitch_err) / dt);
        out->elevator_cmd = clamp_f(
            (KP_PITCH * pitch_err)
                + (KI_PITCH * ctx->pitch_integral)
                + (KD_PITCH * d_pitch_err),
            -1.0f,
            1.0f
        );
        ctx->prev_pitch_err = pitch_err;

        out->throttle_1_cmd = eng1_failed ? 0.0f : throttle_cmd;
        out->throttle_2_cmd = eng2_failed ? 0.0f : throttle_cmd;
    } else {
        out->override_active = false;
        out->aileron_cmd = stick_x;
        out->elevator_cmd = stick_y;
        out->throttle_1_cmd = clamp_f(eng1_n1 / 100.0f, 0.0f, 1.0f);
        out->throttle_2_cmd = clamp_f(eng2_n1 / 100.0f, 0.0f, 1.0f);
    }

    out->current_state = ctx->state;
    out->active_alarm_code = alarm_code;

    return 0;
}
