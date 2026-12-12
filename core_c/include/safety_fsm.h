#ifndef AEGIS_SAFETY_FSM_H
#define AEGIS_SAFETY_FSM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32) || defined(__CYGWIN__)
  #if defined(AEGIS_CORE_BUILD_SHARED)
    #define AEGIS_API __declspec(dllexport)
  #else
    #define AEGIS_API
  #endif
#else
  #if defined(__GNUC__) && (__GNUC__ >= 4)
    #define AEGIS_API __attribute__((visibility("default")))
  #else
    #define AEGIS_API
  #endif
#endif

typedef enum {
    STATE_NORMAL = 0,
    STATE_ADVISORY = 1,
    STATE_WARNING = 2,
    STATE_CHALLENGE_PILOT = 3,
    STATE_AUTONOMOUS_RECOVERY = 4
} SafetyState;

typedef enum {
    ALARM_NONE = 0,
    ALARM_PILOT_INACTIVITY = 101,
    ALARM_BIOMETRIC_ANOMALY = 102,
    ALARM_EXCESSIVE_ATTITUDE = 201,
    ALARM_CFIT_IMMINENT = 301,
    ALARM_ENGINE_PANIC_LOCKOUT = 401
} AlarmCode;

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float altitude_ft;
    float terrain_elevation_ft;
    float airspeed_kts;
    float vertical_speed_fpm;
    float engine1_n1;
    float engine2_n1;
    float pilot_heart_rate_bpm;
    float stick_input_x;
    float stick_input_y;
    bool fuel_cutoff_cmd_1;
    bool fuel_cutoff_cmd_2;
    bool challenge_ack;
    float dt_sec;
} TelemetryInput;

typedef struct {
    float aileron_cmd;
    float elevator_cmd;
    float rudder_cmd;
    float throttle_1_cmd;
    float throttle_2_cmd;
    bool safe_fuel_cutoff_1;
    bool safe_fuel_cutoff_2;
    bool override_active;
    int32_t current_state;
    int32_t active_alarm_code;
} ControlOutput;

typedef struct {
    int32_t state;
    float challenge_timer_sec;
    float inactivity_timer_sec;
    float prev_roll_err;
    float prev_pitch_err;
    float pitch_integral;
    float target_altitude_ft;
    bool initialized;
} SafetyContext;

/**
 * Initialize the deterministic safety FSM context with a baseline target altitude.
 */
AEGIS_API void safety_fsm_init(SafetyContext *ctx, float target_altitude_ft);

/**
 * Reset the safety FSM context back to STATE_NORMAL while preserving target altitude.
 */
AEGIS_API void safety_fsm_reset(SafetyContext *ctx);

/**
 * Execute one deterministic safety evaluation and flight envelope protection step.
 * Returns 0 on success, -1 if required pointers are NULL.
 */
AEGIS_API int32_t safety_fsm_step(
    SafetyContext *ctx,
    const TelemetryInput *in,
    ControlOutput *out
);

#ifdef __cplusplus
}
#endif

#endif /* AEGIS_SAFETY_FSM_H */
