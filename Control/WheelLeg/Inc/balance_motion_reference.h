#ifndef BALANCE_MOTION_REFERENCE_H
#define BALANCE_MOTION_REFERENCE_H

#include <math.h>
#include <stddef.h>

/* This module shapes references only. The caller retains permission, feedback,
 * current/torque and fall checks, and must Reset on OFF or permission loss.
 * A return value of zero is an invalid-input/state failure: the caller must
 * use its existing stop/fault path, rather than apply the cleared output. */
typedef struct {
    float max_speed_m_s;
    float acceleration_m_s2;
    float brake_acceleration_m_s2;
    float stop_speed_m_s;
    float stop_dwell_s;
    float tracking_window_m;
    float resume_acceleration_m_s2; /* Zero uses the normal acceleration. */
    unsigned neutral_capture; /* Accepted straight-neutral intent this frame. */
    unsigned neutral_settled; /* Both wheels and body attitude settled. */
    float neutral_position_relief_m;
    float neutral_stop_dwell_s;
} BalanceMotionReferenceConfig;

typedef enum {
    BALANCE_MOTION_PARKED = 0,
    BALANCE_MOTION_TRACKING = 1,
    BALANCE_MOTION_BRAKING = 2
} BalanceMotionReferencePhase;

typedef struct {
    unsigned initialized;
    BalanceMotionReferencePhase phase;
    int drive_sign; /* During a neutral brake, the original direction still eligible for resumption. */
    float velocity_m_s;
    float goal_m;
    float position_reference_m;
    float previous_position_m;
    float quiet_s;
    unsigned resuming;
    unsigned neutral_capture_pending;
} BalanceMotionReferenceState;

typedef struct {
    float velocity_m_s;
    float goal_m;
    float position_reference_m;
    unsigned position_locked;
    unsigned braking;
    unsigned neutral_settling;
} BalanceMotionReferenceOutput;

#define BALANCE_MOTION_REFERENCE_EPSILON_M_S 0.000001f
#define BALANCE_MOTION_REFERENCE_MAX_DT_S 0.010f

static inline void BalanceMotionReference_Reset(BalanceMotionReferenceState *s)
{
    if (s) *s = (BalanceMotionReferenceState){0};
}

static inline float BalanceMotionReference_Clamp(float x, float limit)
{
    return x > limit ? limit : x < -limit ? -limit : x;
}

static inline int BalanceMotionReference_Sign(float x)
{
    return x > BALANCE_MOTION_REFERENCE_EPSILON_M_S ? 1 :
           x < -BALANCE_MOTION_REFERENCE_EPSILON_M_S ? -1 : 0;
}

static inline int BalanceMotionReference_ValidConfig(
    const BalanceMotionReferenceConfig *c)
{
    return c && isfinite(c->max_speed_m_s) && c->max_speed_m_s > 0 &&
        c->max_speed_m_s <= 5.0f &&
        isfinite(c->acceleration_m_s2) && c->acceleration_m_s2 > 0 &&
        c->acceleration_m_s2 <= 20.0f &&
        isfinite(c->resume_acceleration_m_s2) &&
        (c->resume_acceleration_m_s2 == 0 ||
         (c->resume_acceleration_m_s2 >= c->acceleration_m_s2 &&
          c->resume_acceleration_m_s2 <= 20.0f)) &&
        isfinite(c->brake_acceleration_m_s2) && c->brake_acceleration_m_s2 > 0 &&
        c->brake_acceleration_m_s2 <= 20.0f &&
        isfinite(c->stop_speed_m_s) && c->stop_speed_m_s > 0 &&
        c->stop_speed_m_s < c->max_speed_m_s &&
        isfinite(c->stop_dwell_s) && c->stop_dwell_s > 0 &&
        c->stop_dwell_s <= 5.0f &&
        isfinite(c->tracking_window_m) && c->tracking_window_m > 0 &&
        c->tracking_window_m <= 5.0f &&
        c->neutral_capture <= 1U && c->neutral_settled <= 1U &&
        isfinite(c->neutral_position_relief_m) && c->neutral_position_relief_m >= 0 &&
        c->neutral_position_relief_m <= c->tracking_window_m &&
        isfinite(c->neutral_stop_dwell_s) &&
        (c->neutral_stop_dwell_s == 0 ||
         (c->neutral_stop_dwell_s >= c->stop_dwell_s && c->neutral_stop_dwell_s <= 5.0f));
}

static inline int BalanceMotionReference_Fail(BalanceMotionReferenceState *s,
                                             BalanceMotionReferenceOutput *out)
{
    BalanceMotionReference_Reset(s);
    if (out) *out = (BalanceMotionReferenceOutput){0};
    return 0;
}

/* requested is the accepted joystick intent BEFORE its upstream slew;
 * slewed is that upstream ramp's current value. Keeping both matters: neutral
 * intent starts braking immediately even if the upstream ramp is nonzero.
 * measured_speed is actual feedback, not either commanded velocity.
 *
 * The position goal is captured once at initialization. A fresh drive from
 * PARKED may capture the current position; TRACKING integrates the accepted
 * velocity inside its local window. Neutral/reversal freezes the existing
 * goal while braking. An eligible straight-neutral release may ease the
 * applied position reference near rest, then capture the settled position
 * once. Completing a reversal never recaptures the goal.
 * The LQR position reference follows its target with a bounded step.
 * If tracking resumes far from the old goal,
 * the controller joins the moving window over multiple control periods.
 * During ongoing travel the reference can also follow the wheel displacement
 * carrying the window away, so sustained overspeed cannot accumulate position error.
 *
 * A neutral brake can resume the original direction while the wheels are
 * clearly still rolling that way within the configured speed envelope. An
 * accepted opposite intent, rollback outside the stop band or overspeed
 * commits this brake to the measured-stop dwell.
 * After the dwell only the latest request can start the next direction. */
static inline int BalanceMotionReference_Update(
    BalanceMotionReferenceState *s, const BalanceMotionReferenceConfig *c,
    float position_m, float measured_speed_m_s, float requested_m_s,
    float slewed_m_s, float dt_s, BalanceMotionReferenceOutput *out)
{
    if (!s || !out || !BalanceMotionReference_ValidConfig(c) ||
        !isfinite(position_m) || !isfinite(measured_speed_m_s) ||
        !isfinite(requested_m_s) || !isfinite(slewed_m_s) ||
        !isfinite(dt_s) || dt_s <= 0 || dt_s > BALANCE_MOTION_REFERENCE_MAX_DT_S ||
        fabsf(requested_m_s) > c->max_speed_m_s + BALANCE_MOTION_REFERENCE_EPSILON_M_S ||
        fabsf(slewed_m_s) > c->max_speed_m_s + BALANCE_MOTION_REFERENCE_EPSILON_M_S)
        return BalanceMotionReference_Fail(s, out);

    if (s->initialized > 1U ||
        (s->initialized &&
         (s->phase < BALANCE_MOTION_PARKED || s->phase > BALANCE_MOTION_BRAKING ||
          s->drive_sign < -1 || s->drive_sign > 1 || s->resuming > 1U ||
          s->neutral_capture_pending > 1U ||
          (s->neutral_capture_pending && s->phase != BALANCE_MOTION_BRAKING) ||
          (s->resuming && s->phase != BALANCE_MOTION_TRACKING) ||
          !isfinite(s->velocity_m_s) || !isfinite(s->goal_m) ||
          !isfinite(s->position_reference_m) || !isfinite(s->previous_position_m) ||
          !isfinite(s->quiet_s) || s->quiet_s < 0 ||
          fabsf(s->velocity_m_s) > c->max_speed_m_s + BALANCE_MOTION_REFERENCE_EPSILON_M_S ||
          (s->phase == BALANCE_MOTION_PARKED &&
           (s->velocity_m_s != 0 || s->drive_sign != 0)) ||
          (s->phase == BALANCE_MOTION_TRACKING &&
           (s->drive_sign == 0 || s->drive_sign * s->velocity_m_s < 0)))))
        return BalanceMotionReference_Fail(s, out);

    if (!s->initialized) {
        *s = (BalanceMotionReferenceState){
            .initialized = 1U, .phase = BALANCE_MOTION_PARKED,
            .goal_m = position_m, .position_reference_m = position_m,
            .previous_position_m = position_m
        };
    }
    requested_m_s = BalanceMotionReference_Clamp(requested_m_s, c->max_speed_m_s);
    slewed_m_s = BalanceMotionReference_Clamp(slewed_m_s, c->max_speed_m_s);
    int intent = BalanceMotionReference_Sign(requested_m_s);
    const float speed_in_requested_direction = intent * measured_speed_m_s;
    const int was_tracking = s->phase == BALANCE_MOTION_TRACKING && s->velocity_m_s != 0;
    if (s->neutral_capture_pending && (!c->neutral_capture || intent)) {
        s->neutral_capture_pending = 0;
        s->quiet_s = 0;
    }

    if (s->phase == BALANCE_MOTION_TRACKING &&
        (!intent || intent != s->drive_sign)) {
        s->phase = BALANCE_MOTION_BRAKING;
        s->quiet_s = 0;
        s->resuming = 0;
        s->neutral_capture_pending = !intent && c->neutral_capture;
    } else if (s->phase == BALANCE_MOTION_PARKED && intent) {
        s->quiet_s = 0;
        /* Join a roll in the requested direction within the driving envelope.
         * Opposing motion beyond the stop band and overspeed require the dwell. */
        if (speed_in_requested_direction < -c->stop_speed_m_s ||
            speed_in_requested_direction > c->max_speed_m_s)
            s->phase = BALANCE_MOTION_BRAKING;
        else {
            s->phase = BALANCE_MOTION_TRACKING;
            s->drive_sign = intent;
            s->goal_m = position_m;
        }
    }

    if (s->phase == BALANCE_MOTION_BRAKING && s->drive_sign != 0) {
        float original_direction_speed = s->drive_sign * measured_speed_m_s;
        if (intent * s->drive_sign < 0 || original_direction_speed < -c->stop_speed_m_s ||
            original_direction_speed > c->max_speed_m_s)
            s->drive_sign = 0;
    }
    if (s->phase == BALANCE_MOTION_BRAKING && intent != 0 && intent == s->drive_sign &&
        intent * slewed_m_s > BALANCE_MOTION_REFERENCE_EPSILON_M_S &&
        speed_in_requested_direction > c->stop_speed_m_s) {
        /* Keep the frozen goal and current velocity on the handover tick. */
        s->phase = BALANCE_MOTION_TRACKING;
        s->quiet_s = 0;
        s->resuming = c->resume_acceleration_m_s2 > c->acceleration_m_s2;
    } else if (s->phase == BALANCE_MOTION_BRAKING) {
        float dwell_s = s->neutral_capture_pending && c->neutral_stop_dwell_s > 0 ?
            c->neutral_stop_dwell_s : c->stop_dwell_s;
        s->velocity_m_s += BalanceMotionReference_Clamp(-s->velocity_m_s,
                                                       c->brake_acceleration_m_s2 * dt_s);
        if (fabsf(s->velocity_m_s) <= BALANCE_MOTION_REFERENCE_EPSILON_M_S)
            s->velocity_m_s = 0;
        if (s->velocity_m_s == 0 && fabsf(measured_speed_m_s) <= c->stop_speed_m_s &&
            (!s->neutral_capture_pending || c->neutral_settled))
            s->quiet_s = fminf(dwell_s, s->quiet_s + dt_s);
        else s->quiet_s = 0;

        if (s->quiet_s + 0.000001f >= dwell_s) {
            if (s->neutral_capture_pending) s->goal_m = position_m;
            s->neutral_capture_pending = 0;
            s->quiet_s = 0;
            s->drive_sign = intent;
            s->phase = intent ? BALANCE_MOTION_TRACKING : BALANCE_MOTION_PARKED;
            /* This tick stays at zero so an upstream ramp cannot jump through. */
        }
    } else if (s->phase == BALANCE_MOTION_TRACKING) {
        float target = intent * slewed_m_s > 0 ?
            intent * fminf(fabsf(slewed_m_s), fabsf(requested_m_s)) : 0;
        float delta = target - s->velocity_m_s;
        if (intent * delta <= BALANCE_MOTION_REFERENCE_EPSILON_M_S ||
            speed_in_requested_direction < -c->stop_speed_m_s ||
            speed_in_requested_direction > c->max_speed_m_s)
            s->resuming = 0;
        float acceleration = s->resuming ? c->resume_acceleration_m_s2 : c->acceleration_m_s2;
        s->velocity_m_s += BalanceMotionReference_Clamp(delta, acceleration * dt_s);
        if (fabsf(target - s->velocity_m_s) <= BALANCE_MOTION_REFERENCE_EPSILON_M_S)
            s->resuming = 0;
        if (fabsf(s->velocity_m_s) <= BALANCE_MOTION_REFERENCE_EPSILON_M_S)
            s->velocity_m_s = 0;
        s->goal_m += s->velocity_m_s * dt_s;
        s->goal_m = position_m + BalanceMotionReference_Clamp(s->goal_m - position_m,
                                                            c->tracking_window_m);
        if (was_tracking) {
            /* Follow only the part of the moving window that carried the
             * reference outside it. A handover gap alone gives no such credit. */
            float travel = position_m - s->previous_position_m;
            float error = position_m - s->position_reference_m;
            if (travel > 0 && error > c->tracking_window_m)
                s->position_reference_m += fminf(travel, error - c->tracking_window_m);
            else if (travel < 0 && error < -c->tracking_window_m)
                s->position_reference_m += fmaxf(travel, error + c->tracking_window_m);
        }
    }

    float position_target_m = s->goal_m;
    if (s->neutral_capture_pending && s->velocity_m_s == 0)
        position_target_m += BalanceMotionReference_Clamp(
            position_m - s->goal_m, c->neutral_position_relief_m);
    s->position_reference_m += BalanceMotionReference_Clamp(
        position_target_m - s->position_reference_m, c->max_speed_m_s * dt_s);
    s->previous_position_m = position_m;
    if (!isfinite(s->velocity_m_s) || !isfinite(s->goal_m) || !isfinite(s->position_reference_m))
        return BalanceMotionReference_Fail(s, out);
    *out = (BalanceMotionReferenceOutput){
        .velocity_m_s = s->velocity_m_s,
        .goal_m = s->goal_m,
        .position_reference_m = s->position_reference_m,
        .position_locked = s->phase != BALANCE_MOTION_TRACKING && s->velocity_m_s == 0 &&
            !s->neutral_capture_pending,
        .braking = s->phase == BALANCE_MOTION_BRAKING,
        .neutral_settling = s->neutral_capture_pending
    };
    return 1;
}

#endif
