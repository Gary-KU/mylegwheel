/* Isolated bench & diagnostic modes (wheel test, single-leg PD, group bench). */
#include "wheel_leg_internal.h"
#include "can_task.h"
#include "lqr_k.h"
#include "motor_command.h"
#if defined(MOTOR_FOC_GROUP_BENCH) && MOTOR_FOC_GROUP_BENCH
#include "motor_foc.h"
#include <stdbool.h>
#endif
#include "main.h"
#include <math.h>
#include <stddef.h>

#if ROBOT_LEG_VOLTAGE_PROBE
float wl_leg_voltage_probe_direction;
#endif

volatile WheelTestDebug g_wheel_test = {
    .leg_length_m = WHEEL_TEST_DEFAULT_LEG_LENGTH_M, .scale = WHEEL_TEST_DEFAULT_SCALE,
    .wheel_limit_mv = WHEEL_VOLTAGE_LIMIT_MV,
    .pitch_deadband_deg = WHEEL_TEST_DEFAULT_PITCH_DEADBAND_DEG,
    .rate_deadband_rad_s = WHEEL_TEST_DEFAULT_RATE_DEADBAND_RAD_S
};


uint32_t wl_wheel_test_output(const WheelLegDebug *state)
{
    static uint32_t active, stops;
    static uint32_t zero_count, zero_elapsed;
    static float zero_pitch, zero_rate, zero_min, zero_max;
    const WheelTestDebug c = g_wheel_test;
    uint32_t status = 0U, saturated = 0U, centered = 0U;
    float x[6] = {0}, reference[6] = {0}, u[2] = {0};
    float pitch_error = 0, rate_error = 0;
    int16_t voltage[8] = {0};
    float shaft_torque_nm[8]={0};
    uint32_t active_motor_mask=0U;
    if (!c.zero_request) zero_count=zero_elapsed=0U;
    if (!c.enable && !c.zero_request && !active && !stops) return 0U;
    wl_dual_hold(state,1U);
    if (c.zero_request>1U) { status=3U; goto stop; }
    if (c.zero_request==1U) {
        /* Capture the user's chosen upright pose; wheels/joints stay at true
         * zero throughout. Restart the window on movement or invalid IMU. */
        wl_wheel_output_clear(); active=0U;
        status=MOTOR_COMMAND_TX_ENABLED ? 6U : 5U;
        if (!MOTOR_COMMAND_TX_ENABLED) goto stop;
        float pitch=state->body_pitch_rad/DEG_TO_RAD;
        float rate=state->body_pitch_rate_rad_s;
        if (!state->imu_valid || !state->period_ms || state->period_ms>10U ||
            !isfinite(pitch) || !isfinite(rate) || fabsf(rate)>0.05f) {
            zero_count=zero_elapsed=0U; g_wheel_test.zero_status=3U;
        } else {
            if (!zero_count) zero_min=zero_max=pitch;
            zero_min=fminf(zero_min,pitch); zero_max=fmaxf(zero_max,pitch);
            if (zero_max-zero_min>0.2f) {
                zero_count=zero_elapsed=0U; g_wheel_test.zero_status=3U;
            } else {
                ++zero_count; zero_elapsed+=state->period_ms;
                if (zero_count==1U) { zero_pitch=pitch; zero_rate=rate; }
                else {
                    zero_pitch+=(pitch-zero_pitch)/(float)zero_count;
                    zero_rate+=(rate-zero_rate)/(float)zero_count;
                }
                g_wheel_test.zero_status=1U;
                if (zero_elapsed>=500U) {
                    g_wheel_test.pitch_zero_deg=zero_pitch;
                    g_wheel_test.pitch_rate_bias_rad_s=zero_rate;
                    g_wheel_test.zero_request=0U;
                    g_wheel_test.zero_status=2U;
                    status=c.enable ? 6U : 0U;
                }
            }
        }
        g_wheel_test.zero_samples=zero_count;
        goto send;
    }
    if (!c.enable) goto stop;
    status = 3U;
    if (!isfinite(c.leg_length_m) || c.leg_length_m < LQR_LEG_MIN_M ||
        c.leg_length_m > LQR_LEG_MAX_M || !isfinite(c.scale) ||
        c.scale <= 0 || c.scale > 1 || !isfinite(c.wheel_limit_mv) ||
        c.wheel_limit_mv <= 0 || c.wheel_limit_mv > WHEEL_VOLTAGE_LIMIT_MV ||
        c.zero_request>1U || !isfinite(c.pitch_zero_deg) || fabsf(c.pitch_zero_deg)>180 ||
        !isfinite(c.pitch_rate_bias_rad_s) || !isfinite(c.pitch_deadband_deg) ||
        c.pitch_deadband_deg<0 || c.pitch_deadband_deg>5 || !isfinite(c.rate_deadband_rad_s) ||
        c.rate_deadband_rad_s<0 || c.rate_deadband_rad_s>0.1f) goto stop;
    status = 2U;
    if (!state->imu_valid || !state->period_ms || state->period_ms > 10U) goto stop;
    /* Wheel response test: virtual legs stay vertical relative to the body.
     * Ignore joint geometry, wheel odometry and leg swing torque completely. */
    pitch_error=state->body_pitch_rad/DEG_TO_RAD-c.pitch_zero_deg;
    rate_error=state->body_pitch_rate_rad_s-c.pitch_rate_bias_rad_s;
    /* Continuous deadbands: remove the threshold, avoiding an output step at
     * their boundary. This applies to the wheel response test only. */
    x[0]=(pitch_error-clamp_symmetric(pitch_error,c.pitch_deadband_deg))*DEG_TO_RAD;
    x[1]=rate_error-clamp_symmetric(rate_error,c.rate_deadband_rad_s);
    x[4] = -x[0]; x[5] = -x[1];
    status = 3U;
    if (!lqr_control(c.leg_length_m,x,reference,u)) goto stop;
    u[0] *= c.scale;
    centered=fabsf(pitch_error)<=c.pitch_deadband_deg && fabsf(rate_error)<=c.rate_deadband_rad_s;
    if (centered) wl_wheel_output_clear();
    else {
        /* Restore compensation smoothly outside the center, so a spinning
         * wheel does not introduce a voltage step at the deadband boundary. */
        float blend=fminf(1.0f,fmaxf(fabsf(x[0])/fmaxf(c.pitch_deadband_deg*DEG_TO_RAD,0.002617994f),
                                    fabsf(x[1])/fmaxf(c.rate_deadband_rad_s,0.00872664626f)));
        if (!wl_wheel_output(state,u[0],c.wheel_limit_mv,blend,voltage)) goto stop;
        saturated = g_wheel_output.saturated;
    }
    status = 5U;
    if (!MOTOR_COMMAND_TX_ENABLED) goto stop;
    status = 1U; active = 1U;
    goto send;
stop:
    wl_wheel_output_clear();
    g_wheel_test.enable = 0U;
    g_wheel_test.zero_request=0U; zero_count=zero_elapsed=0U;
    if (active || c.enable) stops = 3U;
    active = 0U;
    u[0] = 0;
    saturated = 0U;
    for (unsigned i=0;i<8;++i) voltage[i]=0;
send:
    if(active) {
        shaft_torque_nm[WHEEL_LEFT_CAN_ID-1U]=g_wheel_output.applied_per_side_nm[0];
        shaft_torque_nm[WHEEL_RIGHT_CAN_ID-1U]=g_wheel_output.applied_per_side_nm[1];
        active_motor_mask=(1U<<(WHEEL_LEFT_CAN_ID-1U))|(1U<<(WHEEL_RIGHT_CAN_ID-1U));
    }
    if (MotorCommand_SendOutputs(voltage,shaft_torque_nm,active_motor_mask)!=2U && MOTOR_COMMAND_TX_ENABLED) {
        status=4U; g_wheel_test.enable=0U; g_wheel_test.zero_request=0U;
        zero_count=zero_elapsed=0U; active=0U; stops=3U;
        u[0]=0; saturated=0U; wl_wheel_output_clear();
        for (unsigned i=0;i<8;++i) voltage[i]=0;
    } else if (stops) --stops;
    if (status || c.enable || c.zero_request || g_wheel_test.status==1U ||
        g_wheel_test.status==6U) g_wheel_test.status=status;
    g_wheel_test.torque_nm=u[0];
    g_wheel_test.centered=centered;
    g_wheel_test.pitch_error_deg=pitch_error;
    g_wheel_test.pitch_rate_error_rad_s=rate_error;
    g_wheel_test.saturated=saturated;
    for (unsigned i=0;i<6;++i) g_wheel_test.state[i]=x[i];
    for (unsigned i=0;i<8;++i) g_wheel_test.voltage_mv[i]=voltage[i];
    return 1U;
}


#if ROBOT_LEG_PD_TEST_SIDE >= 0
/* Isolate the actual angle-PD/J^T/voltage path. No support, sync, LQR or
 * wheel owner can run in this image, including through Watch enables. */
void wl_leg_pd_test_update(const WheelLegDebug *state)
{
    static uint32_t active, started_ms;
    const unsigned side=ROBOT_LEG_PD_TEST_SIDE;
    g_wheel_test.enable=g_wheel_test.zero_request=0U;
    g_balance.enable=0U;
    /* Advertise the disabled components accurately in this profile's log. */
    g_balance.wheel_scale=g_balance.leg_scale=g_balance.back_emf_ratio=0;
    wl_balance_update(state,0U);
    g_dual_hold.position_kp=g_dual_hold.speed_kp=g_dual_hold.speed_ki=0;
    g_dual_hold.feedforward_target_n=g_dual_hold.overlength_kp_n_per_m=0;
    g_dual_hold.sync_ratio=0;
    g_dual_hold.load_enable=0U;
    g_dual_hold.back_emf_ratio=0;
    g_dual_hold.angle_reference_mode=LEG_ANGLE_NEUTRAL;
    g_dual_hold.angle_target_rad=1.5707963267948966f;
    g_dual_hold.angle_reference_rate_rad_s=LEG_PD_TEST_REFERENCE_RATE_RAD_S;
    g_dual_hold.angle_kp_nm_per_rad=LEG_PD_TEST_ANGLE_KP_NM_PER_RAD;
    g_dual_hold.angle_kd_nm_s_per_rad=LEG_PD_TEST_ANGLE_KD_NM_S_PER_RAD;
    g_dual_hold.angle_limit_nm=LEG_PD_TEST_ANGLE_LIMIT_NM;
    g_dual_hold.voltage_limit_mv=LEG_PD_TEST_VOLTAGE_LIMIT_MV;
#if ROBOT_LEG_VOLTAGE_PROBE
    g_dual_hold.angle_kp_nm_per_rad=g_dual_hold.angle_kd_nm_s_per_rad=0;
    g_dual_hold.angle_limit_nm=LEG_VOLTAGE_PROBE_MAX_TP_NM;
    g_dual_hold.voltage_limit_mv=LEG_VOLTAGE_PROBE_PEAK_MV;
    const uint32_t duration_ms=LEG_VOLTAGE_PROBE_DURATION_MS;
#else
    const uint32_t duration_ms=3000U;
#endif
    if (g_robot_control.enable && !g_robot_control.feedback_only) {
        float error=state->leg[side].angle-1.5707963267948966f;
#if ROBOT_LEG_VOLTAGE_PROBE
        float speed_limit=active?LEG_VOLTAGE_PROBE_RUNNING_SPEED_RAD_S:1.0f;
#else
        float speed_limit=1.0f;
#endif
        unsigned valid=state->leg_valid[0] && state->leg_valid[1] &&
            state->period_ms && state->period_ms<=10U &&
            isfinite(error) && fabsf(error)<=(active?20.0f:15.0f)*DEG_TO_RAD &&
            isfinite(state->angle_speed_rad_s[side]) &&
            fabsf(state->angle_speed_rad_s[side])<=speed_limit;
        for (unsigned i=0;i<2;++i)
            valid &= state->leg[i].length>=LQR_LEG_MIN_M &&
                     state->leg[i].length<=LQR_LEG_MAX_M;
#if ROBOT_LEG_VOLTAGE_PROBE
        /* Choose direction once from the initial neutral error. This
         * fixed-direction, operator-stopped probe may cross90degrees;
         * keep the running pose envelope and hard2second timeout. */
        if(!active && fabsf(error)<2.0f*DEG_TO_RAD) valid=0;
#endif
        if (!valid || (active && (uint32_t)(state->tick_ms-started_ms)>=duration_ms)) {
            if (!valid) wl_robot_control_record_fault(state,2U);
            wl_robot_control_stop(valid?0U:2U);
        } else {
            if (!active) {
                started_ms=state->tick_ms;
#if ROBOT_LEG_VOLTAGE_PROBE
                wl_leg_voltage_probe_direction=error<0?1.0f:-1.0f;
#endif
            }
            active=1U;
        }
    }
    g_dual_hold.enable=g_robot_control.enable && !g_robot_control.feedback_only;
    wl_dual_hold(state,0U);
    if (g_dual_hold.enable && g_dual_hold.status==1U) g_robot_control.status=1U;
    else {
        if (g_robot_control.enable) {
            uint32_t status=g_dual_hold.status;
            wl_robot_control_record_fault(state,status);
            wl_robot_control_stop(status);
            wl_dual_hold(state,0U);
        }
        active=0U;
#if ROBOT_LEG_VOLTAGE_PROBE
        wl_leg_voltage_probe_direction=0;
#endif
    }
}
#endif

#if defined(MOTOR_FOC_GROUP_BENCH) && MOTOR_FOC_GROUP_BENCH
/* Explicit SWD start. This profile never runs the posture/drive controllers. */
volatile uint32_t g_group_bench_arm, g_group_bench_ready, g_group_bench_elapsed_ms;
static uint32_t group_bench_start_ms;
static bool group_bench_running;

void wl_group_bench_step(void)
{
    static const float zero_torque[8]={0.0f};
    const uint32_t now=HAL_GetTick();
    uint32_t ready=0U;
    for(unsigned slot=0;slot<8U;++slot) if(MOTOR_FOC_NODE_MASK & (1U<<slot)) {
        const volatile MotorFocNode *node=&g_motor_foc.node[slot];
        MotorFeedback feedback;
        const uint32_t feedback_ms = g_motor_foc_group_stats[slot].last_ms;
        if(node->session_ready && node->limit_verified && node->voltage_verified &&
           node->slew_verified && node->remote_iq_slew_a_per_s==0.0f &&
           MotorFoc_GetFeedback((uint8_t)(slot+1U),&feedback) &&
           g_motor_foc_group_stats[slot].received &&
           HAL_GetTick()-feedback_ms<=MOTOR_FOC_FAST_TIMEOUT_MS)
            ready|=1U<<slot;
    }
    g_group_bench_ready=ready;
    if(ready!=MOTOR_FOC_NODE_MASK) g_group_bench_arm=0U;
    if(g_group_bench_arm==1U && ready==MOTOR_FOC_NODE_MASK) {
        if(!group_bench_running) {
            group_bench_running=true;
            group_bench_start_ms=now;
        }
        g_group_bench_elapsed_ms=now-group_bench_start_ms;
        if(g_group_bench_elapsed_ms<10000U &&
           MotorFoc_Service(zero_torque,MOTOR_FOC_NODE_MASK)) return;
    }
    if(group_bench_running) {
        group_bench_running=false;
        g_group_bench_arm=0U;
        MotorFoc_StopAll();
    } else {
        (void)MotorFoc_Service(NULL,0U);
    }
}
#endif

