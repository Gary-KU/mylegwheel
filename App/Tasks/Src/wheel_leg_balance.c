/* Balance LQR controller, parking adaptation, motion reference & yaw PI. */
#include "wheel_leg_internal.h"
#include "leg_height_control.h"
#include "lqr_startup_record.h"
#include "can_task.h"
#include "joint_calibration.h"
#include "lqr_k.h"
#include "motor_command.h"
#include "sbus_receiver.h"
#include "main.h"
#include <float.h>
#include <math.h>
#include <stddef.h>
#if ROBOT_NATIVE_LQR
#include "balance_bias_observer.h"
#include "balance_equilibrium.h"
#include "balance_motion_reference.h"
#include "balance_servo_gains.h"
#include "balance_parking_gains.h"
static BalanceBiasState balance_bias;
static BalanceMotionReferenceState balance_motion_reference;
static float balance_bias_applied_phi;
static uint32_t balance_bias_quiet_ms;
#endif

volatile BalanceBiasDebug g_balance_bias={
    .enable=ROBOT_NATIVE_LQR ? BALANCE_DEFAULT_GRAVITY_BIAS_ENABLE : 0U,
    .shadow_enable=1U};
volatile BalanceParkingIntegralDebug g_balance_parking_integral={
    .enable=ROBOT_NATIVE_LQR ? BALANCE_NATIVE_PARKING_INTEGRAL_ENABLE : 0U};
volatile BalanceMotionReferenceDebug g_balance_motion_reference={
    .enable=ROBOT_NATIVE_LQR ? BALANCE_MOTION_REFERENCE_ENABLE : 0U};
volatile BalanceServoDebug g_balance_servo={
    .enable=ROBOT_NATIVE_LQR ? BALANCE_NATIVE_SERVO_ENABLE : 0U};
volatile float g_balance_equilibrium_theta_rad,g_balance_equilibrium_tp_nm;


static float balance_pitch_trim;
#if ROBOT_NATIVE_LQR
static float native_startup_theta_reference;
static uint32_t balance_startup_parking;
static float balance_startup_rollback_s;
#if BALANCE_WHEEL_DOB_ENABLE
static float wheel_dob_z_nm[2];
volatile float g_balance_wheel_dob_nm;
volatile float g_balance_wheel_dob_side_nm[2];
#endif
static unsigned neutral_damping_quiet_ms, neutral_post_brake_ms;
static unsigned neutral_reached_stop_band;
static unsigned neutral_anchor_locked, neutral_coast_ms;
static float neutral_anchor_m;
static int neutral_stop_direction;
static float fast_neutral_brake_blend;
#endif
static float balance_parking_lean, balance_parking_speed;
static float balance_parking_position_lean;
static float balance_motion_lean;
static uint32_t balance_parking_settle_ms;
static uint32_t balance_motion_stall_ms;
static float balance_motion_damping;
static uint32_t balance_drive_running, balance_braking, balance_stop_settle_ms, balance_startup_recovery;
static uint32_t motion_yaw_braking;
#if ROBOT_NATIVE_LQR
static uint32_t motion_quiet_since_ms, motion_quiet_tracking;
#else
static uint32_t motion_neutral_ms, motion_armed;
#endif
static float motion_turn_applied;
static uint32_t balance_active, balance_position_locked;
static float balance_origin;

volatile BalanceDebug g_balance = {
    .wheel_scale = BALANCE_DEFAULT_WHEEL_SCALE,
    .leg_scale = BALANCE_DEFAULT_LEG_SCALE,
    .leg_hold_ratio = BALANCE_DEFAULT_LEG_HOLD_RATIO,
    .wheel_limit_mv = BALANCE_DEFAULT_WHEEL_LIMIT_MV,
    .wheel_rate_scale = BALANCE_DEFAULT_WHEEL_RATE_SCALE,
    .pitch_trim_deg = BALANCE_DEFAULT_PITCH_TRIM_DEG,
#if ROBOT_NATIVE_LQR
    .parking_lean_enable = BALANCE_NATIVE_DRIFT_COMPENSATION_ENABLE,
    .parking_lean_gain_rad_per_m = BALANCE_DEFAULT_PARKING_LEAN_GAIN_RAD_M,
#endif
#if !ROBOT_NATIVE_LQR
    .back_emf_ratio = BALANCE_DEFAULT_BACK_EMF_RATIO,
    .startup_wheel_damping_nm_s_per_rad = ROBOT_STARTUP_WHEEL_DAMPING_NM_S_PER_RAD,
    .startup_wheel_limit_nm = ROBOT_STARTUP_WHEEL_TORQUE_LIMIT_NM,
    .position_window_m = BALANCE_DEFAULT_POSITION_WINDOW_M,
    .parking_correction_limit_m = BALANCE_DEFAULT_PARKING_CORRECTION_M,
    .parking_damping_gain_nm_per_m_s = BALANCE_DEFAULT_PARKING_DAMPING_NM_PER_M_S,
    .parking_lean_enable = BALANCE_DEFAULT_PARKING_LEAN_ENABLE,
    .parking_lean_gain_rad_per_m = BALANCE_DEFAULT_PARKING_LEAN_GAIN_RAD_M
#endif
};

void wl_balance_reference_clear(void)
{
#if ROBOT_NATIVE_LQR
    BalanceBias_ResetMotion(&balance_bias);
    neutral_damping_quiet_ms=0U;
    BalanceMotionReference_Reset(&balance_motion_reference);
    g_balance_motion_reference.phase=0U;
    g_balance_motion_reference.velocity_m_s=g_balance_motion_reference.goal_m=0;
    g_balance_motion_reference.quiet_s=0;
    g_balance_servo.active=g_balance_servo.learning=g_balance_servo.gate_mask=0U;
    g_balance_servo.blend=g_balance_servo.integral_m_s=0;
    g_balance_servo.parking_blend=0;
    g_balance_servo.wheel_integral_nm=g_balance_servo.leg_integral_nm=0;
    balance_bias_applied_phi=0;
    balance_bias_quiet_ms=0U;
    g_balance_bias.applied_offset_m=g_balance_bias.applied_phi_rad=0;
    g_balance_bias.gate_mask=g_balance_bias.confidence_ms=0U;
    native_startup_theta_reference=0;
    balance_startup_parking=0;
    balance_startup_rollback_s=0;
    neutral_post_brake_ms=0U;
    neutral_reached_stop_band=0U;
    neutral_anchor_locked=0U;
    neutral_coast_ms=0U;
    neutral_anchor_m=0.0f;
    neutral_stop_direction=0;
    fast_neutral_brake_blend=0.0f;
#if BALANCE_WHEEL_DOB_ENABLE
    wheel_dob_z_nm[0]=wheel_dob_z_nm[1]=0.0f;
    g_balance_wheel_dob_side_nm[0]=g_balance_wheel_dob_side_nm[1]=0.0f;
    g_balance_wheel_dob_nm=0.0f;
#endif
    g_balance_parking_integral.correction_m=0;
    g_balance_parking_integral.learning=g_balance_parking_integral.gate_mask=0U;
    g_balance_parking_integral.settle_ms=0U;
    if(g_balance_bias.reset_request && !g_robot_control.enable) {
        balance_bias=(BalanceBiasState){0};g_balance_bias.reset_request=0U;
    }
    g_balance_bias.learning=0U;
#endif
    balance_drive_running=balance_braking=balance_stop_settle_ms=0U;
    g_balance.motion_braking=0;balance_startup_recovery=0;g_balance.startup_recovery=0;
    balance_pitch_trim=0;
    g_leg_angle_integral_nm[0]=g_leg_angle_integral_nm[1]=0;
    balance_parking_lean=balance_parking_speed=0;
    balance_parking_position_lean=0;
    balance_parking_settle_ms=0;
    balance_motion_stall_ms=0;balance_motion_damping=0;
    g_balance.motion_speed_error_m_s=g_balance.motion_damping_torque_nm=0;
    g_balance.motion_damping_active=g_balance.motion_lean_learning=g_balance.motion_stall_hold=0U;
    g_balance.parking_lean_rad=g_balance.parking_lean_filtered_speed_m_s=0;
    balance_motion_lean=0;g_balance.motion_lean_rad=0;
    g_balance.parking_lean_learning=0U;
    balance_active=balance_position_locked=0;
    balance_origin=0;
    g_balance_equilibrium_theta_rad=g_balance_equilibrium_tp_nm=0;
    g_balance.pitch_trim_applied_deg=0;
    g_balance.position_locked=0U;
    g_balance.parking_target_m=g_balance.parking_error_m=0;
    g_balance.parking_damping_torque_nm=0;g_balance.parking_damping_active=0U;
}


volatile RobotMotionDebug g_robot_motion = {
    .config={.enable=ROBOT_MOTION_DEFAULT_ENABLE,
        .max_forward_m_s=ROBOT_MOTION_DEFAULT_FORWARD_M_S,
        .max_turn_rad_s=ROBOT_MOTION_DEFAULT_YAW_RAD_S,
        .acceleration_m_s2=ROBOT_MOTION_DEFAULT_ACCEL_M_S2,
        .turn_acceleration_rad_s2=ROBOT_MOTION_DEFAULT_YAW_ACCEL_RAD_S2},
    .yaw_enable=ROBOT_MOTION_DEFAULT_YAW_ENABLE,
    .yaw_feedback_direction=ROBOT_MOTION_YAW_FEEDBACK_DIRECTION,
    .yaw_kp_nm_per_rad_s=ROBOT_MOTION_YAW_KP_NM_PER_RAD_S,
    .yaw_torque_limit_nm=ROBOT_MOTION_YAW_TORQUE_LIMIT_NM,
    .yaw_torque_rate_nm_s=ROBOT_MOTION_YAW_TORQUE_RATE_NM_S
};


WheelLegMotionInputTrace wl_motion_input_trace;
unsigned wl_remote_leg_neutral_ms;
unsigned wl_remote_leg_extending;
float wl_remote_leg_target_m;
float wl_remote_leg_hold_m;
volatile uint16_t g_robot_raw_ch4 = UINT16_MAX;

void wl_motion_clear(RobotMotionStatus status)
{
    wl_remote_leg_extending=0;
    const RobotMotionCommand zero={.status=status};
    g_robot_motion.command=zero;
    g_robot_motion.neutral_ready=g_robot_motion.translating=g_robot_motion.yaw_active=0U;
    g_robot_motion.measured_yaw_rate_rad_s=g_robot_motion.yaw_error_rad_s=0;
    g_robot_motion.filtered_yaw_rate_rad_s=0;
    g_robot_motion.yaw_integral_nm=0;g_robot_motion.yaw_integral_blocked=0U;
    g_robot_motion.differential_requested_nm=g_robot_motion.differential_applied_nm=0;
    g_robot_motion.input_neutral=g_robot_motion.startup_quiet_ms=g_robot_motion.drive_released=0U;
#if ROBOT_NATIVE_LQR
    motion_quiet_tracking=0U;
#else
    motion_neutral_ms=motion_armed=0U;
#endif
    motion_yaw_braking=0U;motion_turn_applied=0;
}

/* Count neutral during startup. Only BALANCE may change the target. */
static void remote_leg_update(const WheelLegDebug *state, float axis, unsigned normal_balance)
{
    wl_remote_leg_extending=0;
    if (!state->leg_valid[0] || !state->leg_valid[1] || state->period_ms>10U ||
        !isfinite(axis) || fabsf(axis)>1.0f) {
        wl_remote_leg_neutral_ms=0;
        return;
    }
    const float base=g_dual_hold.target_m;
    const float split=remainderf(state->leg[0].angle-state->leg[1].angle,6.28318530718f);
    const unsigned separated=!isfinite(split) || fabsf(split)>=LEG_REMOTE_MAX_ANGLE_SPLIT_RAD;
    float step=LEG_REMOTE_TARGET_RATE_M_S*state->period_ms*.001f;
    if (normal_balance && (separated || wl_remote_leg_hold_m>0)) {
        wl_remote_leg_neutral_ms=0;
        /* Retain achieved extension. Remove only the untracked portion of a
         * raised target, at the usual rate, before allowing a new command. */
        if (wl_remote_leg_hold_m==0 && wl_remote_leg_target_m>base &&
            base>=LEG_REMOTE_TARGET_MIN_M && base<=LEG_REMOTE_TARGET_MAX_M) {
            float reached=fminf(state->leg[0].length,state->leg[1].length)+
                g_dual_hold.length_error_deadband_m;
            wl_remote_leg_hold_m=fminf(wl_remote_leg_target_m,fmaxf(base,reached));
        }
        if (wl_remote_leg_hold_m>0) {
            wl_remote_leg_target_m=fmaxf(wl_remote_leg_hold_m,wl_remote_leg_target_m-step);
            if (!separated && wl_remote_leg_target_m==wl_remote_leg_hold_m) wl_remote_leg_hold_m=0;
        }
        return;
    }
    if (wl_remote_leg_neutral_ms<ROBOT_MOTION_NEUTRAL_MS) {
        wl_remote_leg_neutral_ms=axis==0 ? wl_remote_leg_neutral_ms+state->period_ms : 0;
        return;
    }
    if (!normal_balance || axis==0) return;
    float target=wl_remote_leg_target_m>0 ? wl_remote_leg_target_m : base;
    if (!(target>=LEG_REMOTE_TARGET_MIN_M && target<=LEG_REMOTE_TARGET_MAX_M)) return;
    wl_remote_leg_extending=axis>0;
    if (wl_remote_leg_extending) step*=leg_height_extension_scale(split);
    wl_remote_leg_target_m=fmaxf(LEG_REMOTE_TARGET_MIN_M,fminf(LEG_REMOTE_TARGET_MAX_M,target+axis*step));
}

#if ROBOT_NATIVE_LQR
static unsigned motion_wheels_within_speed(const WheelLegDebug *state, float speed_m_s)
{
    return state->wheel_valid[0] && state->wheel_valid[1] &&
        fabsf(state->wheel_speed_rad_s[0])*WHEEL_RADIUS_M<=speed_m_s &&
        fabsf(state->wheel_speed_rad_s[1])*WHEEL_RADIUS_M<=speed_m_s;
}

unsigned wl_motion_wheels_stopped(const WheelLegDebug *state)
{
    return motion_wheels_within_speed(state,BALANCE_MOTION_STOP_SPEED_M_S);
}
#endif

void wl_motion_update(const WheelLegDebug *state)
{
    const RobotMotionDebug c=g_robot_motion;
    SbusSticks sticks={0};
    (void)SBUS_GetSticks(&sticks);
    /* An SBUS frame can arrive after the observer stamps this control cycle.
     * Check its freshness against a tick sampled after acquiring that frame. */
    const uint32_t input_now_ms=HAL_GetTick();
    RobotMotionPermission permission={
        g_robot_control.remote_enable==1U,
        g_robot_control.remote_switch_on!=0U,
        g_robot_control.enable && g_robot_control.status==1U &&
            g_balance.enable && g_balance.wheel_scale>0 && g_balance.leg_scale>0 &&
            !g_wheel_test.enable && !g_robot_control.feedback_only && !g_lqr_record.storage_busy &&
            state->imu_valid,
        g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE
    };
    wl_motion_input_trace.raw_ch2=sticks.valid ? sticks.raw_ch2 : UINT16_MAX;
    g_robot_raw_ch4=sticks.valid ? sticks.raw_ch4 : UINT16_MAX;
    wl_motion_input_trace.normalized_forward=sticks.valid ? sticks.forward : NAN;
    wl_motion_input_trace.source_frame_count=sticks.frame_count;
    wl_motion_input_trace.age_ms=sticks.frame_count ?
        (uint32_t)(input_now_ms-sticks.received_ms) : UINT32_MAX;
    wl_motion_input_trace.flags=(sticks.valid?WHEEL_TRACE_INPUT_VALID:0U) |
        (sticks.calibrated?WHEEL_TRACE_INPUT_CALIBRATED:0U) |
        (permission.remote_enabled?WHEEL_TRACE_REMOTE_ENABLED:0U) |
        (permission.ch5_on?WHEEL_TRACE_CH5_ON:0U) |
        (permission.controller_on?WHEEL_TRACE_CONTROLLER_ON:0U) |
        (permission.normal_balance?WHEEL_TRACE_NORMAL_BALANCE:0U);
    if(c.yaw_enable>1U || (c.yaw_feedback_direction!=1 && c.yaw_feedback_direction!=-1) ||
       !isfinite(c.yaw_kp_nm_per_rad_s) || c.yaw_kp_nm_per_rad_s<0 || c.yaw_kp_nm_per_rad_s>ROBOT_MOTION_YAW_KP_NM_PER_RAD_S ||
       !isfinite(c.yaw_torque_limit_nm) || c.yaw_torque_limit_nm<0 || c.yaw_torque_limit_nm>ROBOT_MOTION_YAW_TORQUE_LIMIT_NM ||
       !isfinite(c.yaw_torque_rate_nm_s) || c.yaw_torque_rate_nm_s<=0 || c.yaw_torque_rate_nm_s>ROBOT_MOTION_YAW_TORQUE_RATE_NM_S) {
        wl_remote_leg_neutral_ms=0;
        wl_motion_clear(ROBOT_MOTION_BAD_PARAMETERS);return;
    }
    RobotMotionCommand next=c.command;
    RobotMotion_Update(&c.config,&sticks,&permission,input_now_ms,state->period_ms,&next);
    /* NOT_READY follows input validation. If all permissions except the
     * phase are present, CH4 may complete its neutral dwell during startup. */
    unsigned height_prearm=next.status==ROBOT_MOTION_NOT_READY && !permission.normal_balance &&
        permission.remote_enabled && permission.ch5_on && permission.controller_on;
    if (ROBOT_NATIVE_LQR && LEG_REMOTE_TARGET_ENABLE &&
        (next.status==ROBOT_MOTION_TARGET_READY || height_prearm))
        remote_leg_update(state,sticks.auxiliary,permission.normal_balance);
    else wl_remote_leg_neutral_ms=0;
    if(next.status!=ROBOT_MOTION_TARGET_READY) { wl_motion_clear(next.status);return; }
    const unsigned neutral=sticks.forward==0.0f && sticks.yaw==0.0f;
    g_robot_motion.input_neutral=neutral;
#if ROBOT_NATIVE_LQR
    if(!g_robot_motion.drive_released) {
        const unsigned timing_valid=state->period_ms>0U && state->period_ms<=10U;
        const unsigned wheels_quiet=timing_valid && wl_motion_wheels_stopped(state);
        /* Keep a completed dwell through small speed excursions. A larger
         * roll invalidates it, and actual launch still requires quiet wheels. */
        const unsigned retain_ready=g_robot_motion.neutral_ready && timing_valid &&
            motion_wheels_within_speed(state,ROBOT_MOTION_ARM_REVOKE_SPEED_M_S);
        if((!wheels_quiet && !retain_ready) || (!neutral && !g_robot_motion.neutral_ready)) {
            motion_quiet_tracking=0U;
            g_robot_motion.startup_quiet_ms=0U;
            g_robot_motion.neutral_ready=0U;
        } else if(neutral && wheels_quiet) {
            if(!motion_quiet_tracking) {
                motion_quiet_since_ms=state->tick_ms;
                motion_quiet_tracking=1U;
            }
            const uint32_t quiet_ms=state->tick_ms-motion_quiet_since_ms;
            g_robot_motion.neutral_ready=quiet_ms>=ROBOT_MOTION_NEUTRAL_MS;
            g_robot_motion.startup_quiet_ms=g_robot_motion.neutral_ready ?
                ROBOT_MOTION_NEUTRAL_MS : quiet_ms;
        } else if(!neutral && wheels_quiet && (next.requested_forward_m_s!=0.0f ||
                  (c.yaw_enable && next.requested_turn_rad_s!=0.0f))) {
            /* A deflection can open the gate only after a completed centered
             * dwell and with both wheels still quiet on this control cycle. */
            g_robot_motion.drive_released=1U;
        }
        if(!g_robot_motion.neutral_ready || (!neutral && !g_robot_motion.drive_released)) {
            g_robot_motion.command=(RobotMotionCommand){.status=ROBOT_MOTION_NOT_READY};
            return;
        }
    }
#else
    if(!motion_armed) {
        const unsigned can_arm=fabsf(sticks.forward)<=.05f && fabsf(sticks.yaw)<=.05f;
        if(can_arm) {
            motion_neutral_ms+=state->period_ms;
            if(motion_neutral_ms>=ROBOT_MOTION_NEUTRAL_MS) motion_armed=1U;
        } else motion_neutral_ms=0U;
        if(!motion_armed) {
            g_robot_motion.command=(RobotMotionCommand){.status=ROBOT_MOTION_NOT_READY};
            return;
        }
    }
    g_robot_motion.drive_released=motion_armed;
#endif
    /* Limit commanded yaw using both requested and measured translation.
     * Re-slew from the previous yaw target, never reset the forward ramp. */
    float travel=fmaxf(fabsf(next.requested_forward_m_s),
        fabsf(.5f*(state->state[0][3]+state->state[1][3])));
    float yaw_blend=clamp_symmetric(travel/.4f,1.0f);
    float yaw_limit=fminf(c.config.max_turn_rad_s,
        ROBOT_MOTION_DEFAULT_YAW_RAD_S-(ROBOT_MOTION_DEFAULT_YAW_RAD_S-.55f)*yaw_blend);
    next.requested_turn_rad_s=sticks.yaw*yaw_limit;
    next.turn_rad_s=c.command.turn_rad_s+clamp_symmetric(
        next.requested_turn_rad_s-c.command.turn_rad_s,
        c.config.turn_acceleration_rad_s2*state->period_ms*.001f);
    if(!c.yaw_enable) next.turn_rad_s=next.requested_turn_rad_s=0;
    g_robot_motion.command=next;g_robot_motion.neutral_ready=1U;
    g_robot_motion.translating=fabsf(next.forward_m_s)>1e-6f ||
                              fabsf(next.requested_forward_m_s)>1e-6f;
    float yaw=c.yaw_feedback_direction*state->gyro_rad_s[2];
    if(!isfinite(yaw)) { wl_remote_leg_neutral_ms=0;wl_motion_clear(ROBOT_MOTION_REMOTE_INVALID);return; }
    g_robot_motion.measured_yaw_rate_rad_s=yaw;
    float dt=state->period_ms*.001f;
    float filtered=c.filtered_yaw_rate_rad_s;
    if(!isfinite(filtered)) filtered=yaw;
    filtered+=dt/(ROBOT_MOTION_YAW_FILTER_S+dt)*(yaw-filtered);
    g_robot_motion.filtered_yaw_rate_rad_s=filtered;
    unsigned commanded=g_robot_motion.translating || fabsf(next.turn_rad_s)>1e-6f ||
                       fabsf(next.requested_turn_rad_s)>1e-6f;
    if(c.yaw_enable && commanded) motion_yaw_braking=1U;
    else if(fabsf(filtered)<=ROBOT_MOTION_YAW_RATE_DEADBAND_RAD_S) motion_yaw_braking=0U;
    /* Also reject uncommanded yaw after neutral arming, before any stick movement. */
    unsigned yaw_active=c.yaw_enable && (commanded || motion_yaw_braking ||
        fabsf(filtered)>ROBOT_MOTION_YAW_RATE_DEADBAND_RAD_S);
    float error=next.turn_rad_s-filtered;
    float shaped=fabsf(error)<=ROBOT_MOTION_YAW_RATE_DEADBAND_RAD_S ? 0 :
        error-copysignf(ROBOT_MOTION_YAW_RATE_DEADBAND_RAD_S,error);
    float integral=c.yaw_integral_nm;
    unsigned turn_requested=fabsf(next.requested_turn_rad_s)>1e-6f;
    unsigned released=fabsf(c.command.requested_turn_rad_s)>1e-6f && !turn_requested;
    unsigned reversed=next.requested_turn_rad_s*c.command.requested_turn_rad_s<0;
    /* Drop stored drive torque when the user releases/reverses or feedback
     * crosses the target. Slewing the final command keeps the change bounded. */
    if(!isfinite(integral) || !yaw_active || released || reversed ||
       (!turn_requested && !g_robot_motion.translating) || integral*shaped<0)
        integral=0;
    float proportional=c.yaw_kp_nm_per_rad_s*shaped;
    float total=proportional+integral;
    unsigned blocked=(total*shaped>0 && fabsf(total)>=c.yaw_torque_limit_nm) ||
        ((total-motion_turn_applied)*shaped>1e-8f &&
         fabsf(total-motion_turn_applied)>c.yaw_torque_rate_nm_s*dt) ||
        ((c.differential_requested_nm-c.differential_applied_nm)*shaped>1e-8f);
    /* 用上一周期实际分配的转向力矩做抗饱和：平衡输出占满余量时暂停积分。 */
    if(yaw_active && (turn_requested || g_robot_motion.translating) &&
       !released && !reversed && !blocked)
        integral=clamp_symmetric(integral+ROBOT_MOTION_YAW_KI_NM_PER_RAD*shaped*dt,
                                ROBOT_MOTION_YAW_INTEGRAL_LIMIT_NM);
    g_robot_motion.yaw_integral_nm=integral;
    g_robot_motion.yaw_integral_blocked=yaw_active && blocked;
    float request=yaw_active ? clamp_symmetric(proportional+integral,c.yaw_torque_limit_nm) : 0;
    if(!yaw_active) motion_turn_applied=0;
    else motion_turn_applied+=clamp_symmetric(request-motion_turn_applied,
                                              c.yaw_torque_rate_nm_s*state->period_ms*.001f);
    motion_turn_applied=clamp_symmetric(motion_turn_applied,c.yaw_torque_limit_nm);
    g_robot_motion.yaw_active=yaw_active;g_robot_motion.yaw_error_rad_s=yaw_active?error:0;
    g_robot_motion.differential_requested_nm=motion_turn_applied;
}


/* Validate Watch parameters separately from control calculations. */
#if !ROBOT_NATIVE_LQR
int wl_balance_parameters_valid(const BalanceDebug *config)
{
    const BalanceDebug *c = config;
    if (!isfinite(c->wheel_scale) || c->wheel_scale < 0 || c->wheel_scale > 1 ||
        !isfinite(c->wheel_rate_scale) || c->wheel_rate_scale < 0 || c->wheel_rate_scale > 1 ||
        !isfinite(c->leg_scale) || c->leg_scale < 0 || c->leg_scale > 1 ||
        !isfinite(c->leg_hold_ratio) || c->leg_hold_ratio < 0 || c->leg_hold_ratio > 1 ||
        !isfinite(c->wheel_limit_mv) || c->wheel_limit_mv <= 0 ||
        c->wheel_limit_mv > WHEEL_VOLTAGE_LIMIT_MV ||
        !isfinite(c->back_emf_ratio) || c->back_emf_ratio<0 || c->back_emf_ratio>1 ||
        !isfinite(c->startup_wheel_damping_nm_s_per_rad) || c->startup_wheel_damping_nm_s_per_rad<0 ||
        c->startup_wheel_damping_nm_s_per_rad>0.02f ||
        !isfinite(c->startup_wheel_limit_nm) || c->startup_wheel_limit_nm<0 ||
        c->startup_wheel_limit_nm>0.02f ||
        !isfinite(c->position_window_m) || c->position_window_m<0 || c->position_window_m>0.5f ||
        !isfinite(c->parking_correction_limit_m) || c->parking_correction_limit_m<0 ||
        c->parking_correction_limit_m>0.1f ||
        !isfinite(c->pitch_trim_deg) || fabsf(c->pitch_trim_deg)>10.0f ||
        !isfinite(c->parking_damping_gain_nm_per_m_s) || c->parking_damping_gain_nm_per_m_s<0 ||
        c->parking_damping_gain_nm_per_m_s>BALANCE_PARKING_DAMPING_MAX_GAIN ||
        c->parking_lean_enable>1U || !isfinite(c->parking_lean_gain_rad_per_m) ||
        c->parking_lean_gain_rad_per_m<0 ||
        c->parking_lean_gain_rad_per_m>BALANCE_PARKING_LEAN_MAX_GAIN_RAD_M) return 0;
    return 1;
}
#endif


#if ROBOT_NATIVE_LQR
static uint32_t measured_leg_pitch(const WheelLegDebug *state,float *mean_tp)
{
    float torque[4];*mean_tp=0;
    for(unsigned i=0;i<4;++i) {
        if(!MotorCommand_MeasuredTorqueNm((uint8_t)g_joint_calibration[i].motor_id,&torque[i]))return 0U;
        torque[i]*=g_joint_calibration[i].ratio;
    }
    for(unsigned side=0;side<2;++side) {
        const float *j=state->leg[side].jacobian;
        float det=j[0]*j[3]-j[1]*j[2];
        if(!isfinite(det) || fabsf(det)<1e-7f)return 0U;
        *mean_tp+=.5f*(j[0]*torque[2*side]-j[1]*torque[2*side+1])/det;
    }
    return isfinite(*mean_tp);
}
static float braking_pose_scale(const WheelLegDebug *state, const float x[6],
                                const float reference[6])
{
    const float leg_error=fmaxf(fabsf(state->leg[0].angle-1.5707963267948966f),
                                fabsf(state->leg[1].angle-1.5707963267948966f));
    const float pose_ratio=fmaxf(leg_error/BALANCE_NATIVE_BRAKE_LEG_GATE_RAD,
        fmaxf(fabsf(x[4]-reference[4])/BALANCE_PARKING_LEAN_POSE_RAD,
              fabsf(x[5])/BALANCE_PARKING_LEAN_BODY_RATE_RAD_S));
    return fmaxf(0.0f,fminf(1.0f,2.0f*(1.0f-pose_ratio)));
}

static float forward_neutral_braking_adjustment(const WheelLegDebug *state, const float x[6],
                                               const float reference[6], float wheel_nm)
{
    if(!state->imu_valid || !state->wheel_valid[0] || !state->wheel_valid[1])
        return 0.0f;
    const float slower_wheel=fminf(state->state[0][3],state->state[1][3]);
    const float overspeed=fminf(slower_wheel,x[3]-reference[3])-BALANCE_MOTION_STOP_SPEED_M_S;
    if(overspeed<=0.0f)
        return 0.0f;

    /* Take away forward drive during an accepted forward-to-neutral stop.
     * Leave stronger existing braking alone, and fade near the stop band. */
    const float available=fminf(BALANCE_FORWARD_BRAKE_LIMIT_NM,
                                BALANCE_FORWARD_BRAKE_GAIN_NM_PER_M_S*overspeed);
    const float target=fminf(BALANCE_FORWARD_BRAKE_TARGET_NM,0.2f*available);
    return -braking_pose_scale(state,x,reference)*fminf(available,fmaxf(0.0f,wheel_nm+target));
}

static float native_braking_adjustment(const WheelLegDebug *state, const float x[6],
                                       const float reference[6], float wheel_nm)
{
    const RobotMotionCommand command=g_robot_motion.command;
    const unsigned post_stop=balance_motion_reference.phase==BALANCE_MOTION_PARKED &&
        neutral_post_brake_ms &&
        fabsf(command.requested_forward_m_s)<=BALANCE_MOTION_REFERENCE_EPSILON_M_S;
    if(!wl_robot_control_active || g_robot_control.startup_phase!=ROBOT_STARTUP_BALANCE ||
       !g_balance_motion_reference.enable || command.status!=ROBOT_MOTION_TARGET_READY ||
       (balance_motion_reference.phase!=BALANCE_MOTION_BRAKING && !post_stop) ||
       fabsf(command.requested_turn_rad_s)>BALANCE_NATIVE_BRAKE_TURN_GATE_RAD_S ||
       fabsf(command.turn_rad_s)>BALANCE_NATIVE_BRAKE_TURN_GATE_RAD_S)
        return 0.0f;

    const float left=state->state[0][3], right=state->state[1][3];
    const float speed_error=x[3]-reference[3];
    if(!state->wheel_valid[0] || !state->wheel_valid[1] ||
       left*right<=0.0f || x[3]*speed_error<=0.0f || x[3]*wheel_nm<=0.0f)
        return 0.0f;

    const float pose_scale=braking_pose_scale(state,x,reference);
    const float rolling_error=fminf(fabsf(speed_error), fminf(fabsf(left),fabsf(right)));
    const float damping=BALANCE_NATIVE_BRAKE_DAMPING_NM_PER_M_S*
        fmaxf(0.0f,rolling_error-BALANCE_MOTION_STOP_SPEED_M_S);
    /* Leave at least half the coupled wheel command available for balance.
     * A command that already opposes wheel motion is left alone. */
    const float reduction=pose_scale*fminf(damping,
        fminf(BALANCE_NATIVE_BRAKE_DAMPING_MAX_NM,0.5f*fabsf(wheel_nm)));
    const float fade=post_stop ?
        fminf(1.0f,(float)neutral_post_brake_ms/BALANCE_NEUTRAL_POST_BRAKE_FADE_MS) : 1.0f;
    return -copysignf(fade*reduction,wheel_nm);
}

/* 共同矢状面控制：左右状态取均值，差动腿角误差交给后面的同步控制。
 * x = [theta, dtheta, travel, speed, phi, dphi]，单位为 rad、rad/s、m、m/s。
 * theta 是世界竖直方向的虚拟腿倾角；phi = -body_pitch，符号在 observer 中统一。
 * 输出 u[0] 为每侧共同轮矩 T，u[1] 为每侧共同虚拟腿摆矩 Tp，单位均为 N*m。
 * 两行 -K(x-reference) 必须一起保留；实际关节电流限幅在 VMC/CAN 适配层执行。 */
void wl_balance_update(const WheelLegDebug *state, uint32_t dual_active)
{
    const BalanceDebug c=g_balance;
    float x[6]={0}, reference[6]={0}, u[2]={0}, K[12]={0};
    float length=0, velocity=0, brake_adjustment=0;
    float integral_gain[2]={0};
    uint32_t status=0;
    uint32_t motion_braking=0U;
    unsigned neutral_settling=0U;
    float fast_park_transition=0.0f;
    if(!c.enable || !dual_active) goto publish_native;
    status=2U;
    if(!state->period_ms || state->period_ms>10U) goto publish_native;
    for(unsigned side=0;side<2;++side)
        if(!state->state_valid[side] || !state->lqr_valid[side]) goto publish_native;
    for(unsigned i=0;i<6;++i) x[i]=.5f*state->state[0][i]+.5f*state->state[1][i];
    if(!balance_active) {
        /* 一次启动只捕获一次停车位置；后续被推走/自行滑动必须产生位置误差。
         * OFF、失联或故障会清掉 balance_active，下一次启动重新捕获。 */
        balance_origin=x[2];balance_position_locked=1U;
        balance_drive_running=0U;
        native_startup_theta_reference=wl_robot_control_active && g_robot_control.startup_enable ? x[0] : 0;
    }
    if(g_robot_motion.command.status==ROBOT_MOTION_TARGET_READY)
        velocity=g_robot_motion.command.forward_m_s;
    if(!isfinite(velocity) || g_balance_motion_reference.enable>1U ||
       g_balance_servo.enable>1U || !isfinite(g_balance_servo.integral_m_s) ||
       !isfinite(g_balance_servo.blend) || !isfinite(g_balance_servo.parking_blend) ||
       g_balance_servo.parking_blend<0 || g_balance_servo.parking_blend>1) {
        status=3U;goto publish_native;
    }
    unsigned driving=fabsf(velocity)>1e-6f;
    /* Driving retains the local integrated reference. Parking instead keeps
     * a true fixed goal: bounding the LQR input must not rewrite that goal.
     * Otherwise position_locked can remain true while the goal follows every
     * uncommanded displacement beyond5cm. */
    if(!g_balance_motion_reference.enable) {
        neutral_post_brake_ms=0U;
        neutral_stop_direction=0;
        fast_neutral_brake_blend=0.0f;
    }
    if(g_balance_motion_reference.enable) {
        const RobotMotionCommand command=g_robot_motion.command;
        const unsigned ready=command.status==ROBOT_MOTION_TARGET_READY;
        const float requested=ready ? command.requested_forward_m_s : 0.0f;
        const unsigned straight_neutral=ready &&
            fabsf(requested)<=BALANCE_MOTION_REFERENCE_EPSILON_M_S &&
            fabsf(command.requested_turn_rad_s)<.02f && fabsf(command.turn_rad_s)<.02f;
        const unsigned capture=ready && wl_robot_control_active &&
            g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE && g_robot_motion.neutral_ready;
        /* Arm capture on forward release even while yaw is still settling.
         * A residual turn can delay capture, but must never bypass it. */
        const unsigned capture_centered=capture && straight_neutral && command.requested_turn_rad_s==0;
        const float applied_pitch=balance_pitch_trim*DEG_TO_RAD-balance_bias_applied_phi;
        const unsigned settled_pose=state->imu_valid &&
            fabsf(state->body_pitch_rad-applied_pitch)<=BALANCE_NEUTRAL_CAPTURE_PITCH_RAD &&
            fabsf(x[5])<=BALANCE_NEUTRAL_CAPTURE_BODY_RATE_RAD_S;
        if(!capture_centered || !g_balance_servo.enable)
            fast_neutral_brake_blend=0.0f;
        else if(balance_motion_reference.phase!=BALANCE_MOTION_PARKED) {
            /* Retain the entry speed through the stop so the ramp cannot
             * steepen again as the measured speed falls. */
            const float speed=fmaxf(fabsf(x[3]),fabsf(balance_motion_reference.velocity_m_s));
            const float weight=(speed-BALANCE_FAST_NEUTRAL_BEGIN_M_S)/
                (BALANCE_FAST_NEUTRAL_FULL_M_S-BALANCE_FAST_NEUTRAL_BEGIN_M_S);
            fast_neutral_brake_blend=fmaxf(fast_neutral_brake_blend,fminf(1.0f,weight));
        }
        const float straight_brake_accel=BALANCE_MOTION_NEUTRAL_BRAKE_ACCELERATION_M_S2+
            fast_neutral_brake_blend*(BALANCE_FAST_NEUTRAL_BRAKE_ACCEL_M_S2-
                                     BALANCE_MOTION_NEUTRAL_BRAKE_ACCELERATION_M_S2);
        /* Change the parking point only after a genuine drive-to-neutral stop.
         * A mean speed near zero can hide opposing motion at the two wheels. */
        const BalanceMotionReferenceConfig mc={
            .max_speed_m_s=ROBOT_MOTION_DEFAULT_FORWARD_M_S,
            .acceleration_m_s2=BALANCE_MOTION_ACCELERATION_M_S2,
            .resume_acceleration_m_s2=BALANCE_MOTION_RESUME_ACCELERATION_M_S2,
            .brake_acceleration_m_s2=straight_neutral ? straight_brake_accel :
                BALANCE_MOTION_BRAKE_ACCELERATION_M_S2,
            .stop_speed_m_s=BALANCE_MOTION_STOP_SPEED_M_S,
            .stop_dwell_s=BALANCE_MOTION_STOP_DWELL_S,
            .tracking_window_m=ROBOT_MOTION_TRACK_WINDOW_M,
            .neutral_capture=capture,
            .neutral_settled=capture_centered && settled_pose && wl_motion_wheels_stopped(state),
            .neutral_stop_dwell_s=BALANCE_NEUTRAL_CAPTURE_DWELL_S};
        /* drive_sign is the permission to rejoin a roll, and may be cleared
         * during a reversal or overspeed. The stop keeps its entry direction. */
        if(!balance_motion_reference.neutral_capture_pending)
            neutral_stop_direction=0;
        if(!neutral_stop_direction && capture && BalanceMotionReference_Sign(requested)==0 &&
           balance_motion_reference.phase!=BALANCE_MOTION_PARKED) {
            const float entry_speed=fabsf(x[3])>BALANCE_MOTION_STOP_SPEED_M_S ?
                x[3] : balance_motion_reference.velocity_m_s;
            neutral_stop_direction=BalanceMotionReference_Sign(entry_speed);
        }
        BalanceMotionReferenceOutput mo;
        /* Rejected input clears velocity immediately, as RobotMotion_Update
         * promises. Preserve the true parking goal even during PREPARE. */
        if(!balance_motion_reference.initialized || !ready) {
            float previous_reference=balance_motion_reference.initialized ?
                balance_motion_reference.position_reference_m : balance_origin;
            BalanceMotionReference_Reset(&balance_motion_reference);
            balance_motion_reference.initialized=1U;
            balance_motion_reference.goal_m=balance_origin;
            balance_motion_reference.position_reference_m=previous_reference;
            balance_motion_reference.previous_position_m=x[2];
        }
        if(!BalanceMotionReference_Update(&balance_motion_reference,&mc,x[2],x[3],
                requested,velocity,state->period_ms*.001f,&mo)) {
            status=3U;goto publish_native;
        }
        velocity=mo.velocity_m_s;balance_origin=mo.goal_m;
        reference[2]=mo.position_reference_m;
        balance_position_locked=mo.position_locked;motion_braking=mo.braking;
        neutral_settling=mo.neutral_settling && capture_centered;
        if(!mo.neutral_settling) neutral_stop_direction=0;
        if(neutral_settling) {
            /* Remove the driving position error only while still coasting fast
             * in the entry direction. Once speed drops near rest, crosses zero,
             * or coasting times out, anchor reference[2] immediately so a small
             * pitch/COM bias cannot cause an open-loop runaway in phase=2. */
            const unsigned still_coasting=!neutral_anchor_locked &&
                neutral_stop_direction!=0 &&
                (float)neutral_stop_direction*x[3]>BALANCE_NEUTRAL_ANCHOR_SPEED_M_S &&
                neutral_coast_ms<BALANCE_NEUTRAL_COAST_TIMEOUT_MS;
            if(still_coasting) {
                neutral_coast_ms+=state->period_ms;
                reference[2]=x[2];
                balance_motion_reference.position_reference_m=x[2];
            } else {
                if(!neutral_anchor_locked) {
                    neutral_anchor_locked=1U;
                    neutral_anchor_m=x[2];
                }
                reference[2]=neutral_anchor_m;
                balance_motion_reference.position_reference_m=neutral_anchor_m;
            }
        } else {
            neutral_anchor_locked=0U;
            neutral_coast_ms=0U;
            neutral_anchor_m=0.0f;
        }
        /* A genuine moving neutral stop may rebound after the goal locks.
         * Keep the existing pose-gated attenuation through that transition. */
        if(neutral_settling && (neutral_post_brake_ms || fabsf(x[3])>BALANCE_MOTION_STOP_SPEED_M_S))
            neutral_post_brake_ms=BALANCE_NEUTRAL_POST_BRAKE_MS;
        else if(g_robot_control.startup_phase!=ROBOT_STARTUP_BALANCE || !straight_neutral ||
                balance_motion_reference.phase!=BALANCE_MOTION_PARKED ||
                neutral_post_brake_ms<=state->period_ms)
            neutral_post_brake_ms=0U;
        else neutral_post_brake_ms-=state->period_ms;
        if(balance_motion_reference.phase==BALANCE_MOTION_PARKED) {
            if(!neutral_post_brake_ms) fast_neutral_brake_blend=0.0f;
            fast_park_transition=fast_neutral_brake_blend*(float)neutral_post_brake_ms/
                BALANCE_NEUTRAL_POST_BRAKE_MS;
        }
        driving=fabsf(velocity)>1e-6f;
        g_balance_motion_reference.phase=balance_motion_reference.phase;
        g_balance_motion_reference.velocity_m_s=velocity;
        g_balance_motion_reference.goal_m=balance_origin;
        g_balance_motion_reference.quiet_s=balance_motion_reference.quiet_s;
    } else if(driving) {
        BalanceMotionReference_Reset(&balance_motion_reference);
        if(!balance_drive_running) balance_origin=x[2];
        balance_origin+=velocity*state->period_ms*.001f;
        balance_origin=x[2]+clamp_symmetric(balance_origin-x[2],ROBOT_MOTION_TRACK_WINDOW_M);
        balance_position_locked=0U;
    } else if(balance_drive_running) {
        /* Capture once as the slewed velocity request reaches zero. Measured
         * coasting after this frame changes the error, never the fixed goal. */
        balance_origin=x[2];balance_position_locked=1U;
    } else balance_position_locked=1U;
    balance_drive_running=driving;
    if(!neutral_settling || driving)
        neutral_reached_stop_band=0U;
    else if(wl_motion_wheels_stopped(state))
        neutral_reached_stop_band=1U;
    /* Switch the feedback near rest while the capture gate keeps qualifying
     * both wheel speeds and body attitude before it can move the goal. */
    if(!neutral_settling) neutral_damping_quiet_ms=0U;
    else if(neutral_damping_quiet_ms<BALANCE_NEUTRAL_DAMPING_DWELL_MS) {
        if(!driving && wl_motion_wheels_stopped(state))
            neutral_damping_quiet_ms+=state->period_ms;
        else neutral_damping_quiet_ms=0U;
    }
    const unsigned use_parking_damping=neutral_settling && neutral_damping_quiet_ms>=BALANCE_NEUTRAL_DAMPING_DWELL_MS;
    /* The governed servo uses the continuous reference above. Other modes
     * retain their original position windows and fixed-goal semantics. */
    float position_window=driving ? ROBOT_MOTION_TRACK_WINDOW_M :
        (g_balance_servo.enable ? BALANCE_SERVO_POSITION_WINDOW_M : BALANCE_NATIVE_PARKING_WINDOW_M);
    if(!g_balance_servo.enable || !g_balance_motion_reference.enable)
        reference[2]=g_balance_servo.enable && !driving ? balance_origin :
            x[2]+clamp_symmetric(balance_origin-x[2],position_window);
    reference[3]=velocity;
    length=.5f*(state->leg[0].length+state->leg[1].length);
    if(!isfinite(c.leg_scale) || c.leg_scale<0 || c.leg_scale>2.0f ||
       !isfinite(c.pitch_trim_deg) || fabsf(c.pitch_trim_deg)>BALANCE_NATIVE_PITCH_TRIM_LIMIT_DEG ||
       c.parking_lean_enable>1U || !isfinite(c.parking_lean_gain_rad_per_m) ||
       c.parking_lean_gain_rad_per_m<0 || c.parking_lean_gain_rad_per_m>BALANCE_PARKING_LEAN_MAX_GAIN_RAD_M ||
       g_balance_parking_integral.enable>1U) {
        status=3U;goto publish_native;
    }
    /* Qualify the initial pose at zero manual trim. Moving the equilibrium
     * during PREPARE can outrun a leg near the5deg readiness boundary before
     * its reference slew and250ms dwell complete. Full T/Tp remain active;
     * the configured trim starts at the original rate only after BALANCE. */
    if(wl_robot_control_active && g_robot_control.startup_enable &&
       g_robot_control.startup_phase!=ROBOT_STARTUP_BALANCE)
        balance_pitch_trim=0;
    else balance_pitch_trim+=clamp_symmetric(c.pitch_trim_deg-balance_pitch_trim,
        BALANCE_PITCH_TRIM_RATE_DEG_S*state->period_ms*.001f);
    float actual_tp=NAN;
    uint32_t measured=measured_leg_pitch(state,&actual_tp);
    /* 重力偏置估计依赖 Kt/方向/几何正确，actual_tp 是由 Iq
     * 推算的力矩，不是独立力传感器的测量；静止条件满足也不代表已完成标定。 */
    /* Coupled K feedback can remain active with a gravity offset. Only
     * integral correction competes with the bias observer's steady trim. */
    if((g_balance_servo.enable && g_balance_parking_integral.enable) ||
       (g_balance_servo.enable && BALANCE_NATIVE_POSITION_INTEGRAL_ENABLE && g_balance_bias.enable)) {
        status=3U;goto publish_native;
    }
    uint32_t estimator=g_balance_bias.enable==1U || g_balance_bias.shadow_enable==1U;
    uint32_t gates=estimator?1U:0U;
    if(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE) gates|=2U;
    if(balance_position_locked && fabsf(velocity)<.01f) gates|=4U;
    if(fabsf(state->body_pitch_rad)<.139626340f && fabsf(x[5])<.12f &&
       fabsf(x[0])<.174532925f && fabsf(x[1])<.15f && fabsf(x[3])<.04f &&
       wl_motion_wheels_stopped(state)) gates|=8U;
    if(fabsf(state->leg[0].angle-state->leg[1].angle)<.087266463f) gates|=16U;
    if(fabsf(g_dual_hold.feedforward_n-g_dual_hold.feedforward_target_n)<.05f) gates|=32U;
    if(!g_wheel_output.saturated && !g_wheel_output.torque_saturated && !g_joint_output.saturated) gates|=64U;
    if(measured) gates|=128U;
    if(g_robot_motion.command.status==ROBOT_MOTION_TARGET_READY && g_robot_motion.neutral_ready &&
       fabsf(g_robot_motion.command.forward_axis)<.05f && fabsf(g_robot_motion.command.turn_axis)<.05f &&
       fabsf(g_robot_motion.command.requested_forward_m_s)<.01f &&
       fabsf(g_robot_motion.command.requested_turn_rad_s)<.02f &&
       fabsf(g_robot_motion.command.turn_rad_s)<.02f) gates|=256U;
    if((gates&511U)==511U) {
        if(balance_bias_quiet_ms<1500U) balance_bias_quiet_ms+=state->period_ms;
    } else balance_bias_quiet_ms=0U;
    if(balance_bias_quiet_ms>=300U) gates|=512U;
    if(balance_bias_quiet_ms>=1500U) gates|=1024U;
    if(measured && estimator) {
        /* Learn the residual around the configured COM rather than counting
         * the same fixed gravity offset again in the adaptive correction. */
        const float nominal_tp=LQR_BODY_MASS_PER_SIDE_KG*LQR_GRAVITY_M_S2*BALANCE_NATIVE_COM_OFFSET_M;
        g_balance_bias.learning=BalanceBias_Update(&balance_bias,x,length,actual_tp-nominal_tp,
            state->period_ms*.001f,(gates&1023U)==1023U);
        if(balance_bias.initialized && fabsf(balance_bias.acceleration[0])<.5f &&
           fabsf(balance_bias.acceleration[1])<3 && fabsf(balance_bias.acceleration[2])<3) gates|=2048U;
        else {
            balance_bias_quiet_ms=0U;
            gates&=~(512U|1024U);
        }
        g_balance_bias.status=g_balance_bias.learning?1U:2U;
    } else {
        if(estimator) BalanceBias_ResetMotion(&balance_bias);
        else balance_bias=(BalanceBiasState){0};
        g_balance_bias.learning=0U;
        g_balance_bias.status=measured?0U:3U;
    }
    /* Keep observation and application separate. Motion, clipping, missing
     * feedback or lost confidence freezes BOTH estimate and application.
     * Boot enable never bypasses the quiet-data and confidence gates. */
    if(g_balance_bias.enable!=1U) balance_bias_applied_phi=0;
    else if(g_balance_bias.learning && (gates&4095U)==4095U && balance_bias.samples>=200U)
        balance_bias_applied_phi+=clamp_symmetric(balance_bias.phi_reference_rad-balance_bias_applied_phi,
            .004363323f*state->period_ms*.001f);
    float applied_offset=LQR_BODY_COM_HEIGHT_M*balance_bias_applied_phi;
    g_balance_bias.gate_mask=gates;
    g_balance_bias.confidence_ms=balance_bias_quiet_ms;
    g_balance_bias.applied_phi_rad=balance_bias_applied_phi;
    g_balance_bias.applied_offset_m=applied_offset;
    reference[4]=balance_bias_applied_phi-balance_pitch_trim*DEG_TO_RAD;
    float equilibrium_theta=0,equilibrium_tp=0;
    if(!BalanceEquilibrium_CalculateWithOffset(length,reference[4],
           BALANCE_NATIVE_COM_OFFSET_M+applied_offset,&equilibrium_theta,&equilibrium_tp)) {
        status=3U;goto publish_native;
    }
    g_balance_equilibrium_theta_rad=equilibrium_theta;
    g_balance_equilibrium_tp_nm=equilibrium_tp;
    if(wl_robot_control_active && g_robot_control.startup_enable) {
        /* 初值只捕获一次，随后独立移向模型一致的平衡倾角。
         * 非零机身配平时目标不再强制为0，避免固定停车点处仍有恒定重力残差。 */
        if(balance_active)
            native_startup_theta_reference+=clamp_symmetric(equilibrium_theta-native_startup_theta_reference,
                LEG_DEFAULT_ANGLE_REFERENCE_RATE_RAD_S*state->period_ms*.001f);
    } else native_startup_theta_reference=equilibrium_theta;
    reference[0]=native_startup_theta_reference;
    /* Use the original simple theta trim as a neutral release settles.
     * Position-to-lean assist starts once the parking goal is captured. */
    g_balance.parking_lean_learning=0U;
    unsigned lean_mode=BALANCE_NATIVE_DRIFT_COMPENSATION_ENABLE &&
        c.parking_lean_enable && c.parking_lean_gain_rad_per_m>0 &&
        c.position_window_m==0 && c.wheel_scale>0 && c.leg_scale>0 &&
        g_dual_hold.angle_reference_mode==LEG_ANGLE_NEUTRAL &&
        fabsf(g_dual_hold.angle_target_rad-1.57079632679f)<.0001f &&
        (!wl_robot_control_active || !g_robot_control.startup_enable || wl_robot_startup_phase==ROBOT_STARTUP_BALANCE) &&
        g_robot_motion.command.status==ROBOT_MOTION_TARGET_READY &&
        g_robot_motion.neutral_ready && !driving &&
        (neutral_settling || (!motion_braking && balance_position_locked));
    if(!lean_mode) {
        balance_parking_lean=balance_parking_speed=0;
        balance_parking_position_lean=0;
        balance_parking_settle_ms=0U;
    } else {
        float dt=state->period_ms*.001f;
        balance_parking_speed+=dt/(BALANCE_PARKING_LEAN_FILTER_S+dt)*(x[3]-balance_parking_speed);
        unsigned healthy=fabsf(x[3])<=BALANCE_NATIVE_DRIFT_MAX_SPEED_M_S &&
            fabsf(state->body_pitch_rad)<=BALANCE_PARKING_LEAN_POSE_RAD &&
            fabsf(x[5])<=BALANCE_PARKING_LEAN_BODY_RATE_RAD_S &&
            fabsf(state->leg[0].angle-state->leg[1].angle)<=BALANCE_PARKING_LEAN_POSE_RAD &&
            fabsf(g_robot_motion.command.requested_forward_m_s)<1e-6f &&
            fabsf(g_robot_motion.command.requested_turn_rad_s)<.02f &&
            fabsf(g_robot_motion.command.turn_rad_s)<.02f &&
            (!neutral_settling || motion_wheels_within_speed(state,BALANCE_NATIVE_DRIFT_MAX_SPEED_M_S)) &&
            !g_wheel_output.saturated && !g_wheel_output.torque_saturated && !g_joint_output.saturated;
        if(!healthy) balance_parking_settle_ms=0;
        else {
            if(balance_parking_settle_ms<BALANCE_PARKING_LEAN_SETTLE_MS)
                balance_parking_settle_ms+=state->period_ms;
            unsigned lean_dwell_ms=neutral_settling ? BALANCE_NEUTRAL_LEAN_SETTLE_MS : BALANCE_PARKING_LEAN_SETTLE_MS;
            if(balance_parking_settle_ms>=lean_dwell_ms) {
                float speed=continuous_deadband(balance_parking_speed,BALANCE_PARKING_LEAN_SPEED_DEADBAND_M_S);
                float rate=clamp_symmetric(-c.parking_lean_gain_rad_per_m*speed,BALANCE_PARKING_LEAN_RATE_RAD_S);
                balance_parking_lean=clamp_symmetric(balance_parking_lean+rate*dt,BALANCE_PARKING_LEAN_LIMIT_RAD);
                g_balance.parking_lean_learning=1U;
                /* Proportional position->lean assist: a small attitude bias
                 * lets gravity carry the robot toward the fixed goal. It adds
                 * no wheel torque, so static friction is not forced into slip;
                 * being proportional it also has no state to wind up, and it
                 * collapses as the error closes. Slew-limited so the parking
                 * lock never steps the reference. */
                if(BALANCE_PARKING_POSITION_LEAN_ENABLE && !neutral_settling) {
                    float position_error=continuous_deadband(x[2]-balance_origin,
                        BALANCE_PARKING_POSITION_LEAN_BAND_M);
                    float target=clamp_symmetric(
                        -BALANCE_PARKING_POSITION_LEAN_GAIN_RAD_M*position_error,
                        BALANCE_PARKING_POSITION_LEAN_LIMIT_RAD);
                    balance_parking_position_lean+=clamp_symmetric(
                        target-balance_parking_position_lean,
                        BALANCE_PARKING_POSITION_LEAN_RATE_RAD_S*dt);
                }
            }
        }
    }
    float parking_lean_total=clamp_symmetric(
        balance_parking_lean+balance_parking_position_lean,BALANCE_PARKING_LEAN_LIMIT_RAD);
    reference[0]+=parking_lean_total;
    g_balance_bias.samples=balance_bias.samples;
    g_balance_bias.estimated_offset_m=balance_bias.offset_m;
    g_balance_bias.phi_reference_rad=reference[4];
    g_balance_bias.body_pitch_target_deg=-reference[4]/DEG_TO_RAD;
    g_balance_bias.actual_pitch_torque_nm=measured?actual_tp:NAN;
    g_balance_bias.nominal_height_m=LQR_BODY_COM_HEIGHT_M;
    /* Finite-memory integration of the real parking error beyond the 30cm cap.
     * Adding one bounded error state to the existing position column keeps
     * both T and Tp coupled. It is not a standalone wheel-speed damper.
     * The trace stores this corrected reference and the unchanged true goal,
     * so correction = x-ref_x-clamp(x-goal,window) can be reconstructed. */
    uint32_t parking_gates=0U;
    if(g_balance_parking_integral.enable==1U && g_balance_bias.enable==0U) parking_gates|=1U;
    if(!wl_robot_control_active || !g_robot_control.startup_enable ||
       g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE) parking_gates|=2U;
    if(!driving && g_robot_motion.command.status==ROBOT_MOTION_TARGET_READY &&
       g_robot_motion.neutral_ready && fabsf(g_robot_motion.command.forward_axis)<.05f &&
       fabsf(g_robot_motion.command.turn_axis)<.05f &&
       fabsf(g_robot_motion.command.requested_forward_m_s)<.01f &&
       fabsf(g_robot_motion.command.requested_turn_rad_s)<.02f &&
       fabsf(g_robot_motion.command.turn_rad_s)<.02f) parking_gates|=4U;
    if(fabsf(x[3])<.35f && fabsf(x[1])<.35f && fabsf(x[5])<.35f &&
       fabsf(x[0]-reference[0])<.139626340f && fabsf(x[4])<.261799388f &&
       fabsf(x[4]-reference[4])<.174532925f &&
       fabsf(state->leg[0].angle-state->leg[1].angle)<.087266463f) parking_gates|=8U;
    if(fabsf(g_dual_hold.feedforward_n-g_dual_hold.feedforward_target_n)<.05f) parking_gates|=16U;
    if(!g_wheel_output.saturated && !g_wheel_output.torque_saturated &&
       !g_joint_output.saturated && !g_dual_hold.force_saturated[0] &&
       !g_dual_hold.force_saturated[1]) parking_gates|=32U;
    if(parking_gates==63U) {
        if(g_balance_parking_integral.settle_ms<BALANCE_NATIVE_PARKING_INTEGRAL_DWELL_MS)
            g_balance_parking_integral.settle_ms+=state->period_ms;
    } else g_balance_parking_integral.settle_ms=0U;
    g_balance_parking_integral.gate_mask=parking_gates;
    g_balance_parking_integral.learning=parking_gates==63U &&
        g_balance_parking_integral.settle_ms>=BALANCE_NATIVE_PARKING_INTEGRAL_DWELL_MS;
    if(g_balance_parking_integral.enable==0U) g_balance_parking_integral.correction_m=0;
    else if(g_balance_parking_integral.learning) {
        float dt=state->period_ms*.001f;
        float delta=(BALANCE_NATIVE_PARKING_INTEGRAL_GAIN_S*
            continuous_deadband(x[2]-balance_origin,BALANCE_NATIVE_PARKING_INTEGRAL_BAND_M)-
            BALANCE_NATIVE_PARKING_INTEGRAL_LEAK_S*g_balance_parking_integral.correction_m)*dt;
        g_balance_parking_integral.correction_m=clamp_symmetric(
            g_balance_parking_integral.correction_m+clamp_symmetric(delta,
                BALANCE_NATIVE_PARKING_INTEGRAL_RATE_M_S*dt),
            BALANCE_NATIVE_PARKING_INTEGRAL_LIMIT_M);
    }
    reference[2]-=g_balance_parking_integral.correction_m;
    if(!lqr_control_with_gain(length,x,reference,u,K)) goto publish_native;
    g_balance_servo.active=g_balance_servo.learning=g_balance_servo.gate_mask=0U;
    g_balance_servo.wheel_integral_nm=g_balance_servo.leg_integral_nm=0;
    unsigned established=!wl_robot_control_active || !g_robot_control.startup_enable ||
        g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE;
    /* Pose readiness still gates the transition to driving. Verified
     * backward motion of both wheels can begin parking feedback earlier.
     * Latch the coupled blend through the normal-balance neutral dwell. */
    const unsigned parking_available=g_balance_servo.enable && g_balance_motion_reference.enable;
    if(!parking_available || (established && g_robot_motion.command.status!=ROBOT_MOTION_NOT_READY))
        balance_startup_parking=0;
    if(!parking_available || established) {
        balance_startup_rollback_s=0;
    } else {
        /* Hold the confirmed dwell until the startup ends so braking does
         * not slow the blend again as soon as the wheels decelerate. */
        if(balance_startup_rollback_s<BALANCE_STARTUP_ROLLBACK_DWELL_S) {
            const unsigned rolling_back=state->wheel_valid[0] && state->wheel_valid[1] &&
                state->wheel_speed_rad_s[0]*WHEEL_LEFT_DIRECTION*WHEEL_RADIUS_M<-BALANCE_STARTUP_ROLLBACK_SPEED_M_S &&
                state->wheel_speed_rad_s[1]*WHEEL_RIGHT_DIRECTION*WHEEL_RADIUS_M<-BALANCE_STARTUP_ROLLBACK_SPEED_M_S;
            balance_startup_rollback_s=rolling_back ?
                fminf(balance_startup_rollback_s+state->period_ms*.001f,BALANCE_STARTUP_ROLLBACK_DWELL_S) : 0;
        }
        if((g_robot_control.startup_ready_mask&ROBOT_READY_POSE) ||
           balance_startup_rollback_s>=BALANCE_STARTUP_ROLLBACK_DWELL_S)
            balance_startup_parking=1U;
    }
    const unsigned startup_rollback=balance_startup_rollback_s>=BALANCE_STARTUP_ROLLBACK_DWELL_S;
    if(!g_balance_servo.enable) {
        g_balance_servo.blend=g_balance_servo.integral_m_s=0;
        g_balance_servo.parking_blend=0;
    } else if(established || balance_startup_parking) {
        float servo_gain[12];
        if(!BalanceServo_Gain(length,servo_gain,integral_gain)) {
            status=3U;goto publish_native;
        }
        /* Accepted forward-neutral intent starts the coupled parking blend
         * immediately, including while coasting, BRAKING or turning. The
         * governor still owns its velocity ramp, fixed goal and measured-stop
         * dwell before releasing a reversed direction. Use its neutral epsilon
         * so a small intentional forward speed keeps driving gains. Keep the
         * same physical integral state and blend both full K rows AND Ki;
         * no isolated wheel-speed torque is added. */
        const unsigned holding_for_first_drive=wl_robot_control_active &&
            g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE &&
            g_robot_control.remote_switch_on && !g_robot_motion.drive_released &&
            g_robot_motion.command.status==ROBOT_MOTION_NOT_READY;
        const unsigned neutral=holding_for_first_drive ||
            (g_robot_motion.command.status==ROBOT_MOTION_TARGET_READY &&
             g_robot_motion.neutral_ready &&
             fabsf(g_robot_motion.command.requested_forward_m_s)<=BALANCE_MOTION_REFERENCE_EPSILON_M_S);
        float target=(balance_startup_parking || neutral)?1.0f:0.0f;
        const float parking_blend_time=startup_rollback ?
            BALANCE_STARTUP_ROLLBACK_BLEND_S : BALANCE_PARKING_BLEND_S;
        g_balance_servo.parking_blend+=clamp_symmetric(target-g_balance_servo.parking_blend,
            state->period_ms*.001f/parking_blend_time);
        float parking_gain[12],parking_i[2];
        if(!BalanceParking_Gain(length,parking_gain,parking_i)) {
            status=3U;goto publish_native;
        }
        if(established && g_balance_motion_reference.enable && (balance_position_locked || neutral_settling) &&
           fabsf(reference[3])<=BALANCE_MOTION_REFERENCE_EPSILON_M_S) {
            /* At a moving crossing the coupled velocity term can carry
             * the chassis through the fixed goal. Taper only the parking
             * velocity column of both rows, leaving near-rest gains intact. */
            float near_goal=fmaxf(0,1.0f-fabsf(x[2]-balance_origin)/BALANCE_PARKING_CROSSING_WINDOW_M);
            float moving=fminf(1.0f,fabsf(x[3]-reference[3])/BALANCE_PARKING_CROSSING_FULL_SPEED_M_S);
            float rate_scale=1.0f-BALANCE_PARKING_CROSSING_RATE_REDUCTION*near_goal*moving;
            parking_gain[6]*=rate_scale;
            parking_gain[7]*=rate_scale;
        }
        if(established && neutral && (balance_position_locked || neutral_settling) &&
           g_balance_motion_reference.enable &&
           fabsf(reference[3])<=BALANCE_MOTION_REFERENCE_EPSILON_M_S &&
           fabsf(g_robot_motion.command.requested_turn_rad_s)<.02f &&
           fabsf(g_robot_motion.command.turn_rad_s)<.02f) {
            /* Retune the paired x/dx feedback only for armed neutral parking.
             * Keep the fixed goal and both attitude columns as designed. */
            for(unsigned i=4;i<8;++i) parking_gain[i]*=BALANCE_NATIVE_PARKING_TRANSLATION_SCALE;
            const float error=fabsf(x[2]-reference[2]);
            const float near_goal=fmaxf(0.0f,1.0f-error/BALANCE_PARKED_SPEED_TAPER_WINDOW_M);
            const float parked_reduction=balance_motion_reference.phase==BALANCE_MOTION_PARKED ||
                use_parking_damping ? BALANCE_PARKED_SPEED_TAPER_MAX_REDUCTION*near_goal : 0.0f;
            /* Keep the stronger taper through a fast settle, then blend back
             * to the exact parked gain while leaving the pitch columns intact. */
            const float rebound_weight=neutral_reached_stop_band ? 1.0f :
                (neutral_settling ? fast_neutral_brake_blend : fast_park_transition);
            const float max_reduction=parked_reduction+rebound_weight*
                (BALANCE_NEUTRAL_REBOUND_RATE_REDUCTION-parked_reduction);
            const float moving=(fabsf(x[3])-BALANCE_MOTION_STOP_SPEED_M_S)/
                (BALANCE_PARKED_SPEED_TAPER_FULL_M_S-BALANCE_MOTION_STOP_SPEED_M_S);
            const float rate_scale=1.0f-max_reduction*fminf(1.0f,fmaxf(0.0f,moving));
            parking_gain[6]*=rate_scale;
            parking_gain[7]*=rate_scale;
        }
        float parking_blend=g_balance_servo.parking_blend;
        for(unsigned i=0;i<12;++i)
            servo_gain[i]+=parking_blend*(parking_gain[i]-servo_gain[i]);
        for(unsigned row=0;row<2;++row)
            integral_gain[row]+=parking_blend*(parking_i[row]-integral_gain[row]);
        const float servo_blend_time=startup_rollback ?
            BALANCE_STARTUP_ROLLBACK_BLEND_S : BALANCE_SERVO_BLEND_S;
        g_balance_servo.blend=fminf(1.0f,g_balance_servo.blend+
            state->period_ms*.001f/servo_blend_time);
        float blend=g_balance_servo.blend;
        for(unsigned i=0;i<12;++i)K[i]+=blend*(servo_gain[i]-K[i]);
        /* Conditional integration freezes on clipped position input or actuator
         * limits. No leakage: a learned constant correction must not decay
         * while it is holding the parking point. The same integral acts on
         * both outputs through the jointly designed Ki vector. */
        uint32_t sg=1U;
        if(g_robot_motion.command.status==ROBOT_MOTION_TARGET_READY)sg|=2U;
        if(blend>=1.0f)sg|=4U;
        /* Forming goal=x+window and subtracting x again can straddle the
         * nominal boundary by a few float ULPs at metre-scale odometry.
         * Only the I eligibility comparison gets this numerical tolerance;
         * the physical window, true goal and proportional error stay exact. */
        float position_roundoff=4.0f*FLT_EPSILON*
            fmaxf(1.0f,fmaxf(fabsf(x[2]),fabsf(balance_origin)));
        if(fabsf(x[2]-balance_origin)<=position_window+position_roundoff &&
           fabsf(x[3])<.60f && fabsf(x[1])<.60f && fabsf(x[5])<.60f &&
           fabsf(x[4])<.261799388f && fabsf(x[0]-reference[0])<.261799388f &&
           fabsf(state->leg[0].angle-state->leg[1].angle)<.087266463f)sg|=8U;
        if(!g_wheel_output.saturated && !g_wheel_output.torque_saturated &&
           !g_joint_output.saturated && !g_dual_hold.force_saturated[0] &&
           !g_dual_hold.force_saturated[1])sg|=16U;
        g_balance_servo.gate_mask=sg;
        g_balance_servo.learning=established && BALANCE_NATIVE_POSITION_INTEGRAL_ENABLE &&
            sg==31U && !neutral_settling;
        if(!established || !BALANCE_NATIVE_POSITION_INTEGRAL_ENABLE)
            g_balance_servo.integral_m_s=0;
        /* While upright but still waiting to arm, slow large startup rolls
         * with both coupled speed gains. Fade out above the stop threshold
         * so the neutral gate can hand over with the original gains. */
        if(wl_robot_control_active && g_robot_control.startup_enable && established &&
           !g_robot_motion.neutral_ready) {
            const float rolling=fminf(1.0f, fmaxf(0.0f,
                (fabsf(x[3])-BALANCE_STARTUP_SPEED_BOOST_BEGIN_M_S)/
                (BALANCE_STARTUP_SPEED_BOOST_FULL_M_S-BALANCE_STARTUP_SPEED_BOOST_BEGIN_M_S)));
            const float speed_scale=1.0f+BALANCE_STARTUP_SPEED_BOOST_MAX*rolling;
            K[6]*=speed_scale;
            K[7]*=speed_scale;
        }
        u[0]=u[1]=0;
        for(unsigned i=0;i<6;++i)for(unsigned row=0;row<2;++row)
            u[row]-=K[2*i+row]*(x[i]-reference[i]);
        for(unsigned row=0;row<2;++row) {
            integral_gain[row]*=established && BALANCE_NATIVE_POSITION_INTEGRAL_ENABLE ? blend : 0;
            u[row]-=integral_gain[row]*g_balance_servo.integral_m_s;
        }
        g_balance_servo.wheel_integral_nm=-integral_gain[0]*g_balance_servo.integral_m_s;
        g_balance_servo.leg_integral_nm=-c.leg_scale*integral_gain[1]*g_balance_servo.integral_m_s;
        /* DARE timing: output uses z_k; only then prepare z_(k+1). */
        if(g_balance_servo.learning) {
            float error=clamp_symmetric(x[2]-balance_origin,BALANCE_SERVO_INTEGRAL_RATE_M);
            g_balance_servo.integral_m_s=clamp_symmetric(g_balance_servo.integral_m_s+
                error*state->period_ms*.001f,BALANCE_SERVO_INTEGRAL_LIMIT_M_S);
        }
        g_balance_servo.active=1U;
    }
    /* Explicit native swing authority: scale state/I feedback together,
     * preserving the wheel row, radial support and static gravity balance. */
    u[1]=c.leg_scale*u[1]+equilibrium_tp;
    if(BALANCE_WHEEL_DOB_ENABLE && neutral_settling && neutral_stop_direction>0)
        brake_adjustment=forward_neutral_braking_adjustment(state,x,reference,u[0]);
    else if(!BALANCE_WHEEL_DOB_ENABLE && !use_parking_damping)
        brake_adjustment=native_braking_adjustment(state,x,reference,u[0]);
    u[0]+=brake_adjustment;
#if BALANCE_WHEEL_DOB_ENABLE
    {
        const int direction[2]={WHEEL_LEFT_DIRECTION,WHEEL_RIGHT_DIRECTION};
        const float bandwidth=BALANCE_WHEEL_DOB_BW_RAD_S;
        const float alpha=-expm1f(-bandwidth*state->period_ms*0.001f);
        /* Fade out learned drive torque while coasting down, then restore DOB
         * immediately once the neutral stop anchor locks at low speed. */
        const float dob_weight=(neutral_settling && !neutral_anchor_locked) ?
            (g_balance_servo.enable ? 1.0f-g_balance_servo.parking_blend : 0.0f) :
            (neutral_anchor_locked ? 1.0f : 1.0f-fast_park_transition);
        for(unsigned side=0;side<2;++side) {
            const float speed=state->wheel_speed_rad_s[side];
            if(!established || dob_weight<=0.0f || !state->wheel_valid[side] || !isfinite(speed)) {
                wheel_dob_z_nm[side]=g_balance_wheel_dob_side_nm[side]=0.0f;
                continue;
            }
            const float previous=g_wheel_output.applied_per_side_nm[side];
            const float applied=isfinite(previous) ? previous : 0.0f;
            const float momentum=bandwidth*BALANCE_WHEEL_DOB_INERTIA_KG_M2*speed*direction[side];
            float z=wheel_dob_z_nm[side]+alpha*((applied+momentum)-wheel_dob_z_nm[side]);
            const float disturbance=clamp_symmetric(z-momentum,BALANCE_WHEEL_DOB_LIMIT_NM);
            wheel_dob_z_nm[side]=disturbance+momentum;
            g_balance_wheel_dob_side_nm[side]=dob_weight*BALANCE_WHEEL_DOB_GAIN*disturbance;
        }
        g_balance_wheel_dob_nm=0.5f*(g_balance_wheel_dob_side_nm[0]+g_balance_wheel_dob_side_nm[1]);
    }
#endif
    /* 姿态未就绪时仍保留完整 T/Tp；就绪标志只控制摇杆行驶指令的放行。
     * 曾经只保留轮端部分反馈、把 Tp 置零，会破坏原耦合控制器的闭环结构。
     * 这里的 torque_nm 是请求值；判断执行能力还要看下游应用值和实际 Iq。 */
    status=1U;
publish_native:
    if(status!=1U) {
        u[0]=u[1]=0;
        wl_balance_reference_clear();
    } else {
        balance_active=1U;
        if(!g_balance_motion_reference.enable)
            balance_position_locked=fabsf(velocity)<=1e-6f;
    }
    g_balance.status=status;
    g_balance.leg_length_m=length;
    g_balance.torque_nm[0]=u[0];g_balance.torque_nm[1]=u[1];
    g_balance.saturated=0U;
    g_balance.position_locked=balance_position_locked;
    g_balance.parking_target_m=balance_origin;
    g_balance.parking_error_m=status==1U ? x[2]-balance_origin : 0;
    g_balance.motion_speed_error_m_s=status==1U ? x[3]-reference[3] : 0;
    g_balance.motion_braking=status==1U && (motion_braking ||
        (fabsf(velocity)<=1e-6f && fabsf(x[3])>.02f));
    g_balance.startup_recovery=0U;
    g_balance.startup_wheel_damping_torque_nm=0;
    g_balance.parking_damping_torque_nm=0;g_balance.parking_damping_active=0U;
    g_balance.motion_damping_torque_nm=brake_adjustment;
    g_balance.motion_damping_active=brake_adjustment!=0.0f;
    g_balance.parking_lean_rad=balance_parking_lean+balance_parking_position_lean;g_balance.motion_lean_rad=0;
    g_balance.parking_lean_filtered_speed_m_s=balance_parking_speed;
    g_balance.motion_lean_learning=g_balance.motion_stall_hold=0U;
    g_balance.pitch_trim_applied_deg=status==1U ? -reference[4]/DEG_TO_RAD : 0;
    for(unsigned i=0;i<6;++i) {
        g_balance.state[i]=x[i];g_balance.reference[i]=reference[i];
        g_balance.wheel_torque_component_nm[i]=status==1U ?
            -K[2*i]*(x[i]-reference[i]) : 0;
    }
}
#else
/* Historical scaled/compensated controller, explicitly selected by regressions. */
void wl_balance_update(const WheelLegDebug *state, uint32_t dual_active)
{
    const BalanceDebug c = g_balance;
    float x[6] = {0}, reference[6] = {0}, u[2] = {0}, length = 0;
    float component[6]={0};
    float K[12];
    float startup_damping=0;
    float parking_damping=0;
    uint32_t parking_damping_active=0U;
    uint32_t status = 0U;
    uint32_t lqr_running=0U;
    uint32_t leg_lqr_limited=0U;
    float startup_blend=wl_robot_control_active ? wl_robot_startup_blend : 1.0f;
    if (!c.enable || !dual_active) goto publish;
    status = 3U;
    if (wl_robot_control_active && g_robot_control.startup_enable>1U) goto publish;
    if (!wl_balance_parameters_valid(&c)) goto publish;
    /* Trim assumes a world-vertical virtual leg (theta reference zero).
     * Reject conflicting independent local pose requests instead of making
     * the local PD fight the LQR equilibrium reference. */
    if ((c.pitch_trim_deg!=0 || balance_pitch_trim!=0) &&
        (g_dual_hold.angle_reference_mode!=LEG_ANGLE_NEUTRAL ||
         fabsf(g_dual_hold.angle_target_rad-1.5707963267948966f)>0.0001f)) goto publish;
    status = 2U;
    if (c.wheel_scale==0.0f && c.leg_scale==0.0f && c.back_emf_ratio==0.0f) {
        /* Pure length/pose support has no requested wheel or LQR torque.
         * Like dual-only hold, it does not use wheel odometry or IMU state.
         * Retain the existing per-leg envelope and validity checks. */
        for (unsigned side=0;side<2;++side) {
            if (!state->leg_valid[side] || state->leg[side].length<LQR_LEG_MIN_M ||
                state->leg[side].length>LQR_LEG_MAX_M) goto publish;
        }
        length=.5f*(state->leg[0].length+state->leg[1].length);
        status=1U;
        goto publish;
    }
    for (unsigned side=0;side<2;++side) {
        if (!state->state_valid[side] || !state->lqr_valid[side]) goto publish;
    }
    /* 左右六维状态取均值，形成共同的矢状面 LQR 输入。
     * 轮里程仍假设直接驱动且无滑移，未计入轮架转动。 */
    for (unsigned i=0;i<6;++i) x[i] = .5f*state->state[0][i] + .5f*state->state[1][i];
    if (!balance_active) {
        balance_origin=x[2];
        balance_startup_recovery=ROBOT_MOTION_STARTUP_RECOVERY_ENABLE && wl_robot_control_active &&
            g_robot_control.remote_enable && g_robot_control.startup_enable && c.parking_lean_enable;
    }
    unsigned normal_balance=!wl_robot_control_active || wl_robot_startup_phase==ROBOT_STARTUP_BALANCE;
    unsigned translating=normal_balance &&
        g_robot_motion.command.status==ROBOT_MOTION_TARGET_READY && g_robot_motion.translating;
    if(translating!=balance_drive_running) balance_parking_settle_ms=0;
    unsigned parking_context=c.position_window_m==0 && normal_balance;
    if(!parking_context || !c.wheel_scale || !c.leg_scale) {
        balance_braking=balance_stop_settle_ms=0;
    } else if(translating) {
        balance_startup_recovery=0;balance_braking=0;balance_stop_settle_ms=0;
    } else if(balance_drive_running) {
        balance_braking=1;balance_stop_settle_ms=0;
    }
    if(balance_startup_recovery && parking_context && !translating) balance_braking=1;
    if(balance_braking) {
        if(fabsf(x[3])<.02f && fabsf(state->body_pitch_rad)<BALANCE_PARKING_LEAN_POSE_RAD &&
           fabsf(x[5])<BALANCE_PARKING_LEAN_BODY_RATE_RAD_S)
            balance_stop_settle_ms+=state->period_ms;
        else balance_stop_settle_ms=0;
        if(balance_stop_settle_ms>=200U &&
           (!balance_startup_recovery || g_robot_control.startup_elapsed_s>=2.0f || !g_robot_control.startup_enable)) {
            balance_braking=0;balance_startup_recovery=0;
        }
    }
    g_balance.motion_braking=balance_braking;g_balance.startup_recovery=balance_startup_recovery;
    unsigned tracking=translating || balance_braking;
    unsigned fixed_parking=parking_context && !tracking;
    if (translating) {
        if (!balance_drive_running) balance_origin=x[2];
        balance_origin+=g_robot_motion.command.forward_m_s*state->period_ms*.001f;
        balance_origin=x[2]+clamp_symmetric(balance_origin-x[2],ROBOT_MOTION_TRACK_WINDOW_M);
        reference[3]=g_robot_motion.command.forward_m_s;
    } else if (balance_drive_running) {
        balance_origin=x[2];
        balance_position_locked=0U;
    }
    if(balance_braking) { balance_origin=x[2];balance_position_locked=0;reference[3]=0; }
    balance_drive_running=translating;
    if (fixed_parking && !balance_position_locked) {
        /* 首次进入定点停车时锁定当前位置；行驶/刹车退出后重新捕获。
         * 单独改变倾角补偿或俯仰微调不会重置已锁定的停车点。 */
        balance_origin=x[2];
        balance_position_locked=1U;
    } else if (!fixed_parking) balance_position_locked=0U;
    float window=c.position_window_m;
    if (!normal_balance && window==0) window=BALANCE_STARTUP_POSITION_WINDOW_M;
    if (!translating && window>0 && fabsf(balance_origin-x[2])>window)
        balance_origin=x[2]+clamp_symmetric(balance_origin-x[2],window);
    reference[2]=balance_origin;
    if (fixed_parking && c.parking_correction_limit_m>0) {
        /* A distant parking request must not consume the whole small wheel
         * torque budget. Preserve the goal; bound only its input to LQR.
         * Once within this band, the original exact parking feedback resumes. */
        reference[2]=x[2]-clamp_symmetric(x[2]-balance_origin,c.parking_correction_limit_m);
    }
    if (!balance_active) balance_pitch_trim=0;
    if (!wl_robot_control_active || wl_robot_startup_phase==ROBOT_STARTUP_BALANCE)
        balance_pitch_trim+=clamp_symmetric(c.pitch_trim_deg-balance_pitch_trim,
            BALANCE_PITCH_TRIM_RATE_DEG_S*state->period_ms*.001f);
    else balance_pitch_trim=0;
    reference[4]=-balance_pitch_trim*DEG_TO_RAD;
    /* 慢积分修正世界系虚拟腿倾角，LQR 与局部摆角 PD 共用该补偿。
     * 行驶时学习实际速度与目标速度之差，并将学到的平衡点保留到停车。 */
    unsigned learn_mode=c.parking_lean_enable && c.parking_lean_gain_rad_per_m>0 &&
        parking_context && c.wheel_scale>0 && c.leg_scale>0 &&
        g_dual_hold.angle_reference_mode==LEG_ANGLE_NEUTRAL &&
        fabsf(g_dual_hold.angle_target_rad-1.5707963267948966f)<0.0001f;
    g_balance.parking_lean_learning=0U;
    g_balance.motion_lean_learning=0U;
    g_balance.motion_speed_error_m_s=tracking ? x[3]-reference[3] : 0;
    unsigned stalled=translating && fabsf(reference[3])>.04f && fabsf(x[3])<.005f;
    if(stalled) {
        if(balance_motion_stall_ms<ROBOT_MOTION_STALL_CONFIRM_MS)
            balance_motion_stall_ms+=state->period_ms;
    } else balance_motion_stall_ms=0;
    g_balance.motion_stall_hold=balance_motion_stall_ms>=ROBOT_MOTION_STALL_CONFIRM_MS;
    if (!learn_mode) {
        balance_parking_lean=balance_parking_speed=0;
        balance_parking_settle_ms=0;
    } else {
        float dt=state->period_ms*.001f;
        balance_parking_speed += dt/(BALANCE_PARKING_LEAN_FILTER_S+dt)*
            (x[3]-balance_parking_speed);
        unsigned yaw_in_range=translating ?
            fabsf(g_robot_motion.measured_yaw_rate_rad_s)<ROBOT_MOTION_LEAN_MAX_YAW_RAD_S :
            (fabsf(g_robot_motion.command.turn_rad_s)<.02f &&
             fabsf(g_robot_motion.command.requested_turn_rad_s)<.02f &&
             fabsf(g_robot_motion.measured_yaw_rate_rad_s)<.15f);
        /* 饱和标记来自上一周期输出；姿态、转向或堵转条件不满足时暂停学习。 */
        unsigned healthy=(!balance_braking || balance_startup_recovery) && yaw_in_range && !g_balance.motion_stall_hold &&
            fabsf(x[3])<=((translating || balance_startup_recovery) ? ROBOT_MOTION_LEAN_MAX_SPEED_M_S : BALANCE_PARKING_LEAN_MAX_SPEED_M_S) &&
            fabsf(state->body_pitch_rad)<=BALANCE_PARKING_LEAN_POSE_RAD &&
            fabsf(x[5])<=BALANCE_PARKING_LEAN_BODY_RATE_RAD_S &&
            fabsf(state->leg[0].angle-state->leg[1].angle)<=BALANCE_PARKING_LEAN_POSE_RAD &&
            !g_wheel_output.saturated && !g_wheel_output.torque_saturated &&
            !g_joint_output.saturated;
        if (!healthy) balance_parking_settle_ms=0;
        else {
            uint32_t settle=(translating || balance_startup_recovery) ? ROBOT_MOTION_LEAN_SETTLE_MS : BALANCE_PARKING_LEAN_SETTLE_MS;
            if (balance_parking_settle_ms<settle)
                balance_parking_settle_ms+=state->period_ms;
            if (balance_parking_settle_ms>=settle) {
                float speed=balance_parking_speed-(translating ? reference[3] : 0);
                speed=fabsf(speed)<=BALANCE_PARKING_LEAN_SPEED_DEADBAND_M_S ? 0 :
                    speed-copysignf(BALANCE_PARKING_LEAN_SPEED_DEADBAND_M_S,speed);
                float gain=(translating || balance_startup_recovery) ? ROBOT_MOTION_LEAN_GAIN_RAD_M : c.parking_lean_gain_rad_per_m;
                float max_rate=(translating || balance_startup_recovery) ? ROBOT_MOTION_LEAN_RATE_RAD_S : BALANCE_PARKING_LEAN_RATE_RAD_S;
                float rate=clamp_symmetric(-gain*speed,max_rate);
                /* Clamping the integrator itself prevents hidden windup. */
                balance_parking_lean=clamp_symmetric(balance_parking_lean+rate*dt,
                                                    BALANCE_PARKING_LEAN_LIMIT_RAD);
                g_balance.parking_lean_learning=!translating;
                g_balance.motion_lean_learning=translating;
            }
        }
    }
    /* Bounded proportional lean handles transient tracking; the separate
     * slow integral retains the learned equilibrium. Both LQR and leg PD
     * receive the SAME combined reference. No second hidden integrator. */
    /* Fast proportional correction must remain available during turning.
     * Only slow equilibrium learning uses the yaw gate: it must not learn
     * a turning load as a persistent bias. The slow speed gate must not
     * withdraw fast braking correction at overspeed. Pose, actuator, amplitude
     * and slew bounds still constrain this non-integrating fast term. */
    unsigned fast_healthy=learn_mode && tracking &&
        fabsf(state->body_pitch_rad)<=BALANCE_PARKING_LEAN_POSE_RAD &&
        fabsf(x[5])<=BALANCE_PARKING_LEAN_BODY_RATE_RAD_S &&
        fabsf(state->leg[0].angle-state->leg[1].angle)<=BALANCE_PARKING_LEAN_POSE_RAD &&
        !g_joint_output.saturated && !g_wheel_output.saturated;
    float fast_target=fast_healthy ? -clamp_symmetric(
        ROBOT_MOTION_FAST_LEAN_GAIN_RAD_M_S*continuous_deadband(x[3]-reference[3],.005f),
        ROBOT_MOTION_FAST_LEAN_LIMIT_RAD) : 0;
    if(!learn_mode) balance_motion_lean=0;
    else balance_motion_lean+=clamp_symmetric(fast_target-balance_motion_lean,
        ROBOT_MOTION_FAST_LEAN_RATE_RAD_S*state->period_ms*.001f);
    g_balance.motion_lean_rad=balance_motion_lean;
    reference[0]=balance_parking_lean+balance_parking_position_lean+balance_motion_lean;
    g_balance.parking_lean_rad=balance_parking_lean+balance_parking_position_lean;
    g_balance.parking_lean_filtered_speed_m_s=balance_parking_speed;
    length=.5f*(state->leg[0].length+state->leg[1].length);
    /* 同一次增益计算供总力矩和轮力矩分项复用，避免重复计算腿长多项式。 */
    if (!lqr_control_with_gain(length,x,reference,u,K)) goto publish;
    /* Wheel balance starts immediately; leg LQR ramps concurrently with
     * support. Static pose/support diagnostics never suppress recovery. */
    u[1]*=c.leg_scale*startup_blend;
    /* Bound the shared virtual-leg command independently of the final
     * per-motor J^T torque and voltage ceilings, including Watch changes. */
    leg_lqr_limited=fabsf(u[1])>BALANCE_LEG_LQR_TORQUE_LIMIT_NM;
    u[1]=clamp_symmetric(u[1],BALANCE_LEG_LQR_TORQUE_LIMIT_NM);
    u[0]=0;
    for(unsigned i=0;i<6;++i) {
        float rate_scale=(i==1U || i==5U) ? c.wheel_rate_scale : 1.0f;
        component[i]=-K[2*i]*(x[i]-reference[i])*c.wheel_scale*rate_scale;
        u[0]+=component[i];
    }
    if (wl_robot_control_active && startup_blend<1.0f && c.wheel_scale>0.0f) {
        /* Oppose common rolling in physical forward-positive coordinates.
         * Unlike the LQR speed term this is direct damping, independent of
         * split-pose tilt. Preserve relative wheel motion for leg alignment.
         * No position spring: do not pull back to the initial split pose. */
        float speed=x[3]/WHEEL_RADIUS_M;
        startup_damping=clamp_symmetric(-c.startup_wheel_damping_nm_s_per_rad*c.wheel_scale*speed,
                                     c.startup_wheel_limit_nm)*(1.0f-startup_blend);
        u[0]+=startup_damping;
    }
    if(fixed_parking && c.wheel_scale>0 && c.parking_damping_gain_nm_per_m_s>0) {
        parking_damping=-clamp_symmetric(c.parking_damping_gain_nm_per_m_s*x[3],
                                        BALANCE_PARKING_DAMPING_LIMIT_NM);
        parking_damping_active=1U;
        u[0]+=parking_damping;
    }
    /* Immediate bounded velocity-error damping while the slower shared pose
     * correction converges. Do not use the desired speed as damping toward zero. */
    g_balance.motion_damping_active=(tracking || fabsf(balance_motion_damping)>1e-8f) && c.wheel_scale>0;
    if(g_balance.motion_damping_active) {
        float gain=balance_startup_recovery ? ROBOT_MOTION_STARTUP_DAMPING_NM_PER_M_S : ROBOT_MOTION_SPEED_DAMPING_NM_PER_M_S;
        float limit=balance_startup_recovery ? ROBOT_MOTION_STARTUP_DAMPING_LIMIT_NM : ROBOT_MOTION_SPEED_DAMPING_LIMIT_NM;
        float rate=balance_startup_recovery ? ROBOT_MOTION_STARTUP_DAMPING_RATE_NM_S : ROBOT_MOTION_SPEED_DAMPING_RATE_NM_S;
        float request=tracking ? -clamp_symmetric(gain*
            continuous_deadband(x[3]-reference[3],.005f),limit) : 0;
        if(request*balance_motion_damping<0) balance_motion_damping=0;
        balance_motion_damping+=clamp_symmetric(request-balance_motion_damping,
            rate*state->period_ms*.001f);
        u[0]+=balance_motion_damping;
    } else balance_motion_damping=0;
    g_balance.motion_damping_torque_nm=balance_motion_damping;
    status=1U;
    /* Reset references when real LQR is disabled, not during normal motion. */
    lqr_running=c.wheel_scale>0.0f || startup_blend>0.0f;
publish:
    /* Re-latch wheel displacement origin when real LQR is enabled again. */
    balance_active=status==1U && lqr_running;
    if (!balance_active) wl_balance_reference_clear();
    else g_balance.pitch_trim_applied_deg=balance_pitch_trim;
    g_balance.position_locked=balance_position_locked;
    g_balance.parking_target_m=balance_active ? balance_origin : 0;
    g_balance.parking_error_m=balance_active ? x[2]-balance_origin : 0;
    if (status!=1U) { u[0]=u[1]=startup_damping=parking_damping=0;parking_damping_active=0U; }
    g_balance.status=status;
    g_balance.leg_length_m=length;
    g_balance.torque_nm[0]=u[0];g_balance.torque_nm[1]=u[1];
    g_balance.startup_wheel_damping_torque_nm=startup_damping;
    g_balance.parking_damping_torque_nm=parking_damping;
    g_balance.parking_damping_active=parking_damping_active;
    g_balance.saturated=status==1U ? leg_lqr_limited : 0U;
    for(unsigned i=0;i<6;++i) {
        g_balance.state[i]=x[i];g_balance.reference[i]=reference[i];
        g_balance.wheel_torque_component_nm[i]=component[i];
    }
}

#endif

