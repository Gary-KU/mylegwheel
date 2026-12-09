/* Dual-leg axial support, height PI, swing PD, differential sync & J^T mapping. */
#include "wheel_leg_internal.h"
#include "leg_height_control.h"
#include "can_task.h"
#include "joint_calibration.h"
#include "motor_command.h"
#include <math.h>
#include <stddef.h>

volatile float g_leg_height_integral_n[2];
volatile float g_leg_angle_integral_nm[2];
volatile float g_balance_roll_force_n;

volatile DualHoldDebug g_dual_hold = {
    .target_m = LEG_DEFAULT_TARGET_M,
    .position_kp = LEG_DEFAULT_POSITION_KP, .speed_kp = LEG_DEFAULT_SPEED_KP,
    .speed_ki = LEG_DEFAULT_SPEED_KI,
    .max_speed_m_s = LEG_DEFAULT_MAX_SPEED_M_S, .filter_tau_s = LEG_DEFAULT_FILTER_TAU_S,
    .max_force_n = LEG_DEFAULT_MAX_FORCE_N,
    .feedforward_target_n = LEG_DEFAULT_SUPPORT_FORCE_N,
    .feedforward_rate_n_s = LEG_DEFAULT_SUPPORT_RATE_N_S,
    .overlength_kp_n_per_m = LEG_DEFAULT_OVERLENGTH_KP,
    .overlength_margin_m = LEG_DEFAULT_OVERLENGTH_MARGIN_M,
    .overlength_startup_s = LEG_DEFAULT_OVERLENGTH_STARTUP_S,
    .overlength_transition_m = LEG_DEFAULT_OVERLENGTH_TRANSITION_M,
    .length_error_deadband_m = LEG_DEFAULT_LENGTH_ERROR_DEADBAND_M,
    .length_speed_deadband_m_s = LEG_DEFAULT_LENGTH_SPEED_DEADBAND_M_S,
    .support_only = LEG_DEFAULT_SUPPORT_ONLY,
    .torque_ratio_nm_per_v = {JOINT_LF_TORQUE_RATIO, JOINT_LR_TORQUE_RATIO,
                             JOINT_RF_TORQUE_RATIO, JOINT_RR_TORQUE_RATIO},
    .voltage_limit_mv = JOINT_DEFAULT_VOLTAGE_LIMIT_MV,
    .back_emf_ratio = JOINT_DEFAULT_BACK_EMF_RATIO,
    .angle_kp_nm_per_rad = LEG_DEFAULT_ANGLE_KP_NM_PER_RAD,
    .angle_kd_nm_s_per_rad = LEG_DEFAULT_ANGLE_KD_NM_S_PER_RAD,
    .angle_limit_nm = LEG_DEFAULT_ANGLE_LIMIT_NM,
    .angle_reference_mode = LEG_DEFAULT_ANGLE_REFERENCE_MODE,
    .angle_target_rad = LEG_DEFAULT_ANGLE_TARGET_RAD,
    .angle_reference_rate_rad_s = LEG_DEFAULT_ANGLE_REFERENCE_RATE_RAD_S,
    .sync_ratio = LEG_DEFAULT_SYNC_RATIO,
    .sync_position_kp = LEG_DEFAULT_SYNC_POSITION_KP,
    .sync_speed_kp = LEG_DEFAULT_SYNC_SPEED_KP,
    .sync_max_speed_rad_s = LEG_DEFAULT_SYNC_MAX_SPEED_RAD_S,
    .sync_filter_tau_s = LEG_DEFAULT_SYNC_FILTER_TAU_S,
    .sync_limit_nm = LEG_DEFAULT_SYNC_LIMIT_NM,
    .sync_rate_nm_s = LEG_DEFAULT_SYNC_RATE_NM_S,
    .direction = {-1, -1, 1, 1},
    .load_enable = LEG_DEFAULT_LOAD_ENABLE,
    .load_ki_n_per_m_s = LEG_DEFAULT_LOAD_KI_N_PER_M_S,
    .load_limit_n = LEG_DEFAULT_LOAD_LIMIT_N,
    .load_rate_n_s = LEG_DEFAULT_LOAD_RATE_N_S,
    .sync_recovery_priority_enable = ROBOT_NATIVE_LQR ? 0U : LEG_DEFAULT_SYNC_RECOVERY_PRIORITY,
    .sync_priority_scale = 1.0f
};

int wl_dual_parameters_valid(const DualHoldDebug *config)
{
    const DualHoldDebug *c = config;
    if (c->support_only>1U || c->load_enable>1U || c->sync_recovery_priority_enable>1U) return 0;
    if (c->angle_reference_mode!=LEG_ANGLE_CAPTURE && c->angle_reference_mode!=LEG_ANGLE_NEUTRAL) return 0;
    const float params[] = {c->target_m,c->position_kp,c->speed_kp,c->speed_ki,c->max_speed_m_s,
        c->filter_tau_s,c->max_force_n,c->feedforward_target_n,c->feedforward_rate_n_s,c->voltage_limit_mv,c->back_emf_ratio,
        c->overlength_kp_n_per_m,c->overlength_margin_m,c->overlength_startup_s,
        c->overlength_transition_m,c->length_error_deadband_m,c->length_speed_deadband_m_s,
        c->angle_kp_nm_per_rad,c->angle_kd_nm_s_per_rad,c->angle_limit_nm,
        c->angle_target_rad,c->angle_reference_rate_rad_s,
        c->sync_ratio,c->sync_position_kp,c->sync_speed_kp,c->sync_max_speed_rad_s,
        c->sync_filter_tau_s,c->sync_limit_nm,c->sync_rate_nm_s,
        c->load_ki_n_per_m_s,c->load_limit_n,c->load_rate_n_s};
    for (unsigned i = 0; i < sizeof(params)/sizeof(params[0]); ++i)
        if (!isfinite(params[i]) || params[i] < 0) return 0;
    for (unsigned i = 0; i < 4; ++i) if (c->direction[i] != 1 && c->direction[i] != -1) return 0;
    if (c->target_m < .04f || c->target_m > .14f || c->max_speed_m_s <= 0 || c->max_force_n <= 0 ||
        c->feedforward_target_n > c->max_force_n || c->feedforward_rate_n_s <= 0 ||
        c->overlength_margin_m > .02f || c->overlength_startup_s>5.0f ||
        c->overlength_transition_m>.01f || c->length_error_deadband_m>.005f ||
        c->length_speed_deadband_m_s>.02f ||
        c->angle_target_rad<=0 || c->angle_target_rad>=3.141592653589793f ||
        c->angle_reference_rate_rad_s<=0 || c->angle_reference_rate_rad_s>1.0f ||
        c->sync_ratio>1 || c->sync_position_kp>50 || c->sync_speed_kp>0.2f ||
        c->sync_max_speed_rad_s<=0 || c->sync_max_speed_rad_s>20 ||
        c->sync_filter_tau_s>0.1f || c->sync_limit_nm>0.3f ||
        c->sync_ratio*c->sync_limit_nm>0.2f ||
        c->sync_rate_nm_s<=0 || c->sync_rate_nm_s>2 ||
        c->voltage_limit_mv <= 0 || c->voltage_limit_mv > JOINT_VOLTAGE_LIMIT_MV || c->back_emf_ratio>1) return 0;
    if (c->load_ki_n_per_m_s>100 || c->load_limit_n>5 || c->load_rate_n_s>1) return 0;
    if (c->load_enable && (!c->support_only || c->speed_ki!=0 ||
        c->load_ki_n_per_m_s<=0 || c->load_limit_n<=0 || c->load_rate_n_s<=0)) return 0;
    return 1;
}


/* 轴向支撑 + 局部摆角 PD + 腿 LQR + 左右同步，经 J^T 映射为关节力矩。
 * 电压后端在此换算 mV；电流后端向电机服务提交轴端力矩 Nm。 */
uint32_t wl_dual_hold(const WheelLegDebug *state, uint32_t output_owned)
{
    static uint32_t active, stops;
    static float integral[2], filtered[2], feedforward, angle_reference[2];
    static float overlength_elapsed;
    static uint32_t pose_bad_elapsed_ms;
    static uint32_t body_bad_elapsed_ms;
    static float sync_error_filtered, sync_applied[2];
    static float sync_priority_scale=1.0f;
    static float load_force[2];
    const DualHoldDebug c = g_dual_hold;
    const float target_m=wl_remote_leg_target_m>0 ? wl_remote_leg_target_m : c.target_m;
    float pitch_trim=g_balance.enable && g_balance.status==1U ?
        g_balance.pitch_trim_applied_deg*DEG_TO_RAD : 0;
    float parking_lean=g_balance.enable && g_balance.status==1U ? g_balance.parking_lean_rad+g_balance.motion_lean_rad : 0;
    if(ROBOT_NATIVE_LQR && g_balance.enable && g_balance.status==1U)
        parking_lean=g_balance_equilibrium_theta_rad+g_balance.parking_lean_rad;
    float angle_target=c.angle_target_rad-pitch_trim+parking_lean;
    JointOutputDebug joint_out={0};
    float dt=0;
    int16_t voltage[8] = {0};
    float shaft_torque_nm[8]={0};
    uint32_t active_motor_mask=0U;
    float error[2] = {0}, force[2] = {0}, torque[4] = {0};
    float error_control[2]={0}, speed_control[2]={0};
    float angle_error[2]={0}, pitch[2]={0};
    float angle_hold[2]={0}, lqr_pitch[2]={0};
    float force_requested[2]={0}, force_bound[2]={0};
    float overlength_force[2]={0};
    float overlength_blend=0;
    float sync_difference=0, sync_speed=0, sync_target_speed=0;
    float sync_used[2]={0}, sync_previous[2]={sync_applied[0],sync_applied[1]};
    uint32_t sync_priority_active=0U;
    uint32_t force_saturated[2]={0};
    float load_applied[2]={0};
    uint32_t load_frozen[2]={0};
    uint32_t status = 0U;
    if (output_owned) goto stop;
    if (!c.enable && !active && !stops) {
        g_dual_hold.target_applied_m=0;
        wl_wheel_output_clear();
        wl_joint_output_clear();
        return 0U;
    }
    if (!c.enable) goto stop;
    status = 3U;
    if (!wl_dual_parameters_valid(&c)) goto stop;
    status = 2U;
    if (!state->leg_valid[0] || !state->leg_valid[1] || !state->period_ms || state->period_ms > 10U) goto stop;
    /* Startup uses the same feedback and posture protection as a running
     * controller below. Legacy static-readiness thresholds are diagnostic;
     * hand-held setup motion must not add a separate startup fault latch. */
    status = 5U;
    if (!MOTOR_COMMAND_TX_ENABLED) goto stop;
    if (g_balance.enable && g_balance.status!=1U) {
        status=g_balance.status==3U?3U:2U;
        goto stop;
    }
    status=3U;
    if (!wl_joint_output_prepare(state,&c,&joint_out)) goto stop;
    /* A shared mean can look upright with one leg near 0 and the other pi.
     * Check both physical legs before issuing this cycle's motor commands.
     * Pure axial/PD bench operation and wheel-only ownership retain their
     * own dependencies. A stopped controller clears the confirmation time. */
    if (g_balance.enable && (ROBOT_NATIVE_LQR || g_balance.wheel_scale>0 || g_balance.leg_scale>0 ||
                             g_balance.back_emf_ratio>0)) {
        unsigned bad=fabsf(state->leg[0].angle-1.57079632679f)>ROBOT_POSE_MAX_LEG_ERROR_RAD ||
                     fabsf(state->leg[1].angle-1.57079632679f)>ROBOT_POSE_MAX_LEG_ERROR_RAD ||
                     fabsf(remainderf(state->leg[0].angle-state->leg[1].angle,
                                      6.28318530718f))>ROBOT_POSE_MAX_SPLIT_RAD;
        if (bad) {
            pose_bad_elapsed_ms+=state->period_ms;
            if (!active || pose_bad_elapsed_ms>=ROBOT_POSE_CONFIRM_MS) { status=7U;goto stop; }
        } else pose_bad_elapsed_ms=0U;
        if (state->imu_valid && fabsf(state->body_pitch_rad)>ROBOT_BODY_PITCH_LIMIT_RAD) {
            body_bad_elapsed_ms+=state->period_ms;
            if (!active || body_bad_elapsed_ms>=ROBOT_BODY_PITCH_CONFIRM_MS) { status=8U;goto stop; }
        } else body_bad_elapsed_ms=0U;
    } else pose_bad_elapsed_ms=body_bad_elapsed_ms=0U;
    dt = state->period_ms * .001f;
    if (!active) overlength_elapsed=0;
    overlength_elapsed=fminf(overlength_elapsed+dt,5.0f);
    overlength_blend=c.overlength_startup_s>0 ?
        fminf(overlength_elapsed/c.overlength_startup_s,1.0f) : 1.0f;
    feedforward += clamp_symmetric(c.feedforward_target_n - feedforward, c.feedforward_rate_n_s * dt);
    for (unsigned side=0;side<2;++side) {
        if (!active || !c.load_enable) load_force[side]=0;
        load_applied[side]=clamp_symmetric(load_force[side],c.load_limit_n);
        load_force[side]=load_applied[side];
    }
    /* 共同 LQR 的均值看不到两腿反向偏差，须用左右摆角差/角速度差单独同步。
     * 此处力矩正向对应模型摆角增大：左减右为正，应给左负、右正纠偏力矩；
     * 幅值按各侧腿长缩放，不能直接照搬其他坐标定义下的 VMC 符号。 */
    sync_difference=remainderf(state->leg[0].angle-state->leg[1].angle,6.28318530718f);
    sync_speed=state->angle_speed_rad_s[0]-state->angle_speed_rad_s[1];
    if (!isfinite(sync_difference) || !isfinite(sync_speed)) { status=3U; goto stop; }
    float sync_rate=c.sync_rate_nm_s;
    /* The g3 reversal split grew faster than the ordinary sync slew could
     * recover. Increase slew, not torque limits, only after the leg ramp and
     * while a velocity error calls for deceleration of existing motion. */
    if(!ROBOT_NATIVE_LQR && wl_robot_control_active && wl_robot_startup_phase==ROBOT_STARTUP_BALANCE &&
       !g_balance.startup_recovery && g_balance.motion_damping_active &&
       g_balance.state[3]*g_balance.motion_speed_error_m_s>0 &&
       fabsf(g_balance.motion_speed_error_m_s)>LEG_SYNC_DECEL_SPEED_ERROR_M_S &&
       fabsf(sync_difference)>LEG_SYNC_DECEL_SPLIT_RAD)
        sync_rate=fminf(2.0f,c.sync_rate_nm_s*LEG_SYNC_DECEL_RATE_SCALE);
    if (!active) { sync_error_filtered=sync_applied[0]=sync_applied[1]=0;sync_priority_scale=1; }
    if (c.sync_ratio==0) { sync_error_filtered=sync_applied[0]=sync_applied[1]=0;sync_priority_scale=1; }
    else {
        sync_error_filtered+=dt/(c.sync_filter_tau_s+dt)*(-sync_difference-sync_error_filtered);
        sync_target_speed=clamp_symmetric(c.sync_position_kp*sync_error_filtered,c.sync_max_speed_rad_s);
        float correction=c.sync_speed_kp*(sync_target_speed-sync_speed);
        if (!isfinite(correction)) { status=3U; goto stop; }
        for(unsigned side=0;side<2;++side) {
            float request=(side?-1.0f:1.0f)*correction*(state->leg[side].length/0.07f);
            request=c.sync_ratio*clamp_symmetric(request,c.sync_limit_nm);
            /* At 0.4Nm/s a full differential reversal took up to0.975s.
             * Both 0810 and the reversal regression show the retained torque
             * can then accelerate the new split. Native control uses the
             * bounded, fresh PD request; the driver still enforces its
             * current slew and per-motor hard limit. Legacy tests retain
             * their existing virtual torque ramp. */
            if (ROBOT_NATIVE_LQR) sync_applied[side]=request;
            else sync_applied[side]+=clamp_symmetric(request-sync_applied[side],sync_rate*dt);
            /* A reduced runtime limit takes effect immediately. */
            sync_applied[side]=clamp_symmetric(sync_applied[side],c.sync_ratio*c.sync_limit_nm);
        }
    }
    for (unsigned side = 0; side < 2; ++side) {
        /* The shared LQR mean cannot see opposing left/right swing errors.
         * Capture on the first frame, then slew each reference to the common
         * neutral target. Keep local angle damping, limited PD torque, and
         * length state continuous through balance toggles. */
        if (!active) angle_reference[side]=state->leg[side].angle;
        else if (c.angle_reference_mode==LEG_ANGLE_NEUTRAL ||
                 (wl_robot_control_active && (wl_robot_startup_phase==ROBOT_STARTUP_PREPARE ||
                                          wl_robot_startup_phase==ROBOT_STARTUP_RAMP)))
            angle_reference[side]+=clamp_symmetric(angle_target-angle_reference[side],
                                                 c.angle_reference_rate_rad_s*dt);
        angle_error[side]=remainderf(angle_reference[side]-state->leg[side].angle,6.28318530718f);
        float tp=c.angle_kp_nm_per_rad*angle_error[side]-
                 c.angle_kd_nm_s_per_rad*state->angle_speed_rad_s[side];
        if (!isfinite(tp)) { status=3U; goto stop; }
#if ROBOT_NATIVE_LQR && LEG_ANGLE_INTEGRAL_ENABLED
        float bias=clamp_symmetric(g_leg_angle_integral_nm[side],
                                  fminf(LEG_ANGLE_I_LIMIT_NM,c.angle_limit_nm));
        if (!active || !g_balance.enable || g_balance.leg_hold_ratio<=0) bias=0;
        /* Learn only the slow loaded posture error, after startup and with
         * neutral sticks. Fast swing, turns and large body tilt freeze it.
         * Retained bias compensates load during motion; OFF/fault clears it. */
        unsigned learn=active && g_balance.enable && g_balance.leg_hold_ratio>0 &&
            wl_robot_control_active && wl_robot_startup_phase==ROBOT_STARTUP_BALANCE &&
            fabsf(g_robot_motion.command.forward_m_s)<.01f &&
            fabsf(g_robot_motion.command.turn_rad_s)<.10f &&
            fabsf(state->body_pitch_rad)<LEG_ANGLE_I_MAX_BODY_PITCH_RAD &&
            fabsf(angle_error[side])<LEG_ANGLE_I_MAX_ERROR_RAD &&
            fabsf(state->angle_speed_rad_s[side])<LEG_ANGLE_I_MAX_RATE_RAD_S;
        if (learn) {
            float delta=clamp_symmetric(LEG_ANGLE_KI_NM_PER_RAD_S*
                continuous_deadband(angle_error[side],LEG_ANGLE_I_DEADBAND_RAD),
                LEG_ANGLE_I_RATE_NM_S)*dt;
            float candidate=clamp_symmetric(bias+delta,
                fminf(LEG_ANGLE_I_LIMIT_NM,c.angle_limit_nm));
            /* Both the local torque cap and previous joint-current clamp
             * block further windup. An increment that unwinds is allowed. */
            if ((!g_joint_output.saturated || delta*bias<0) &&
                (fabsf(tp+candidate)<=c.angle_limit_nm || delta*(tp+candidate)<0))
                bias=candidate;
        }
        g_leg_angle_integral_nm[side]=bias;
        tp+=bias;
#endif
        float hold_ratio=g_balance.enable ? g_balance.leg_hold_ratio : 1.0f;
        /* Native startup uses the same complete LQR in every phase. Do not
         * silently introduce a second common-angle controller during rise. */
        if (!ROBOT_NATIVE_LQR && wl_robot_control_active && (wl_robot_startup_phase==ROBOT_STARTUP_PREPARE ||
                                     wl_robot_startup_phase==ROBOT_STARTUP_RAMP))
            hold_ratio=1.0f+(hold_ratio-1.0f)*wl_robot_startup_blend;
        angle_hold[side]=hold_ratio*clamp_symmetric(tp,c.angle_limit_nm);
        lqr_pitch[side]=g_balance.enable ? g_balance.torque_nm[1] : 0;
        pitch[side]=angle_hold[side]+lqr_pitch[side];
    }
    /* 两腿同向偏离中立目标时，差动同步可能抵消其中一侧的共同回正力矩。
     * 对两侧同步量使用同一缩放系数，给 PD+LQR 保留回正余量；
     * 原同步滤波、变化率、限幅及腿长比例仍在缩放前生效。 */
    float desired_scale=1;
    float neutral_error[2]={remainderf(angle_target-state->leg[0].angle,6.28318530718f),
                            remainderf(angle_target-state->leg[1].angle,6.28318530718f)};
    if(!ROBOT_NATIVE_LQR && c.sync_recovery_priority_enable && c.angle_reference_mode==LEG_ANGLE_NEUTRAL &&
       g_balance.enable && g_balance.leg_scale>0 && g_balance.status==1U &&
       neutral_error[0]*neutral_error[1]>0 &&
       pitch[0]*neutral_error[0]>0 && pitch[1]*neutral_error[1]>0) {
        float budget_scale=1;
        for(unsigned side=0;side<2;++side) {
            if(sync_applied[side]*pitch[side]<0)
                budget_scale=fminf(budget_scale,
                    (1-LEG_SYNC_RECOVERY_RESERVE_RATIO)*fabsf(pitch[side])/fabsf(sync_applied[side]));
        }
        float blend=fminf(1,fminf(fabsf(neutral_error[0]),fabsf(neutral_error[1]))/
                               LEG_SYNC_RECOVERY_BLEND_RAD);
        desired_scale=1-blend*(1-budget_scale);
    }
    if(desired_scale<sync_priority_scale) sync_priority_scale=desired_scale;
    else {
        /* Restore authority gently. Deduct movement already consumed by the
         * raw slew, so scale release plus raw movement remains within its
         * existing per-cycle step. Applying a smaller recovery budget is
         * immediate, like a reduced runtime torque limit. */
        float raw_delta=fmaxf(fabsf(sync_applied[0]-sync_previous[0]),
                             fabsf(sync_applied[1]-sync_previous[1]));
        float raw_max=fmaxf(fabsf(sync_applied[0]),fabsf(sync_applied[1]));
        float release=fmaxf(0,sync_rate*dt-raw_delta)/fmaxf(raw_max,1e-6f);
        sync_priority_scale+=fminf(desired_scale-sync_priority_scale,release);
    }
    sync_priority_scale=fmaxf(0,fminf(1,sync_priority_scale));
    sync_priority_active=sync_priority_scale<.999999f &&
        fmaxf(fabsf(sync_applied[0]),fabsf(sync_applied[1]))>1e-6f;
#if ROBOT_LEG_VOLTAGE_PROBE
    /* A pure virtual swing probe, normalized through the same J^T and
     * voltage calibration as normal control. One selected joint requests
     * 2 V; its partner retains the geometry ratio, with zero axial force.
     * Keep this separate from the recorded PD/sync/LQR components. */
    const unsigned probe_side=ROBOT_LEG_PD_TEST_SIDE;
    float probe_gain=0;
    for(unsigned joint=0;joint<2;++joint) {
        float gain=fabsf(state->leg[probe_side].jacobian[3-joint])*
                   joint_out.torque_mv_per_nm[probe_side*2+joint];
        if(!isfinite(gain)) {status=3U;goto stop;}
        probe_gain=fmaxf(probe_gain,gain);
    }
    if(probe_gain<1e-3f || fabsf(wl_leg_voltage_probe_direction)!=1) {status=3U;goto stop;}
    pitch[probe_side]=wl_leg_voltage_probe_direction*fminf(LEG_VOLTAGE_PROBE_PEAK_MV/probe_gain,
                                                     LEG_VOLTAGE_PROBE_MAX_TP_NM);
#endif
    float roll_diff_n = 0.0f;
#if BALANCE_ROLL_ENABLE
    static float roll_rate_filtered;
    if (active && g_balance.enable && state->imu_valid &&
        isfinite(g_balance_roll_rad) && isfinite(g_balance_roll_rate_rad_s)) {
        const float roll_alpha = dt / (BALANCE_ROLL_RATE_FILTER_S + dt);
        roll_rate_filtered += roll_alpha * (g_balance_roll_rate_rad_s - roll_rate_filtered);
        const float roll_err = continuous_deadband(g_balance_roll_rad, BALANCE_ROLL_DEADBAND_RAD);
        roll_diff_n = clamp_symmetric(
            BALANCE_ROLL_KP_N_PER_RAD * roll_err + BALANCE_ROLL_KD_N_S_PER_RAD * roll_rate_filtered,
            BALANCE_ROLL_FORCE_LIMIT_N);
    } else {
        roll_rate_filtered = 0.0f;
    }
#endif
    g_balance_roll_force_n = roll_diff_n;
    for(unsigned side=0;side<2;++side) {
        sync_used[side]=sync_priority_scale*sync_applied[side];
        pitch[side]+=sync_used[side];
#if ROBOT_LEG_PD_TEST_SIDE >= 0
        if (side != ROBOT_LEG_PD_TEST_SIDE) angle_hold[side]=pitch[side]=0;
#endif
        error[side] = target_m - state->leg[side].length;
        error_control[side]=continuous_deadband(error[side],c.length_error_deadband_m);
        float target = c.position_kp * error_control[side];
        if (!isfinite(target)) { status = 3U; goto stop; }
        float desired_speed=clamp_symmetric(target,c.max_speed_m_s);
        if (ROBOT_NATIVE_LQR && wl_remote_leg_extending && wl_robot_control_active)
            desired_speed=leg_height_extension_speed(desired_speed,
                state->leg[side].length-state->leg[side^1U].length);
        /* Smooth the reference, not the whole error: measured velocity must
         * oppose current motion immediately, without another 20 ms delay. */
        if (!active) filtered[side]=0;
        filtered[side]+=dt/(c.filter_tau_s+dt)*(desired_speed-filtered[side]);
        /* Ignore small signed speed noise without adding measurement delay.
         * Outside the band, preserve the measured direction and immediate damping. */
        speed_control[side]=continuous_deadband(state->length_speed_m_s[side],
                                              c.length_speed_deadband_m_s);
        float speed_error=filtered[side]-speed_control[side];
        float next;
        if (ROBOT_NATIVE_LQR) {
            /* 等前馈建立后再学习承重偏置，避免把起立初始的重力落差积分进去。
             * 力偏置限制在+/-4.5N、每秒最多变化3N，目标速度仍限制为0.04m/s。 */
            unsigned ready=fabsf(feedforward-c.feedforward_target_n)<=LEG_HEIGHT_INTEGRAL_SUPPORT_READY_N;
            next=leg_height_integral_candidate(integral[side],speed_error,c.speed_ki,dt,
                LEG_HEIGHT_INTEGRAL_LIMIT_N,LEG_HEIGHT_INTEGRAL_RATE_N_S,ready);
        } else next=c.speed_ki==0 ? 0 : integral[side]+c.speed_ki*speed_error*dt;
        /* 轴向力由四项相加：腿长速度反馈 + 支撑前馈 + 过长反压 + 慢速承重补偿。
         * overlength_force <= 0：超过 target+margin 后主动卸力，允许腿收回。
         * native默认KP=0关闭过长卸力，保留速度反馈在前馈附近调节承重。
         * 手动启用265N/m时，超出阈值10mm约扣2.65N；前馈9N不等于最终9N。
         * 调参时同时看实际腿长、force_requested、force_limit，区分主动减力和限幅。
         * 启动1s渐入只平滑反压建立过程，不是电机运行时限。 */
        overlength_force[side]=-overlength_blend*c.overlength_kp_n_per_m*
            smooth_extension(-error[side]-c.overlength_margin_m,c.overlength_transition_m);
        const float roll_force = (side == 0U) ? -roll_diff_n : roll_diff_n;
        float base = c.speed_kp * speed_error + feedforward + overlength_force[side] + load_applied[side] + roll_force;
        if (!isfinite(next) || !isfinite(base) || !isfinite(base+next)) { status = 3U; goto stop; }
        if (!ROBOT_NATIVE_LQR) next = clamp_symmetric(next,c.max_force_n);
        /* 先按纯轴向分量的可用输出限制支撑力，保留两关节的几何比例。
         * 加入摆角力矩后仍需逐关节限幅，因此这不是最终混合输出的保证。 */
        float force_limit = c.max_force_n;
        for (unsigned joint=0;joint<2;++joint) {
            unsigned index=side*2+joint;
            float gain=fabsf(state->leg[side].jacobian[1-joint])*joint_out.torque_mv_per_nm[index];
            if (!isfinite(gain)) { status=3U; goto stop; }
            if(MotorCommand_UsesCurrent((uint8_t)g_joint_calibration[index].motor_id)) {
                float jac=fabsf(state->leg[side].jacobian[1-joint]);
                float cap=MotorCommand_CurrentTorqueLimitNm((uint8_t)g_joint_calibration[index].motor_id)*g_joint_calibration[index].ratio;
                if(jac>1e-6f) force_limit=fminf(force_limit,cap/jac);
            } else if (gain>1e-6f) force_limit=fminf(force_limit,c.voltage_limit_mv/gain);
        }
        float sum = base+next;
        /* support_only 只把轴向力下限设为0，避免主动拉低机身；它不会关闭
         * 摆角控制，也不会保证有足够的地面支撑力。真正力矩仍受电流上限约束。 */
        float force_floor=c.support_only ? 0.0f : -force_limit;
        if (ROBOT_NATIVE_LQR) {
            /* 先检查纯轴向限幅，再按本拍Tp预测J^T混合输出。
             * 只拒绝加深饱和的积分增量；允许卸力/退积分帮助饱和关节恢复。 */
            float accepted=c.speed_ki==0 ? 0 :
                leg_height_integral_accept(integral[side],next,base,force_floor,force_limit);
            if (!isfinite(accepted)) { status=3U;goto stop; }
            float previous_force=fmaxf(force_floor,fminf(base+integral[side],force_limit));
            float candidate_force=fmaxf(force_floor,fminf(base+accepted,force_limit));
            unsigned joint_allows_integral=1U;
            for(unsigned joint=0;joint<2;++joint) {
                unsigned index=side*2+joint;
                unsigned id=g_joint_calibration[index].motor_id;
                unsigned current=MotorCommand_UsesCurrent((uint8_t)id);
                float cap=JOINT_TORQUE_LIMIT_NM;
                if(current) cap=fminf(cap,MotorCommand_CurrentTorqueLimitNm((uint8_t)id)*g_joint_calibration[index].ratio);
                float jf=state->leg[side].jacobian[1-joint],jt=state->leg[side].jacobian[3-joint];
                float old_tau=jf*previous_force+jt*pitch[side];
                float new_tau=jf*candidate_force+jt*pitch[side];
                float previous_violation=fmaxf(0,fabsf(old_tau)-cap);
                float candidate_violation=fmaxf(0,fabsf(new_tau)-cap);
                if(!current && joint_out.torque_mv_per_nm[index]>1e-6f) {
                    float gain=joint_out.torque_mv_per_nm[index],emf=joint_out.back_emf_mv[index];
                    float old_mv=clamp_symmetric(old_tau,cap)*gain+emf;
                    float new_mv=clamp_symmetric(new_tau,cap)*gain+emf;
                    previous_violation=fmaxf(previous_violation,(fabsf(old_mv)-c.voltage_limit_mv)/gain);
                    candidate_violation=fmaxf(candidate_violation,(fabsf(new_mv)-c.voltage_limit_mv)/gain);
                }
                joint_allows_integral &= candidate_violation<=previous_violation+1e-7f;
            }
            if(c.speed_ki==0 || joint_allows_integral)
                integral[side]=accepted;
        } else {
            /* 历史控制路径保留原积分语义。 */
            if (c.speed_ki == 0 || (sum>=force_floor && sum<=force_limit) ||
                (sum > force_limit && speed_error < 0) || (sum < force_floor && speed_error > 0)) integral[side] = next;
        }
        g_leg_height_integral_n[side]=integral[side];
        force_requested[side]=base+integral[side];
        force_bound[side]=force_limit;
        force_saturated[side]=force_requested[side]>force_limit || force_requested[side]<force_floor;
        force[side] = fmaxf(force_floor,fminf(force_requested[side],force_limit));
        for (unsigned joint = 0; joint < 2; ++joint) {
            /* VMC：关节力矩 = J^T * [轴向力F, 虚拟腿摆矩Tp]。
             * 数组按前/后存放，雅可比列按后/前排列，故这里反向取列。
             * F用N、J长度项用m，乘积得到N*m；Tp本身已是N*m，不再乘腿长。 */
            unsigned index = side*2+joint;
            float requested_torque=state->leg[side].jacobian[1-joint]*force[side] +
                                   state->leg[side].jacobian[3-joint]*pitch[side];
            if (!isfinite(requested_torque)) { status=3U;goto stop; }
            unsigned current=MotorCommand_UsesCurrent((uint8_t)g_joint_calibration[index].motor_id);
            float cap=JOINT_TORQUE_LIMIT_NM;
            if(current) cap=fminf(cap,MotorCommand_CurrentTorqueLimitNm((uint8_t)g_joint_calibration[index].motor_id)*g_joint_calibration[index].ratio);
            torque[index]=clamp_symmetric(requested_torque,cap);
            if (fabsf(requested_torque)>cap) {
                joint_out.saturated=1U;g_balance.saturated=1U;
            }
            if(current) continue;
            joint_out.torque_voltage_mv[index]=torque[index]*joint_out.torque_mv_per_nm[index];
            float mv=joint_out.torque_voltage_mv[index]+joint_out.back_emf_mv[index];
            if (!isfinite(mv)) { status = 3U; goto stop; }
            joint_out.requested_mv[index]=mv;
            joint_out.voltage_mv[index]=(int16_t)(c.direction[index]*clamp_symmetric(mv,c.voltage_limit_mv));
            voltage[g_joint_calibration[index].motor_id-1U]=joint_out.voltage_mv[index];
            if (fabsf(mv)>c.voltage_limit_mv) {
                joint_out.saturated=1U; g_balance.saturated=1U;
            }
        }
    }
    if (g_balance.enable) {
        if (!wl_wheel_output_pair(state,g_balance.torque_nm[0],
                           g_robot_motion.differential_requested_nm,
                          g_balance.wheel_limit_mv,
                          g_balance.back_emf_ratio*(wl_robot_control_active ? wl_robot_startup_blend : 1.0f),voltage)) {
            status=3U;goto stop;
        }
        g_robot_motion.differential_applied_nm=g_wheel_output.applied_differential_nm;
        if (g_wheel_output.saturated) g_balance.saturated=1U;
    } else wl_wheel_output_clear();
    status = 1U;
    active = 1U;
    g_joint_output=joint_out;
    goto send;
stop:
    wl_wheel_output_clear();
    wl_joint_output_clear();
    g_dual_hold.enable = 0U;
    g_balance.enable = 0U;
    g_balance.torque_nm[0]=g_balance.torque_nm[1]=0;
    g_balance.startup_wheel_damping_torque_nm=0;
    for(unsigned i=0;i<6;++i) g_balance.wheel_torque_component_nm[i]=0;
    integral[0] = integral[1] = filtered[0] = filtered[1] = feedforward = 0;
    g_leg_height_integral_n[0]=g_leg_height_integral_n[1]=0;
    load_force[0]=load_force[1]=load_applied[0]=load_applied[1]=0;
    wl_balance_reference_clear();
    overlength_elapsed=0;overlength_blend=0;
    pose_bad_elapsed_ms=0U;
    body_bad_elapsed_ms=0U;
    angle_reference[0]=angle_reference[1]=0;
    g_leg_angle_integral_nm[0]=g_leg_angle_integral_nm[1]=0;
    angle_error[0]=angle_error[1]=pitch[0]=pitch[1]=0;
    angle_hold[0]=angle_hold[1]=lqr_pitch[0]=lqr_pitch[1]=0;
    sync_error_filtered=sync_applied[0]=sync_applied[1]=0;
    sync_used[0]=sync_used[1]=0;sync_priority_scale=1;sync_priority_active=0U;
    sync_difference=sync_speed=sync_target_speed=0;
    for (unsigned i=0;i<8;++i) voltage[i]=0;
    for (unsigned i=0;i<4;++i) torque[i]=0;
    force[0]=force[1]=0;
    error_control[0]=error_control[1]=speed_control[0]=speed_control[1]=0;
    overlength_force[0]=overlength_force[1]=0;
    force_requested[0]=force_requested[1]=force_bound[0]=force_bound[1]=0;
    force_saturated[0]=force_saturated[1]=0U;
    /* 停机后连续三个控制周期尝试发送零输出，发送失败会重新开始计数。 */
    if (active || c.enable) stops=3U;
    active=0U;
send:
    if(active) {
        for(unsigned i=0;i<4;++i) {
            unsigned id=g_joint_calibration[i].motor_id;
            /* 模型关节力矩按传动比换算为轴端力矩；安装方向由电机服务处理。 */
            shaft_torque_nm[id-1U]=torque[i]/g_joint_calibration[i].ratio;
            active_motor_mask|=1U<<(id-1U);
        }
        if(g_balance.enable) {
            shaft_torque_nm[WHEEL_LEFT_CAN_ID-1U]=g_wheel_output.applied_per_side_nm[0];
            shaft_torque_nm[WHEEL_RIGHT_CAN_ID-1U]=g_wheel_output.applied_per_side_nm[1];
            active_motor_mask|=(1U<<(WHEEL_LEFT_CAN_ID-1U))|(1U<<(WHEEL_RIGHT_CAN_ID-1U));
        }
    }
    if (output_owned) {
        /* Wheel-only test owns CAN. Reset leg controller without a second
         * command that would overwrite the wheel voltage in this cycle. */
        stops=0U;
    } else if (MotorCommand_SendOutputs(voltage,shaft_torque_nm,active_motor_mask)!=2U && MOTOR_COMMAND_TX_ENABLED) {
        status=4U;g_dual_hold.enable=0U;g_balance.enable=0U;stops=3U;
        wl_wheel_output_clear();
        wl_joint_output_clear();
        sync_error_filtered=sync_applied[0]=sync_applied[1]=0;
        sync_used[0]=sync_used[1]=0;sync_priority_scale=1;sync_priority_active=0U;
        sync_difference=sync_speed=sync_target_speed=0;
        load_force[0]=load_force[1]=load_applied[0]=load_applied[1]=0;
        wl_balance_reference_clear();
    } else if(stops) --stops;
    /* 输出成功后才更新下一周期的承重慢积分；先预测加入补偿后的关节混合输出，
     * 同时检查轴向上限与摆角/反电动势占用的余量。外部电源限流无法由此识别。 */
    if (!ROBOT_NATIVE_LQR && c.load_enable && status==1U) {
        unsigned ready=state->imu_valid &&
            fabsf(state->body_pitch_rad-pitch_trim)<=ROBOT_STARTUP_ANGLE_ERROR_RAD &&
            fabsf(state->body_pitch_rate_rad_s)<=ROBOT_STARTUP_BODY_RATE_RAD_S &&
            fabsf(feedforward-c.feedforward_target_n)<=ROBOT_STARTUP_SUPPORT_ERROR_N &&
            overlength_blend>=1.0f &&
            (!wl_robot_control_active || wl_robot_startup_phase==ROBOT_STARTUP_BALANCE);
        for (unsigned side=0;side<2;++side) {
            load_frozen[side]=1U;
            if (!ready || joint_out.saturated || g_wheel_output.saturated || force_saturated[side] ||
                fabsf(state->leg[side].angle-angle_target)>LEG_LOAD_MAX_LEG_ERROR_RAD ||
                fabsf(state->angle_speed_rad_s[side])>ROBOT_STARTUP_ANGLE_SPEED_RAD_S ||
                fabsf(state->length_speed_m_s[side])>ROBOT_STARTUP_LENGTH_SPEED_M_S) continue;
            float rate=clamp_symmetric(c.load_ki_n_per_m_s*error_control[side],c.load_rate_n_s);
            float candidate=clamp_symmetric(load_force[side]+rate*dt,c.load_limit_n);
            float candidate_force=force_requested[side]+candidate-load_applied[side];
            if (!isfinite(candidate_force) || candidate_force<0 || candidate_force>force_bound[side]) continue;
            unsigned voltage_ok=1U;
            for (unsigned joint=0;joint<2;++joint) {
                unsigned index=side*2+joint;
                if(MotorCommand_UsesCurrent((uint8_t)g_joint_calibration[index].motor_id)) {
                    float candidate_torque=state->leg[side].jacobian[1-joint]*candidate_force+
                                           state->leg[side].jacobian[3-joint]*pitch[side];
                    float cap=MotorCommand_CurrentTorqueLimitNm((uint8_t)g_joint_calibration[index].motor_id)*g_joint_calibration[index].ratio;
                    voltage_ok &= isfinite(candidate_torque) && fabsf(candidate_torque)<=fminf(cap,JOINT_TORQUE_LIMIT_NM);
                    continue;
                }
                float mv=(state->leg[side].jacobian[1-joint]*candidate_force+
                          state->leg[side].jacobian[3-joint]*pitch[side])*
                         joint_out.torque_mv_per_nm[index]+joint_out.back_emf_mv[index];
                voltage_ok &= isfinite(mv) && fabsf(mv)<=c.voltage_limit_mv;
            }
            if (voltage_ok) {
                load_force[side]=candidate;
                load_frozen[side]=0U;
            }
        }
    }
    if (status || c.enable || g_dual_hold.status==1U) g_dual_hold.status=status;
    g_dual_hold.target_applied_m=status==1U ? target_m : 0;
    g_dual_hold.feedforward_n=feedforward;
    g_dual_hold.overlength_blend=overlength_blend;
    g_dual_hold.sync_angle_difference_rad=sync_difference;
    g_dual_hold.sync_speed_difference_rad_s=sync_speed;
    g_dual_hold.sync_filtered_error_rad=sync_error_filtered;
    g_dual_hold.sync_target_speed_rad_s=sync_target_speed;
    g_dual_hold.sync_priority_scale=sync_priority_scale;
    g_dual_hold.sync_priority_active=sync_priority_active;
    for(unsigned i=0;i<2;++i) {
        g_dual_hold.error_m[i]=error[i];g_dual_hold.force_n[i]=force[i];
        g_dual_hold.length_error_control_m[i]=error_control[i];
        g_dual_hold.length_speed_control_m_s[i]=speed_control[i];
        g_dual_hold.overlength_force_n[i]=overlength_force[i];
        g_dual_hold.force_requested_n[i]=force_requested[i];
        g_dual_hold.force_limit_n[i]=force_bound[i];
        g_dual_hold.force_saturated[i]=force_saturated[i];
        g_dual_hold.angle_reference_rad[i]=angle_reference[i];
        g_dual_hold.angle_error_rad[i]=angle_error[i];g_dual_hold.pitch_torque_nm[i]=pitch[i];
        g_dual_hold.angle_hold_torque_nm[i]=angle_hold[i];
        g_dual_hold.lqr_pitch_torque_nm[i]=lqr_pitch[i];
        g_dual_hold.sync_raw_torque_nm[i]=sync_applied[i];
        g_dual_hold.sync_torque_nm[i]=sync_used[i];
        g_dual_hold.load_force_n[i]=load_applied[i];
        g_dual_hold.load_frozen[i]=load_frozen[i];
    }
    for(unsigned i=0;i<4;++i) g_dual_hold.joint_torque_nm[i]=torque[i];
    for(unsigned i=0;i<8;++i) g_dual_hold.voltage_mv[i]=voltage[i];
    return 1U;
}

