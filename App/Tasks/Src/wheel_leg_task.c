/* 5 ms control task entry, robot FSM, remote arming, startup sequencing & trace. */
#include "wheel_leg_internal.h"
#include "wheel_leg_observer.h"
#include "can_task.h"
#include "imu_task.h"
#include "lqr_k.h"
#include "motor_command.h"
#if defined(MOTOR_FOC_GROUP_BENCH) && MOTOR_FOC_GROUP_BENCH
#include "motor_foc.h"
#endif
#include "sbus_receiver.h"
#include "robot_telemetry_service.h"
#include "lqr_startup_record.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stddef.h>
#include <stdlib.h>

/* Optional one-shot commissioning timer; zero at boot disables it.
 * Enforced in the control task, independently of debugger/host latency. */
volatile uint32_t g_robot_bench_limit_ms=ROBOT_CAPTURE_BUILD ? ROBOT_CAPTURE_LIMIT_MS : 0U;
volatile uint32_t g_robot_bench_elapsed_ms;
static uint32_t robot_bench_start_ms, robot_bench_running;
volatile WheelLegDebug g_wheel_leg;
volatile float g_wheel_leg_reference[2][6];
volatile RobotControlDebug g_robot_control = {
#if ROBOT_LEG_PD_TEST_SIDE >= 0
    .feedback_only = 0U,
#else
    .feedback_only = ROBOT_DEFAULT_FEEDBACK_ONLY,
#endif
    .startup_enable = ROBOT_DEFAULT_STARTUP_ENABLE,
    .remote_enable = ROBOT_DEFAULT_REMOTE_ENABLE,
    .remote_on_raw = ROBOT_REMOTE_DEFAULT_ON_RAW,
    .remote_center_raw = ROBOT_REMOTE_DEFAULT_CENTER_RAW,
    .remote_off_raw = ROBOT_REMOTE_DEFAULT_OFF_RAW,
    .remote_tolerance_raw = ROBOT_REMOTE_DEFAULT_TOLERANCE_RAW
};
uint32_t wl_robot_control_active;
static uint32_t remote_armed, remote_off_seen;
RobotStartupPhase wl_robot_startup_phase;
static float robot_startup_elapsed, robot_startup_settle;
float wl_robot_startup_blend;
#if ROBOT_NATIVE_LQR
static float robot_startup_wheel_quiet_s;
#endif
static volatile uint32_t can_transport_fault_pending;

void wl_robot_control_stop(uint32_t status)
{
    if ((g_robot_control.enable || wl_robot_control_active) && !g_robot_control.stop_source)
        g_robot_control.stop_source=ROBOT_STOP_OTHER;
    wl_motion_clear(ROBOT_MOTION_OFF);
    wl_remote_leg_neutral_ms=0;
    wl_remote_leg_target_m=0;
    wl_remote_leg_hold_m=0;
    g_dual_hold.target_applied_m=0;
    wl_balance_reference_clear();
    g_robot_control.enable=0U;
    g_robot_control.status=status;
    g_dual_hold.enable=0U;
    g_balance.enable=0U;
    wl_robot_control_active=0U;
    wl_robot_startup_phase=ROBOT_STARTUP_OFF;
    robot_startup_elapsed=robot_startup_settle=wl_robot_startup_blend=0;
#if ROBOT_NATIVE_LQR
    robot_startup_wheel_quiet_s=0;
#endif
    g_robot_control.startup_phase=ROBOT_STARTUP_OFF;
    g_robot_control.startup_elapsed_s=g_robot_control.startup_settle_s=g_robot_control.startup_blend=0;
    g_robot_control.startup_ready_mask=0U;
    g_balance.startup_wheel_damping_torque_nm=0;
    remote_armed=remote_off_seen=0U;
    g_robot_control.remote_rearm_ready=0U;
    if (g_robot_control.remote_enable==1U && g_robot_control.remote_switch_on)
        g_robot_control.remote_status=3U;
}

/* 通信故障通知只置位，由控制任务在下周期统一停机并清理模式状态。 */
void WheelLeg_NotifyCanTransportFault(void)
{
    can_transport_fault_pending=1U;
}

uint32_t WheelLeg_CanCommunicationStopped(void)
{
    return !can_transport_fault_pending && !g_robot_control.enable && !g_dual_hold.enable &&
           !g_balance.enable && !g_wheel_test.enable && !g_wheel_test.zero_request;
}

static void robot_remote_update(void)
{
    SbusState remote;
    uint32_t mode=g_robot_control.remote_enable;
    uint32_t on=g_robot_control.remote_on_raw, center=g_robot_control.remote_center_raw;
    uint32_t off=g_robot_control.remote_off_raw, tolerance=g_robot_control.remote_tolerance_raw;
    g_robot_control.remote_link_ok=g_robot_control.remote_switch_on=0U;
    g_robot_control.remote_ch5_percent=0;
    if (mode==0U) {
        remote_armed=remote_off_seen=0U;
        g_robot_control.remote_rearm_ready=0U;
        g_robot_control.remote_status=0U;
        return;
    }
    int32_t on_span=on<=2047U && center<=2047U ? (int32_t)on-(int32_t)center : 0;
    int32_t off_span=off<=2047U && center<=2047U ? (int32_t)off-(int32_t)center : 0;
    if (mode>1U || on>2047U || center>2047U || off>2047U ||
        tolerance==0U || tolerance>100U || on_span*off_span>=0 ||
        abs(on_span)<=(int32_t)(2U*tolerance) || abs(off_span)<=(int32_t)(2U*tolerance)) {
        wl_robot_control_stop(3U);
        g_wheel_test.enable=g_wheel_test.zero_request=0U;
        g_robot_control.remote_status=5U;
        return;
    }
    /* 读取一致的遥控快照，并拒绝超时、失控、丢帧及 UART/DMA 故障。
     * Watch 镜像仅供观察，不能作为控制输入。 */
    uint32_t valid=SBUS_GetState(&remote);
    uint32_t raw=remote.frame.channel[ROBOT_REMOTE_CHANNEL_INDEX];
    g_robot_control.remote_ch5_raw=raw;
    g_robot_control.sbus_reject_mask=remote.reject_mask;
    g_robot_control.sbus_frame_count=remote.frame_count;
    g_robot_control.sbus_age_ms=remote.frame_count ? HAL_GetTick()-remote.received_ms : UINT32_MAX;
    if (!valid || raw>2047U) {
        if (g_robot_control.enable || wl_robot_control_active)
            g_robot_control.stop_source=ROBOT_STOP_SBUS;
        wl_robot_control_stop(0U);
        g_wheel_test.enable=g_wheel_test.zero_request=0U;
        g_robot_control.remote_status=1U;
        return;
    }
    g_robot_control.remote_link_ok=1U;
    int32_t delta=(int32_t)raw-(int32_t)center;
    float percent=delta*on_span>=0 ? 100.0f*(float)delta/(float)on_span :
                                  -100.0f*(float)delta/(float)off_span;
    g_robot_control.remote_ch5_percent=clamp_symmetric(percent,100.0f);
    uint32_t upper=abs((int32_t)raw-(int32_t)on)<=(int32_t)tolerance;
    uint32_t off_detent=abs(delta)<=(int32_t)tolerance ||
                        abs((int32_t)raw-(int32_t)off)<=(int32_t)tolerance;
    if (!upper) {
        /* 只有落入上挡容差才允许开启；中/下挡确认关闭并准备再次解锁。
         * 挡位间过渡值也停机，但保留此前已见过关闭挡的记录。 */
        uint32_t off_ready=remote_off_seen || off_detent;
        if (g_robot_control.enable || wl_robot_control_active)
            g_robot_control.stop_source=ROBOT_STOP_CH5;
        wl_robot_control_stop(0U);
        g_wheel_test.enable=g_wheel_test.zero_request=0U;
        remote_off_seen=off_ready;
        g_robot_control.remote_rearm_ready=off_ready;
        g_robot_control.remote_status=2U;
        return;
    }
    g_robot_control.remote_switch_on=1U;
    if (remote_armed && !g_robot_control.enable) {
        /* Manual stop, just like a fault, must not be overwritten by upper. */
        wl_robot_control_stop(g_robot_control.status);
    }
    if (!remote_armed && remote_off_seen) {
        remote_armed=1U;remote_off_seen=0U;
        g_robot_control.remote_rearm_ready=0U;
        g_wheel_test.enable=g_wheel_test.zero_request=0U;
        g_robot_control.enable=1U;
    } else if (!remote_armed) {
        wl_robot_control_stop(g_robot_control.status);
        g_wheel_test.enable=g_wheel_test.zero_request=0U;
        g_robot_control.remote_status=3U;
        return;
    }
    g_robot_control.remote_status=4U;
}

static void robot_startup_update(const WheelLegDebug *state)
{
    /* Native模式的状态机只描述就绪进度：
     * PREPARE：姿态/参考连续达标0.25s；RAMP：保留0.5s过渡并确认双轮停稳；
     * BALANCE：允许摇杆行驶。
     * 三个阶段都执行完整LQR；支撑力和theta参考各自平滑变化，不按状态删除反馈。
     * 普通镜像没有按运行时长自动停机；CH5、反馈故障及倾倒保护仍能停机。 */
    uint32_t ready=0U;
    float forward[2]={0}, gap=0;
    float dt=state->period_ms*.001f;
    if (state->leg_valid[0] && state->leg_valid[1]) {
        float body_target=0,leg_target=g_dual_hold.angle_target_rad;
#if ROBOT_NATIVE_LQR
        /* 就绪判定与真正执行的平衡点一致。配平角非零时，机身和局部腿角
         * 都不应再强制接近0/90度，否则合法目标也可能永远停在PREPARE。 */
        if(g_balance.enable && g_balance.status==1U) {
            body_target=g_balance.pitch_trim_applied_deg*DEG_TO_RAD;
            leg_target-=body_target;
            leg_target+=g_balance_equilibrium_theta_rad;
        }
#endif
        unsigned length_ok=fabsf(state->leg[0].length-state->leg[1].length)<=ROBOT_STARTUP_LENGTH_ERROR_M;
        unsigned pose_ok=state->imu_valid &&
            fabsf(state->body_pitch_rad-body_target)<=ROBOT_STARTUP_ANGLE_ERROR_RAD;
        unsigned speed_ok=state->imu_valid &&
            fabsf(state->body_pitch_rate_rad_s)<=ROBOT_STARTUP_BODY_RATE_RAD_S;
        for(unsigned side=0;side<2;++side) {
            forward[side]=state->leg[side].length*cosf(state->leg[side].angle);
            length_ok &= fabsf(state->leg[side].length-g_dual_hold.target_m)<=ROBOT_STARTUP_LENGTH_ERROR_M;
            pose_ok &= fabsf(state->leg[side].angle-leg_target)<=ROBOT_STARTUP_ANGLE_ERROR_RAD;
            speed_ok &= fabsf(state->angle_speed_rad_s[side])<=ROBOT_STARTUP_ANGLE_SPEED_RAD_S &&
                        fabsf(state->length_speed_m_s[side])<=ROBOT_STARTUP_LENGTH_SPEED_M_S &&
                        state->wheel_valid[side];
        }
        /* Pose readiness controls the native PREPARE handover below. Length,
         * support, velocity and wheel-offset bits remain diagnostics. */
        gap=forward[0]-forward[1];
        if (isfinite(gap) && fabsf(gap)<=ROBOT_STARTUP_GAP_M) ready|=ROBOT_READY_GAP;
        if (length_ok) ready|=ROBOT_READY_LENGTH;
        if (pose_ok) ready|=ROBOT_READY_POSE;
        if (speed_ok) ready|=ROBOT_READY_SPEED;
        if (isfinite(g_dual_hold.feedforward_n) && isfinite(g_dual_hold.feedforward_target_n) &&
            fabsf(g_dual_hold.feedforward_n-g_dual_hold.feedforward_target_n)<=ROBOT_STARTUP_SUPPORT_ERROR_N)
            ready|=ROBOT_READY_SUPPORT;
    }
#if ROBOT_NATIVE_LQR
    /* Check each fresh wheel independently; opposed wheel speeds can cancel
     * in the translational estimate while the robot is still turning. */
    if (wl_motion_wheels_stopped(state)) ready|=ROBOT_READY_WHEELS_STOPPED;
#endif
    g_robot_control.wheel_forward_m[0]=forward[0];g_robot_control.wheel_forward_m[1]=forward[1];
    g_robot_control.wheel_forward_gap_m=gap;
    g_robot_control.startup_ready_mask=ready;
    /* Pure support does not need unused wheel/IMU feedback or a balance ramp.
     * Its original dependency checks remain in wl_balance_update. On restoring
     * real LQR, active preview handling still captures a fresh odometry origin. */
    unsigned output_requested=g_balance.wheel_scale!=0.0f || g_balance.leg_scale!=0.0f || g_balance.back_emf_ratio!=0.0f;
    if (!g_robot_control.startup_enable || !output_requested) {
        wl_robot_startup_phase=ROBOT_STARTUP_BALANCE;
        wl_robot_startup_blend=1.0f;
    } else {
        if (!wl_robot_control_active) {
#if ROBOT_NATIVE_LQR
            wl_robot_startup_phase=ROBOT_STARTUP_PREPARE;
            robot_startup_wheel_quiet_s=0;
#else
            wl_robot_startup_phase=ROBOT_STARTUP_RAMP;
#endif
            robot_startup_elapsed=robot_startup_settle=wl_robot_startup_blend=0;
        }
        if (state->period_ms && state->period_ms<=10U &&
            state->state_valid[0] && state->state_valid[1] &&
            state->lqr_valid[0] && state->lqr_valid[1]) {
            robot_startup_elapsed=fminf(robot_startup_elapsed+dt,3600.0f);
            if (wl_robot_startup_phase==ROBOT_STARTUP_PREPARE) {
#if ROBOT_NATIVE_LQR
                /* Readiness gates motion permission, not balancing output.
                 * Both full LQR rows remain active while pose/reference
                 * preparation and its continuous dwell are incomplete. */
                float pitch_trim=g_balance.enable && g_balance.status==1U ?
                    g_balance.pitch_trim_applied_deg*DEG_TO_RAD : 0;
                float parking_lean=g_balance.enable && g_balance.status==1U ?
                    g_balance.parking_lean_rad+g_balance.motion_lean_rad : 0;
                if(g_balance.enable && g_balance.status==1U)
                    parking_lean=g_balance_equilibrium_theta_rad+g_balance.parking_lean_rad;
                float target=g_dual_hold.angle_target_rad-pitch_trim+parking_lean;
                float tolerance=fmaxf(1e-5f,g_dual_hold.angle_reference_rate_rad_s*dt);
                unsigned references_ready=isfinite(target);
                for(unsigned side=0;side<2;++side) {
                    float reference=g_dual_hold.angle_reference_rad[side];
                    references_ready &= isfinite(reference) &&
                        fabsf(remainderf(reference-target,6.28318530718f))<=tolerance;
                }
                unsigned prepared=(ready&ROBOT_READY_POSE) && references_ready;
                robot_startup_settle=prepared ?
                    fminf(robot_startup_settle+dt,ROBOT_NATIVE_PREPARE_SETTLE_S) : 0;
                if(robot_startup_settle>=ROBOT_NATIVE_PREPARE_SETTLE_S)
                    wl_robot_startup_phase=ROBOT_STARTUP_RAMP;
#else
                wl_robot_startup_phase=ROBOT_STARTUP_RAMP;
#endif
            } else if (wl_robot_startup_phase==ROBOT_STARTUP_RAMP) {
                /* This gate holds off driving only; balance and parking
                 * outputs remain active while the wheels are slowing down. */
                wl_robot_startup_blend=fminf(1.0f,wl_robot_startup_blend+dt/ROBOT_STARTUP_RAMP_S);
#if ROBOT_NATIVE_LQR
                const unsigned stop_ready=ROBOT_READY_POSE|ROBOT_READY_WHEELS_STOPPED;
                robot_startup_wheel_quiet_s=(ready&stop_ready)==stop_ready ?
                    fminf(robot_startup_wheel_quiet_s+dt,BALANCE_MOTION_STOP_DWELL_S) : 0;
                if (wl_robot_startup_blend>=1.0f &&
                    robot_startup_wheel_quiet_s>=BALANCE_MOTION_STOP_DWELL_S)
                    wl_robot_startup_phase=ROBOT_STARTUP_BALANCE;
#else
                if (wl_robot_startup_blend>=1.0f) wl_robot_startup_phase=ROBOT_STARTUP_BALANCE;
#endif
            }
        }
#if ROBOT_NATIVE_LQR
        else robot_startup_wheel_quiet_s=0;
#endif
    }
    g_robot_control.startup_phase=wl_robot_startup_phase;
    g_robot_control.startup_elapsed_s=robot_startup_elapsed;
    g_robot_control.startup_settle_s=robot_startup_settle;
    g_robot_control.startup_blend=wl_robot_startup_blend;
}

static uint32_t robot_control_prepare(const WheelLegDebug *state)
{
    uint32_t enable=g_robot_control.enable;
    /* Keep the existing wheel-only/zeroing path as the exclusive CAN owner. */
    if (g_wheel_test.enable || g_wheel_test.zero_request) {
        if (enable || wl_robot_control_active) wl_robot_control_stop(6U);
        return 0U;
    }
    if (enable>1U) { wl_robot_control_stop(3U); return 0U; }
    if (!enable) {
        if (wl_robot_control_active) wl_robot_control_stop(0U);
        return 0U;
    }
    /* Honour an individual stop while combined output is active; never
     * overwrite that stop with an automatic re-enable on the next cycle. */
    if (wl_robot_control_active && (!g_dual_hold.enable || !g_balance.enable)) {
        wl_robot_control_stop(0U);
        return 0U;
    }
    g_dual_hold.enable=1U;
    g_balance.enable=1U;
    robot_startup_update(state);
    wl_robot_control_active=1U;
    return 1U;
}

/* 在清理控制状态前锁存故障现场；正常停机和后续反馈恢复不覆盖此记录。 */
void wl_robot_control_record_fault(const WheelLegDebug *state, uint32_t status)
{
    uint32_t reason=ROBOT_FAULT_STATE;
    if (status==7U) reason=ROBOT_FAULT_LEG_POSE;
    else if (status==8U) reason=ROBOT_FAULT_BODY_PITCH;
    else if (status==3U) reason=ROBOT_FAULT_PARAMETERS;
    else if (status==4U) reason=ROBOT_FAULT_TX;
    else if (status==5U) reason=ROBOT_FAULT_TX_DISABLED;
    else if (state->status==WHEEL_LEG_BAD_TIMING || !state->period_ms || state->period_ms>10U)
        reason=ROBOT_FAULT_TIMING;
    else if (state->leg_valid[0] && state->leg_valid[1] &&
             (state->leg[0].length<LQR_LEG_MIN_M || state->leg[0].length>LQR_LEG_MAX_M ||
              state->leg[1].length<LQR_LEG_MIN_M || state->leg[1].length>LQR_LEG_MAX_M))
        reason=ROBOT_FAULT_LENGTH_RANGE;
    else if (state->feedback_detail!=WHEEL_LEG_FEEDBACK_OK) reason=ROBOT_FAULT_FEEDBACK;
    else if (!state->leg_valid[0] || !state->leg_valid[1]) reason=ROBOT_FAULT_GEOMETRY;
    /* Preserve the exact failed observer snapshot before STOP or a newer RX
     * page can replace it. Passive offline observations never latch a fault. */
    if (reason==ROBOT_FAULT_FEEDBACK) WheelLeg_LatchFeedbackFailure(state);
    ++g_robot_control.last_fault.count;
    g_robot_control.last_fault.tick_ms=state->tick_ms;
    g_robot_control.last_fault.reason=reason;
    g_robot_control.last_fault.dual_status=g_dual_hold.status;
    g_robot_control.last_fault.balance_status=g_balance.status;
    g_robot_control.last_fault.feedback_detail=state->feedback_detail;
    g_robot_control.last_fault.motor_id=state->feedback_motor_id;
    g_robot_control.last_fault.feedback_ms=state->feedback_ms;
    g_robot_control.last_fault.period_ms=state->period_ms;
    for (unsigned side=0;side<2;++side) {
        g_robot_control.last_fault.leg_length_m[side]=state->leg[side].length;
        g_robot_control.last_fault.leg_valid[side]=state->leg_valid[side];
    }
}

static void robot_control_finish(uint32_t requested, const WheelLegDebug *state)
{
    if (!requested) return;
    if (g_dual_hold.enable && g_balance.enable &&
        g_dual_hold.status==1U && g_balance.status==1U) {
        g_robot_control.status=1U;
    } else {
        uint32_t status=g_dual_hold.status;
        g_robot_control.stop_source=status==4U ? ROBOT_STOP_CAN_TX : ROBOT_STOP_CONTROL_FAULT;
        wl_robot_control_record_fault(state,status);
        wl_robot_control_stop(status>=2U && status<=5U ? status : 2U);
    }
}

typedef char WheelBalanceTraceRowSizeCheck[sizeof(WheelBalanceTraceRow)==180U?1:-1];
typedef char WheelBalanceTracePrefixCheck[offsetof(WheelBalanceTraceRow,raw_ch2)==64U?1:-1];
typedef char WheelBalanceTraceServoPrefixCheck[offsetof(WheelBalanceTraceRow,servo_integral_next_m_s)==128U?1:-1];
volatile WheelBalanceTraceDebug g_balance_trace;
static void balance_trace_capture(const WheelLegDebug *state)
{
    static uint32_t was_active, last_tick;
    uint32_t active=g_robot_control.enable && g_robot_control.status==1U &&
                    g_dual_hold.status==1U && g_balance.status==1U;
    if (!active) { was_active=0U; return; }
    if (!was_active) {
        g_balance_trace.next=g_balance_trace.count=0U;
        last_tick=state->tick_ms-WHEEL_BALANCE_TRACE_PERIOD_MS;
    }
    was_active=1U;
    if ((uint32_t)(state->tick_ms-last_tick)<WHEEL_BALANCE_TRACE_PERIOD_MS) return;
    last_tick=state->tick_ms;
    WheelBalanceTraceRow row={0};
    row.tick_ms=state->tick_ms;
    row.flags=1U | (g_wheel_output.saturated?2U:0U) |
              (g_wheel_output.torque_saturated?4U:0U) |
              (BALANCE_LEG_LQR_TORQUE_LIMIT_NM>0 && fabsf(g_balance.torque_nm[1])>=BALANCE_LEG_LQR_TORQUE_LIMIT_NM?8U:0U) |
              (g_balance.position_locked?16U:0U) |
              ((uint32_t)g_robot_control.startup_phase<<8);
    for (unsigned i=0;i<6;++i) row.state[i]=g_balance.state[i];
    row.position_error_m=g_balance.position_locked ? g_balance.parking_error_m :
                         g_balance.state[2]-g_balance.reference[2];
    row.wheel_requested_nm=g_wheel_output.requested_torque_nm;
    row.wheel_applied_nm=g_wheel_output.applied_torque_nm;
    row.leg_tp_nm=g_balance.torque_nm[1];
    row.motion_component_nm[0]=g_balance.wheel_torque_component_nm[1];
    row.motion_component_nm[1]=g_balance.wheel_torque_component_nm[5];
    for (unsigned side=0;side<2;++side) row.wheel_voltage_mv[side]=g_wheel_output.voltage_mv[side];
    row.leg_length_m=g_balance.leg_length_m;
    row.raw_ch2=wl_motion_input_trace.raw_ch2;
    row.motion_status=(uint8_t)g_robot_motion.command.status;
    row.input_flags=wl_motion_input_trace.flags |
        (g_robot_motion.neutral_ready?WHEEL_TRACE_NEUTRAL_READY:0U) |
        (g_robot_motion.command.status==ROBOT_MOTION_TARGET_READY?WHEEL_TRACE_COMMAND_READY:0U);
    row.source_frame_count=wl_motion_input_trace.source_frame_count;
    row.sbus_age_ms=wl_motion_input_trace.age_ms;
    row.normalized_forward=wl_motion_input_trace.normalized_forward;
    row.requested_forward_m_s=g_robot_motion.command.requested_forward_m_s;
    row.slewed_forward_m_s=g_robot_motion.command.forward_m_s;
    const unsigned reference_indices[4]={0U,2U,3U,4U};
    for(unsigned i=0;i<4;++i) row.reference[i]=g_balance.reference[reference_indices[i]];
    row.parking_goal_m=g_balance.parking_target_m;
    row.bias_offset_m=g_balance_bias.estimated_offset_m;
    row.bias_applied_phi_rad=g_balance_bias.applied_phi_rad;
    row.bias_gate_flags=g_balance_bias.gate_mask;
    row.requested_yaw_rad_s=g_robot_motion.command.requested_turn_rad_s;
    row.slewed_yaw_rad_s=g_robot_motion.command.turn_rad_s;
    row.servo_integral_next_m_s=g_balance_servo.integral_m_s;
    row.servo_blend=g_balance_servo.blend;
    row.servo_wheel_integral_nm=g_balance_servo.wheel_integral_nm;
    row.servo_leg_integral_nm=g_balance_servo.leg_integral_nm;
    row.servo_motion_flags=(g_balance_servo.gate_mask&WHEEL_TRACE_SERVO_GATE_MASK) |
        (g_balance_servo.enable?WHEEL_TRACE_SERVO_ENABLED:0U) |
        (g_balance_servo.active?WHEEL_TRACE_SERVO_ACTIVE:0U) |
        (g_balance_servo.learning?WHEEL_TRACE_SERVO_LEARNING:0U) |
        ((g_balance_motion_reference.phase<<WHEEL_TRACE_MOTION_PHASE_SHIFT)&WHEEL_TRACE_MOTION_PHASE_MASK) |
        (g_balance_motion_reference.enable?WHEEL_TRACE_MOTION_ENABLED:0U) |
        (g_joint_output.saturated?WHEEL_TRACE_JOINT_SATURATED:0U) |
        (g_dual_hold.force_saturated[0]?WHEEL_TRACE_SUPPORT_LEFT_SATURATED:0U) |
        (g_dual_hold.force_saturated[1]?WHEEL_TRACE_SUPPORT_RIGHT_SATURATED:0U);
    for(unsigned side=0;side<2;++side) {
        row.leg_angle_rad[side]=state->leg_valid[side]?state->leg[side].angle:NAN;
        row.leg_angle_speed_rad_s[side]=state->leg_valid[side]?state->angle_speed_rad_s[side]:NAN;
        row.leg_lengths_m[side]=state->leg_valid[side]?state->leg[side].length:NAN;
    }
    row.measured_leg_tp_nm=g_balance_bias.actual_pitch_torque_nm;
    row.parking_blend=g_balance_servo.parking_blend;
    unsigned next=g_balance_trace.next;
    g_balance_trace.rows[next]=row;
    g_balance_trace.next=(next+1U)%WHEEL_BALANCE_TRACE_ROWS;
    if (g_balance_trace.count<WHEEL_BALANCE_TRACE_ROWS) ++g_balance_trace.count;
    ++g_balance_trace.sequence;
}


void WheelLeg_Update(void)
{
    g_robot_control.stop_source=ROBOT_STOP_NONE;
    if(can_transport_fault_pending) {
        if (g_robot_control.enable || wl_robot_control_active)
            g_robot_control.stop_source=ROBOT_STOP_CAN_TRANSPORT;
        wl_robot_control_stop(4U);
        g_wheel_test.enable=g_wheel_test.zero_request=0U;
        can_transport_fault_pending=0U;
#if defined(MOTOR_FOC_GROUP_BENCH) && MOTOR_FOC_GROUP_BENCH
        g_group_bench_arm=0U;
#endif
    }
#if defined(MOTOR_FOC_GROUP_BENCH) && MOTOR_FOC_GROUP_BENCH
    wl_group_bench_step();
    return;
#endif
    MotorCommand_BeginCycle();
    WheelLegDebug out;
    WheelLeg_Observe(&out);
#if ROBOT_LEG_PD_TEST_SIDE >= 0
    /* The test always requires the physical remote OFF->ON sequence. */
    g_robot_control.remote_enable=1U;
#endif
    robot_remote_update();
#if ROBOT_CAPTURE_BUILD
    /* No independent owners or unrecorded launches in this short-run image.
     * Preserve the last trial until exported/rearmed explicitly. */
    g_wheel_test.enable=g_wheel_test.zero_request=0U;
    g_robot_bench_limit_ms=ROBOT_CAPTURE_LIMIT_MS;
    if(g_robot_control.enable && !wl_robot_control_active &&
       g_lqr_record.state!=LQR_RECORD_READY)
        wl_robot_control_stop(0U);
#endif
    if (!g_robot_bench_limit_ms || !g_robot_control.enable) robot_bench_running=0U;
    else {
        uint32_t now=HAL_GetTick();
        if (!robot_bench_running) {
            robot_bench_start_ms=now;robot_bench_running=1U;
        }
        g_robot_bench_elapsed_ms=now-robot_bench_start_ms;
        if (g_robot_bench_limit_ms>60000U || g_robot_bench_elapsed_ms>=g_robot_bench_limit_ms) {
#if ROBOT_CAPTURE_BUILD
            /* Stop and require a fresh physical OFF->ON. The saved trial
             * must also be exported/rearmed before another launch. */
            wl_robot_control_stop(0U);
            robot_bench_running=0U;
#else
            g_robot_control.feedback_only=1U;
            g_robot_bench_limit_ms=0U;robot_bench_running=0U;
#endif
        }
    }
    if (g_robot_control.feedback_only || g_lqr_record.storage_busy) {
        /* Keep feedback acquisition alive, but stop every actuator owner,
         * including independent wheel/zero tests and manual Watch enables.
         * Leaving this mode while CH5 is high still requires OFF/rearm. */
        wl_robot_control_stop(0U);
        g_wheel_test.enable=g_wheel_test.zero_request=0U;
    }
#if ROBOT_LEGS_ONLY_CALIBRATION
    /* Physical CH5 owns both legs; no wheel/LQR/independent wheel owner.
     * MotorFoc also rejects wheel pulses and energizing maintenance. */
    g_balance.enable=0U;
    g_balance.torque_nm[0]=g_balance.torque_nm[1]=0;
    g_wheel_test.enable=g_wheel_test.zero_request=0U;
    g_dual_hold.enable=g_robot_control.enable && !g_robot_control.feedback_only;
    wl_dual_hold(&out,0U);
    if (g_dual_hold.enable && g_dual_hold.status==1U) g_robot_control.status=1U;
    else if (g_robot_control.enable) {
        uint32_t status=g_dual_hold.status;
        wl_robot_control_record_fault(&out,status);
        wl_robot_control_stop(status);
        wl_dual_hold(&out,0U);
    }
    g_wheel_leg=out;
    RobotTelemetry_Capture(&out);
    MotorCommand_EndCycle();
    return;
#endif
#if ROBOT_LEG_PD_TEST_SIDE >= 0
    wl_leg_pd_test_update(&out);
    /* Only an accepted, actively isolated PD test consumes READY. Keep the
     * observer running after its 3-second timeout and physical CH5 stop. */
    if(g_robot_control.enable && g_robot_control.status==1U && g_dual_hold.status==1U)
        LqrStartupRecord_Begin(&out);
    LqrStartupRecord_Capture(&out);
    g_wheel_leg=out;
    RobotTelemetry_Capture(&out);
    MotorCommand_EndCycle();
    return;
#endif
    /* Capture the requested start before validation can reject it. This
     * observes failure only; it does not enable outputs or weaken guards. */
    if(g_robot_control.enable && !g_robot_control.feedback_only && !g_lqr_record.storage_busy)
        LqrStartupRecord_Begin(&out);
    uint32_t robot_requested=robot_control_prepare(&out);
    wl_motion_update(&out);
    if (wl_wheel_test_output(&out)) wl_balance_update(&out,0U);
    else {
        wl_balance_update(&out,g_dual_hold.enable);
        wl_dual_hold(&out,0U);
    }
    robot_control_finish(robot_requested,&out);
    balance_trace_capture(&out);
    LqrStartupRecord_Capture(&out);
    g_wheel_leg = out;
    RobotTelemetry_Capture(&out);
    MotorCommand_EndCycle();
}
