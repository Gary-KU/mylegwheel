/* Actuator output stage: supply voltage model, Nm-to-voltage/current mapping. */
#include "wheel_leg_internal.h"
#include "can_task.h"
#include "joint_calibration.h"
#include "motor_command.h"
#include <math.h>

#if ROBOT_NATIVE_LQR && MYLEGWHEEL_A1_CURRENT && MOTOR_FOC_GROUP_CURRENT && !MOTOR_FOC_GROUP_BENCH
/* Retain the existing trace symbol across controller builds. */
volatile float g_id3_parking_stiction_nm;
#if !BALANCE_WHEEL_DOB_ENABLE
#define ID3_PARKING_STICTION 1
#include "balance_motion_reference.h"
#include "motor_foc.h"
#include "parking_stiction.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

static ParkingStiction left_stiction;

static float parking_left_assist(const WheelLegDebug *state, float base_nm, float cap_nm)
{
    if(!wl_robot_control_active || !g_robot_control.enable ||
       g_robot_control.startup_phase!=ROBOT_STARTUP_BALANCE ||
       !g_robot_control.remote_link_ok || !g_robot_control.remote_switch_on ||
       !g_robot_motion.input_neutral || g_robot_motion.translating ||
       !g_balance.position_locked || !g_balance_motion_reference.enable ||
       g_balance_motion_reference.phase!=BALANCE_MOTION_PARKED ||
       !state->wheel_valid[0] || !state->wheel_valid[1] ||
       !state->imu_valid || !(fabsf(state->wheel_speed_rad_s[1])<=1.0f)) {
        left_stiction=(ParkingStiction){0};
        return 0.0f;
    }

    ParkingStictionSample sample;
    unsigned valid;
    taskENTER_CRITICAL();
    const volatile MotorFocNode *node=&g_motor_foc.node[WHEEL_LEFT_CAN_ID-1U];
    sample=(ParkingStictionSample){node->fast_angle_rad,node->fast_speed_rad_s,node->fast_iq_a,
                                   node->fast_ms,node->fast_count};
    valid=node->fast_valid && node->fast_seen && !node->fast_speed_clipped &&
        node->epoch==g_motor_foc.transport_epoch && node->mode==3U && (node->fast_flags&1U) &&
        !node->faults && !node->board_faults &&
        HAL_GetTick()-node->fast_ms<=MOTOR_FOC_FAST_TIMEOUT_MS;
    taskEXIT_CRITICAL();

    return ParkingStiction_Update(&left_stiction,valid ? &sample : NULL,base_nm,
            MotorCommand_CurrentForTorque(WHEEL_LEFT_CAN_ID,base_nm),
            cap_nm-fabsf(base_nm),state->period_ms);
}
#endif
#endif

volatile WheelOutputDebug g_wheel_output = {
    .torque_ratio_nm_per_v = {WHEEL_LEFT_TORQUE_RATIO, WHEEL_RIGHT_TORQUE_RATIO},
    .supply_voltage_v = WHEEL_SUPPLY_VOLTAGE_V
};


volatile JointOutputDebug g_joint_output;

void wl_joint_output_clear(void)
{
    const JointOutputDebug zero={0};
    g_joint_output=zero;
}

/* ESP32 ADC_Task fallback and common voltage-dependent output ratio.
 * The H723 uses a configured supply value rather than an unconnected ADC. */
int wl_supply_model(float supply, float *effective, float *ratio)
{
    if (!isfinite(supply) || supply<0) return 0;
    *effective=supply<8 ? 12 : supply;
    *ratio=(12-*effective)/10.0f+0.7f;
    return isfinite(*ratio) && *ratio>0;
}

int wl_joint_output_prepare(const WheelLegDebug *state, const DualHoldDebug *c,
                                JointOutputDebug *out)
{
    unsigned legacy=0U;
    for(unsigned i=0;i<4;++i) legacy|=!MotorCommand_UsesCurrent((uint8_t)g_joint_calibration[i].motor_id);
    if(legacy) {
        if (!wl_supply_model(g_wheel_output.supply_voltage_v,
                          &out->effective_supply_voltage_v,&out->output_ratio)) return 0;
    } else out->output_ratio=1.0f;
    for (unsigned i=0;i<4;++i) {
        const JointCalibration *cal=&g_joint_calibration[i];
        unsigned current=MotorCommand_UsesCurrent((uint8_t)cal->motor_id);
        if (!isfinite(cal->ratio) || cal->ratio<=0 ||
            (cal->direction!=1 && cal->direction!=-1)) return 0;
        if(current) {
            if(MotorCommand_CurrentTorqueLimitNm((uint8_t)cal->motor_id)<=0) return 0;
            out->torque_mv_per_nm[i]=0;
        } else {
            if(!isfinite(c->torque_ratio_nm_per_v[i]) || c->torque_ratio_nm_per_v[i]<=0) return 0;
            out->torque_mv_per_nm[i]=1000.0f*out->output_ratio/c->torque_ratio_nm_per_v[i];
        }
        /* State rates are model joint rates, rear/front. Undo encoder
         * calibration to get shaft speed, then express it in the same
         * coordinate as requested torque. Final voltage sign is applied once. */
        float speed=state->joint_speed_rad_s[i/2][1-i%2]*cal->ratio*
                    (float)cal->direction*(float)c->direction[i];
        float s=fabsf(speed);
        float emf=0;
        /* A disabled feedforward term must be true zero, even at rates that
         * would overflow the empirical polynomial. Speed validity still holds. */
        if (!current && c->back_emf_ratio>0)
            emf=c->back_emf_ratio*(0.00008f*s*s*s-0.0035f*s*s+0.2322f*s);
        out->speed_rad_s[i]=speed;
        out->back_emf_mv[i]=1000.0f*(speed<0 ? -emf : emf);
        if (!isfinite(out->torque_mv_per_nm[i]) || (!current && out->torque_mv_per_nm[i]<=0) ||
            !isfinite(speed) || !isfinite(out->back_emf_mv[i])) return 0;
    }
    return 1;
}

static void wheel_output_clear_debug(void)
{
    g_wheel_output.effective_supply_voltage_v=0;
    g_wheel_output.output_ratio=0; g_wheel_output.back_emf_blend=0;
    g_wheel_output.saturated=0U;
    g_wheel_output.requested_torque_nm=g_wheel_output.applied_torque_nm=0;
    g_wheel_output.torque_saturated=0U;
    g_wheel_output.requested_differential_nm=g_wheel_output.applied_differential_nm=0;
    for (unsigned side=0;side<2;++side) {
        g_wheel_output.torque_voltage_mv[side]=0;
        g_wheel_output.requested_per_side_nm[side]=g_wheel_output.applied_per_side_nm[side]=0;
        g_wheel_output.back_emf_mv[side]=0; g_wheel_output.requested_mv[side]=0;
        g_wheel_output.speed_rad_s[side]=0; g_wheel_output.speed_valid[side]=0U;
        g_wheel_output.voltage_mv[side]=0;
        g_wheel_output.requested_iq_a[side]=0;g_wheel_output.current_backend[side]=0U;
    }
}

void wl_wheel_output_clear(void)
{
#if ID3_PARKING_STICTION
    left_stiction=(ParkingStiction){0};
    g_id3_parking_stiction_nm=0.0f;
#endif
    wheel_output_clear_debug();
}

int wl_wheel_output_pair(const WheelLegDebug *state, float torque, float differential, float limit,
                        float emf_blend, int16_t voltage[8])
{
    const WheelOutputDebug c=g_wheel_output;
    const int encoder_direction[2]={WHEEL_LEFT_DIRECTION,WHEEL_RIGHT_DIRECTION};
    const int voltage_direction[2]={WHEEL_LEFT_VOLTAGE_DIRECTION,WHEEL_RIGHT_VOLTAGE_DIRECTION};
    const unsigned id[2]={WHEEL_LEFT_CAN_ID,WHEEL_RIGHT_CAN_ID};
    WheelOutputDebug out={0};
    unsigned legacy_wheel=!MotorCommand_UsesCurrent((uint8_t)id[0]) || !MotorCommand_UsesCurrent((uint8_t)id[1]);
    wheel_output_clear_debug();
    if (!isfinite(torque) || !isfinite(differential) || fabsf(differential)>ROBOT_MOTION_YAW_TORQUE_LIMIT_NM+1e-7f ||
        (legacy_wheel && (!isfinite(limit) || limit<=0 || limit>WHEEL_VOLTAGE_LIMIT_MV ||
        !isfinite(c.supply_voltage_v) || c.supply_voltage_v<0 ||
        !isfinite(emf_blend) || emf_blend<0 || emf_blend>1))) return 0;
    out.back_emf_blend=legacy_wheel?emf_blend:0;
    out.requested_torque_nm=torque;
    out.applied_torque_nm=WHEEL_REQUEST_TORQUE_LIMIT_ENABLED ?
        clamp_symmetric(torque,WHEEL_TORQUE_LIMIT_NM) : torque;
    out.torque_saturated=WHEEL_REQUEST_TORQUE_LIMIT_ENABLED && fabsf(torque)>WHEEL_TORQUE_LIMIT_NM;
    for(unsigned side=0;side<2;++side) if(MotorCommand_UsesCurrent((uint8_t)id[side])) {
        float cap=MotorCommand_CurrentTorqueLimitNm((uint8_t)id[side]);
        if(!isfinite(cap) || cap<=0) return 0;
        if(fabsf(out.applied_torque_nm)>cap) {
            out.applied_torque_nm=clamp_symmetric(out.applied_torque_nm,cap);out.torque_saturated=1U;
        }
    }
    out.saturated=out.torque_saturated;
    torque=out.applied_torque_nm;
    if(!MotorCommand_UsesCurrent((uint8_t)id[0]) || !MotorCommand_UsesCurrent((uint8_t)id[1])) {
        if (!wl_supply_model(c.supply_voltage_v,&out.effective_supply_voltage_v,&out.output_ratio)) return 0;
    } else out.output_ratio=1.0f;
    for (unsigned side=0;side<2;++side) {
        if(MotorCommand_UsesCurrent((uint8_t)id[side])) {
            out.current_backend[side]=1U;
            out.speed_valid[side]=state->wheel_valid[side] && isfinite(state->wheel_speed_rad_s[side]);
            if(out.speed_valid[side]) out.speed_rad_s[side]=encoder_direction[side]*state->wheel_speed_rad_s[side];
            continue; /* 电流后端由 F103 电流 PI 处理电压与反电动势，无需 H7 再补偿。 */
        }
        if (!isfinite(c.torque_ratio_nm_per_v[side]) || c.torque_ratio_nm_per_v[side]<=0) return 0;
        out.torque_voltage_mv[side]=1000.0f*(torque/c.torque_ratio_nm_per_v[side]*out.output_ratio);
        out.speed_valid[side]=state->wheel_valid[side] && isfinite(state->wheel_speed_rad_s[side]);
        if (out.speed_valid[side]) {
            float speed=encoder_direction[side]*state->wheel_speed_rad_s[side];
            float s=fabsf(speed);
            out.speed_rad_s[side]=speed;
            if (emf_blend>0) {
                /* ESP32 Motor_CalcRevVolt2804, evaluated at absolute rad/s. */
                float emf=0.000004f*s*s*s-0.0003f*s*s+0.0266f*s;
                out.back_emf_mv[side]=emf_blend*1000.0f*(speed<0 ? -emf : emf);
            }
        }
        out.requested_mv[side]=out.torque_voltage_mv[side]+out.back_emf_mv[side];
        if (!isfinite(out.torque_voltage_mv[side]) || !isfinite(out.back_emf_mv[side]) ||
            !isfinite(out.requested_mv[side])) return 0;
        if (fabsf(out.requested_mv[side])>limit) out.saturated=1U;
        out.voltage_mv[side]=(int16_t)(voltage_direction[side]*clamp_symmetric(out.requested_mv[side],limit));
    }
    /* 先满足共同平衡力矩，再用两侧都可用的电压/力矩余量分配差动转向。
     * 平衡请求已饱和时转向归零，避免转向挤占维持平衡的输出。 */
    float headroom=ROBOT_MOTION_YAW_TORQUE_LIMIT_NM;
    if(WHEEL_REQUEST_TORQUE_LIMIT_ENABLED)
        headroom=fminf(headroom,fmaxf(0,WHEEL_TORQUE_LIMIT_NM-fabsf(out.applied_torque_nm)));
    for(unsigned side=0;side<2;++side) {
        if(out.current_backend[side]) {
            headroom=fminf(headroom,fmaxf(0,MotorCommand_CurrentTorqueLimitNm((uint8_t)id[side])-fabsf(torque)));
            continue;
        }
        float gain=1000.0f*out.output_ratio/c.torque_ratio_nm_per_v[side];
        headroom=fminf(headroom,fmaxf(0,(limit-fabsf(out.requested_mv[side]))/gain));
    }
    out.requested_differential_nm=differential;
    out.applied_differential_nm=clamp_symmetric(differential,headroom);
    if(fabsf(differential)>headroom) out.saturated=1U;
    for(unsigned side=0;side<2;++side) {
        float direction=side?-1.0f:1.0f;
        out.requested_per_side_nm[side]=out.requested_torque_nm+direction*differential;
        out.applied_per_side_nm[side]=out.applied_torque_nm+direction*out.applied_differential_nm;
#if ROBOT_NATIVE_LQR && BALANCE_WHEEL_DOB_ENABLE
        const float correction=g_balance_wheel_dob_side_nm[side];
        if(isfinite(correction) && correction!=0.0f) {
            float cap=WHEEL_REQUEST_TORQUE_LIMIT_ENABLED ? WHEEL_TORQUE_LIMIT_NM : INFINITY;
            if(out.current_backend[side])
                cap=fminf(cap,MotorCommand_CurrentTorqueLimitNm((uint8_t)id[side]));
            const float requested=out.applied_per_side_nm[side]+correction;
            out.requested_per_side_nm[side]+=correction;
            out.applied_per_side_nm[side]=clamp_symmetric(requested,cap);
            if(out.applied_per_side_nm[side]!=requested) {
                out.torque_saturated=1U;
                out.saturated=1U;
            }
        }
#endif
        if(out.current_backend[side]) {
#if ID3_PARKING_STICTION
            if(side==0U) {
                float cap=MotorCommand_CurrentTorqueLimitNm(WHEEL_LEFT_CAN_ID);
                if(WHEEL_REQUEST_TORQUE_LIMIT_ENABLED) cap=fminf(cap,WHEEL_TORQUE_LIMIT_NM);
                g_id3_parking_stiction_nm=parking_left_assist(state,out.applied_per_side_nm[side],cap);
                out.applied_per_side_nm[side]+=g_id3_parking_stiction_nm;
                out.requested_per_side_nm[side]+=g_id3_parking_stiction_nm;
            }
#endif
            out.requested_iq_a[side]=MotorCommand_CurrentForTorque((uint8_t)id[side],out.applied_per_side_nm[side]);
        } else if(out.applied_per_side_nm[side]!=out.applied_torque_nm) {
            out.torque_voltage_mv[side]+=(out.applied_per_side_nm[side]-out.applied_torque_nm)*
                                         (1000.0f*out.output_ratio/c.torque_ratio_nm_per_v[side]);
            out.requested_mv[side]=out.torque_voltage_mv[side]+out.back_emf_mv[side];
            if(fabsf(out.requested_mv[side])>limit) out.saturated=1U;
            out.voltage_mv[side]=(int16_t)(voltage_direction[side]*clamp_symmetric(out.requested_mv[side],limit));
        }
    }
    /* Publish/apply only after both sides pass numeric validation. */
    g_wheel_output.effective_supply_voltage_v=out.effective_supply_voltage_v;
    g_wheel_output.output_ratio=out.output_ratio; g_wheel_output.saturated=out.saturated;
    g_wheel_output.back_emf_blend=out.back_emf_blend;
    g_wheel_output.requested_torque_nm=out.requested_torque_nm;
    g_wheel_output.applied_torque_nm=out.applied_torque_nm;
    g_wheel_output.torque_saturated=out.torque_saturated;
    g_wheel_output.requested_differential_nm=out.requested_differential_nm;
    g_wheel_output.applied_differential_nm=out.applied_differential_nm;
    for (unsigned side=0;side<2;++side) {
        voltage[id[side]-1U]=out.voltage_mv[side];
        g_wheel_output.requested_per_side_nm[side]=out.requested_per_side_nm[side];
        g_wheel_output.applied_per_side_nm[side]=out.applied_per_side_nm[side];
        g_wheel_output.torque_voltage_mv[side]=out.torque_voltage_mv[side];
        g_wheel_output.back_emf_mv[side]=out.back_emf_mv[side];
        g_wheel_output.requested_mv[side]=out.requested_mv[side];
        g_wheel_output.speed_rad_s[side]=out.speed_rad_s[side];
        g_wheel_output.speed_valid[side]=out.speed_valid[side];
        g_wheel_output.voltage_mv[side]=out.voltage_mv[side];
        g_wheel_output.requested_iq_a[side]=out.requested_iq_a[side];
        g_wheel_output.current_backend[side]=out.current_backend[side];
    }
    return 1;
}

int wl_wheel_output(const WheelLegDebug *state,float torque,float limit,
                        float emf_blend,int16_t voltage[8])
{
    return wl_wheel_output_pair(state,torque,0,limit,emf_blend,voltage);
}
