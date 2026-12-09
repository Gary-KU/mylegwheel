#ifndef WHEEL_LEG_INTERNAL_H
#define WHEEL_LEG_INTERNAL_H

#include "wheel_leg_task.h"
#include "wheel_leg_config.h"

#define DEG_TO_RAD 0.017453292519943295f

typedef struct {
    uint16_t raw_ch2;
    uint8_t flags;
    uint32_t source_frame_count;
    uint32_t age_ms;
    float normalized_forward;
} WheelLegMotionInputTrace;

static inline float clamp_symmetric(float x, float limit)
{
    return x > limit ? limit : x < -limit ? -limit : x;
}

/* Subtract the band outside its edges: no force jump when crossing zero. */
static inline float continuous_deadband(float value, float band)
{
    return value > band ? value - band : value < -band ? value + band : 0.0f;
}

/* Positive-part spring with a continuous slope at the onset and transition. */
static inline float smooth_extension(float extension, float width)
{
    if (extension <= 0.0f) return 0.0f;
    if (width > 0.0f && extension < width) return extension * extension / (2.0f * width);
    return extension - 0.5f * width;
}

/* Shared internal task state (owned by wheel_leg_task.c). */
extern uint32_t wl_robot_control_active;
extern RobotStartupPhase wl_robot_startup_phase;
extern float wl_robot_startup_blend;

/* Shared remote leg-height state (owned by wheel_leg_balance.c). */
extern unsigned wl_remote_leg_neutral_ms;
extern unsigned wl_remote_leg_extending;
extern float wl_remote_leg_target_m;
extern float wl_remote_leg_hold_m;
extern WheelLegMotionInputTrace wl_motion_input_trace;

#if ROBOT_LEG_VOLTAGE_PROBE
extern float wl_leg_voltage_probe_direction;
#endif

/* Actuator output stage (wheel_leg_actuator.c). */
void wl_joint_output_clear(void);
int wl_supply_model(float supply, float *effective, float *ratio);
int wl_joint_output_prepare(const WheelLegDebug *state, const DualHoldDebug *c,
                            JointOutputDebug *out);
void wl_wheel_output_clear(void);
int wl_wheel_output_pair(const WheelLegDebug *state, float torque, float differential,
                         float limit, float emf_blend, int16_t voltage[8]);
int wl_wheel_output(const WheelLegDebug *state, float torque, float limit,
                    float emf_blend, int16_t voltage[8]);

/* Balance & motion controller (wheel_leg_balance.c). */
#if ROBOT_NATIVE_LQR && BALANCE_WHEEL_DOB_ENABLE
extern volatile float g_balance_wheel_dob_side_nm[2];
#endif
void wl_balance_reference_clear(void);
void wl_motion_clear(RobotMotionStatus status);
unsigned wl_motion_wheels_stopped(const WheelLegDebug *state);
void wl_motion_update(const WheelLegDebug *state);
int wl_balance_parameters_valid(const BalanceDebug *config);
void wl_balance_update(const WheelLegDebug *state, uint32_t dual_active);

/* Dual-leg support, height & sync controller (wheel_leg_dual_hold.c). */
extern volatile float g_balance_roll_rad;
extern volatile float g_balance_roll_rate_rad_s;
extern volatile float g_balance_roll_force_n;
int wl_dual_parameters_valid(const DualHoldDebug *config);
uint32_t wl_dual_hold(const WheelLegDebug *state, uint32_t output_owned);

/* Bench & isolated diagnostic modes (wheel_leg_bench.c). */
uint32_t wl_wheel_test_output(const WheelLegDebug *state);
#if ROBOT_LEG_PD_TEST_SIDE >= 0
void wl_leg_pd_test_update(const WheelLegDebug *state);
#endif
#if defined(MOTOR_FOC_GROUP_BENCH) && MOTOR_FOC_GROUP_BENCH
void wl_group_bench_step(void);
#endif

/* Task-level fault & stop hooks (wheel_leg_task.c). */
void wl_robot_control_stop(uint32_t status);
void wl_robot_control_record_fault(const WheelLegDebug *state, uint32_t status);

#endif
