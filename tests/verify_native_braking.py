"""Check bounded native wheel-torque attenuation with prescribed feedback."""

import ast
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
TASK = ROOT / "App/Tasks/Src/wheel_leg_balance.c"
BASE = ROOT / "tests/verify_wheel_leg_control.py"
FIXTURE = r"""
static const float upright = 1.5707963267948966f;

static void near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 1e-6f);
}

static WheelLegDebug snapshot(float left, float right)
{
    WheelLegDebug state = {.period_ms = 3};
    state.state[0][3] = left;
    state.state[1][3] = right;
    for (unsigned i = 0; i < 2; ++i) {
        state.wheel_valid[i] = state.state_valid[i] = state.lqr_valid[i] = 1;
        state.leg[i].angle = upright;
        state.leg[i].length = .08f;
    }
    return state;
}

static void configure_braking(void)
{
    wl_robot_control_active = 1;
    g_robot_control.startup_phase = ROBOT_STARTUP_BALANCE;
    g_balance_motion_reference.enable = 1;
    balance_motion_reference.phase = BALANCE_MOTION_BRAKING;
    g_robot_motion.command = (RobotMotionCommand){.status = ROBOT_MOTION_TARGET_READY};
}

static void check_braking_bounds(float sign)
{
    configure_braking();
    WheelLegDebug state = snapshot(sign * .2f, sign * .2f);
    float x[6] = {[3] = sign * .2f};
    float reference[6] = {0};
    near(native_braking_adjustment(&state, x, reference, sign * .1f), -sign * .008f);
    near(native_braking_adjustment(&state, x, reference, -sign * .1f), 0);
    near(native_braking_adjustment(&state, x, reference, sign * .008f), -sign * .004f);

    state.state[1][3] = sign * .1f;
    x[3] = sign * .15f;
    near(native_braking_adjustment(&state, x, reference, sign * .1f), -sign * .003f);
    reference[3] = sign * .11f;
    near(native_braking_adjustment(&state, x, reference, sign * .1f), 0);
    reference[3] = sign * .17f;
    near(native_braking_adjustment(&state, x, reference, sign * .1f), 0);

    state = snapshot(sign * .5f, sign * .5f);
    x[3] = sign * .5f;
    reference[3] = 0;
    near(native_braking_adjustment(&state, x, reference, sign * .1f), -sign * .012f);
}

static void check_braking_gates(void)
{
    const float reference[6] = {0};
    float x[6] = {[3] = .2f};
    WheelLegDebug state = snapshot(.2f, .2f);
    configure_braking();

    x[4] = .75f * BALANCE_PARKING_LEAN_POSE_RAD;
    near(native_braking_adjustment(&state, x, reference, .1f), -.004f);
    x[4] = 1.01f * BALANCE_PARKING_LEAN_POSE_RAD;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
    x[4] = 0;
    x[5] = -1.01f * BALANCE_PARKING_LEAN_BODY_RATE_RAD_S;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
    x[5] = 0;
    state.leg[1].angle = upright - 1.01f * BALANCE_NATIVE_BRAKE_LEG_GATE_RAD;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);

    state = snapshot(.5f, -.1f);
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
    state = snapshot(.2f, .2f);
    state.wheel_valid[1] = 0;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
    state.wheel_valid[1] = 1;

    g_robot_motion.command.requested_turn_rad_s = .06f;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
    g_robot_motion.command.requested_turn_rad_s = 0;
    g_robot_motion.command.turn_rad_s = -.06f;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
    g_robot_motion.command.turn_rad_s = 0;

    balance_motion_reference.phase = BALANCE_MOTION_TRACKING;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
    balance_motion_reference.phase = BALANCE_MOTION_PARKED;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
    neutral_post_brake_ms=BALANCE_NEUTRAL_POST_BRAKE_MS;
    near(native_braking_adjustment(&state, x, reference, .1f), -.008f);
    near(native_braking_adjustment(&state, x, reference, -.1f), 0);
    neutral_post_brake_ms=BALANCE_NEUTRAL_POST_BRAKE_FADE_MS/2;
    near(native_braking_adjustment(&state, x, reference, .1f), -.004f);
    g_robot_motion.command.requested_forward_m_s=.1f;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
    g_robot_motion.command.requested_forward_m_s=0;
    neutral_post_brake_ms=0U;
    balance_motion_reference.phase = BALANCE_MOTION_BRAKING;
    g_robot_motion.command.status = ROBOT_MOTION_REMOTE_INVALID;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
    g_robot_motion.command.status = ROBOT_MOTION_TARGET_READY;
    g_balance_motion_reference.enable = 0;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
    g_balance_motion_reference.enable = 1;
    g_robot_control.startup_phase = ROBOT_STARTUP_PREPARE;
    near(native_braking_adjustment(&state, x, reference, .1f), 0);
}

static void verify_native_output(void)
{
    configure_braking();
    wl_balance_reference_clear();
    g_robot_control.startup_enable = 0;
    g_balance.enable = 1;
    g_balance.pitch_trim_deg = 0;
    g_balance.parking_lean_enable = 0;
    g_balance_bias.enable = 0;
    g_balance_servo.enable = 1;
    g_robot_motion.neutral_ready = 1;

    WheelLegDebug state = snapshot(.2f, .2f);
    for (unsigned i = 0; i < 500; ++i)
        wl_balance_update(&state, 1);
    assert(g_balance.status == 1);
    assert(g_balance_motion_reference.phase == BALANCE_MOTION_PARKED);
    assert(!g_balance.motion_damping_active);
    balance_motion_reference.phase = BALANCE_MOTION_BRAKING;
    wl_balance_update(&state, 1);
    assert(g_balance_motion_reference.phase == BALANCE_MOTION_BRAKING);
    assert(g_balance.motion_damping_active);
    const float adjustment = g_balance.motion_damping_torque_nm;
    float base_torque = g_balance_servo.wheel_integral_nm;
    for (unsigned i = 0; i < 6; ++i)
        base_torque += g_balance.wheel_torque_component_nm[i];
    assert(adjustment < 0 && base_torque > 0);
    near(g_balance.torque_nm[0], base_torque + adjustment);

    /* Follow an actual neutral capture through the lock and into the guard. */
    balance_motion_reference.neutral_capture_pending=1U;
    wl_balance_update(&state,1);
    assert(neutral_post_brake_ms==BALANCE_NEUTRAL_POST_BRAKE_MS);
    state=snapshot(0.0f,0.0f);
    state.imu_valid=1U;
    for(unsigned i=0;i<80U;++i) wl_balance_update(&state,1);
    assert(g_balance_motion_reference.phase==BALANCE_MOTION_PARKED);
    assert(neutral_post_brake_ms>0 && neutral_post_brake_ms<BALANCE_NEUTRAL_POST_BRAKE_MS);
    g_robot_motion.command.requested_forward_m_s=.1f;
    wl_balance_update(&state,1);
    assert(neutral_post_brake_ms==0U);

    state.state_valid[1] = 0;
    wl_balance_update(&state, 1);
    assert(g_balance.status != 1);
    assert(!g_balance.motion_damping_active && g_balance.motion_damping_torque_nm == 0);
}

#if BALANCE_WHEEL_DOB_ENABLE
static void check_forward_neutral_brake(void)
{
    WheelLegDebug state=snapshot(.15f,.15f);
    state.imu_valid=1U;
    float x[6]={[3]=.15f};
    float reference[6]={0};
    near(forward_neutral_braking_adjustment(&state,x,reference,.015f),-.019f);
    near(forward_neutral_braking_adjustment(&state,x,reference,.07f),-.022f);
    near(forward_neutral_braking_adjustment(&state,x,reference,-.008f),0.0f);
    state.state[0][3]=state.state[1][3]=x[3]=.08f;
    near(forward_neutral_braking_adjustment(&state,x,reference,.015f),-.0176f);
    state.state[0][3]=state.state[1][3]=x[3]=.15f;
    reference[3]=.14f;
    near(forward_neutral_braking_adjustment(&state,x,reference,.015f),0.0f);
    reference[3]=0.0f;
    state.state[1][3]=-.15f;
    near(forward_neutral_braking_adjustment(&state,x,reference,.015f),0.0f);
    state=snapshot(-.15f,-.15f);
    state.imu_valid=1U;
    x[3]=-.15f;
    near(forward_neutral_braking_adjustment(&state,x,reference,-.015f),0.0f);
    state=snapshot(.15f,.15f);
    state.imu_valid=1U;
    x[3]=.15f;
    x[4]=BALANCE_PARKING_LEAN_POSE_RAD;
    near(forward_neutral_braking_adjustment(&state,x,reference,.015f),0.0f);
}

static void check_neutral_brake_after_rejoin_permission_clears(float speed)
{
    configure_braking();
    wl_balance_reference_clear();
    g_balance.enable=1;
    g_robot_control.startup_enable=1;
    g_robot_motion.neutral_ready=1;
    WheelLegDebug state=snapshot(speed,speed);
    state.imu_valid=1;
    /* The motion governor has already revoked rejoining the old direction. */
    balance_motion_reference=(BalanceMotionReferenceState){
        .initialized=1, .phase=BALANCE_MOTION_BRAKING, .drive_sign=0
    };
    wl_balance_update(&state,1);
    assert(g_balance.status==1 && balance_motion_reference.neutral_capture_pending);
    assert(neutral_stop_direction==(speed>0 ? 1 : -1));
    if(speed>0)
        assert(g_balance.motion_damping_torque_nm<0.0f && g_balance.torque_nm[0]<0.0f);
    else
        near(g_balance.motion_damping_torque_nm,0.0f);
    wl_balance_update(&state,0);
    assert(neutral_stop_direction==0);
}

static void check_independent_dob(void)
{
    configure_braking();
    wl_balance_reference_clear();
    g_balance.enable=1;
    g_robot_control.startup_enable=1;
    WheelLegDebug state=snapshot(0,0);
    int16_t voltage[8]={0};

    g_wheel_output.applied_per_side_nm[0]=0.04f;
    g_wheel_output.applied_per_side_nm[1]=-0.02f;
    wl_balance_update(&state,1);
    assert(g_balance.status==1);
    const float alpha=-expm1f(-BALANCE_WHEEL_DOB_BW_RAD_S*0.003f);
    near(g_balance_wheel_dob_side_nm[0],BALANCE_WHEEL_DOB_GAIN*alpha*0.04f);
    near(g_balance_wheel_dob_side_nm[1],BALANCE_WHEEL_DOB_GAIN*alpha*-0.02f);
    const float left=g_balance_wheel_dob_side_nm[0];
    const float right=g_balance_wheel_dob_side_nm[1];
    assert(wl_wheel_output_pair(&state,WHEEL_TORQUE_LIMIT_NM,0,
                                WHEEL_VOLTAGE_LIMIT_MV,0,voltage));
    near(g_wheel_output.applied_per_side_nm[0],WHEEL_TORQUE_LIMIT_NM);
    near(g_wheel_output.requested_per_side_nm[0],WHEEL_TORQUE_LIMIT_NM+left);
    near(g_wheel_output.applied_per_side_nm[1],WHEEL_TORQUE_LIMIT_NM+right);
    assert(g_wheel_output.torque_saturated && g_wheel_output.saturated);

    state.wheel_valid[1]=0;
    wl_balance_update(&state,1);
    assert(g_balance_wheel_dob_side_nm[0]>0.0f);
    near(g_balance_wheel_dob_side_nm[1],0.0f);
    wl_balance_update(&state,0);
    near(g_balance_wheel_dob_side_nm[0],0.0f);
    near(g_balance_wheel_dob_side_nm[1],0.0f);
}
#endif

int main(void)
{
#if BALANCE_WHEEL_DOB_ENABLE
    check_independent_dob();
    check_forward_neutral_brake();
    check_neutral_brake_after_rejoin_permission_clears(.20f);
    check_neutral_brake_after_rejoin_permission_clears(-.20f);
    puts("PASS: independent wheel DOB and forward-only braking after the motion rejoin permission clears");
#else
    check_braking_bounds(1);
    check_braking_bounds(-1);
    check_braking_gates();
    verify_native_output();
    puts("PASS: native braking attenuation, mirrored bounds and gates, applied torque and telemetry");
#endif
}
"""


def main():
    base = ast.parse(BASE.read_text(encoding="utf-8"))
    strings = {
        node.targets[0].id: node.value.value
        for node in base.body
        if isinstance(node, ast.Assign)
        and isinstance(node.targets[0], ast.Name)
        and isinstance(node.value, ast.Constant)
        and isinstance(node.value.value, str)
    }
    harness = strings["harness"].split("int main(void) {")[0]

    with tempfile.TemporaryDirectory(prefix="native_braking_") as temp:
        work = Path(temp)
        (work / "runtime.h").write_text(strings["runtime"], encoding="utf-8")
        for name in ("main.h", "FreeRTOS.h", "task.h", "bsp_fdcan.h"):
            (work / name).write_text('#include "runtime.h"\n', encoding="utf-8")
        case = work / "test.c"
        case.write_text(harness + f'\n#include "{TASK.as_posix()}"\n' + FIXTURE,
                        encoding="utf-8")
        includes = (
            "App/Tasks/Inc", "App/Services/Inc", "App/Protocol/Inc",
            "Control/WheelLeg/Inc", "tests/support/wheel_leg/Inc",
        )
        sources = (
            "App/Protocol/Src/robot_motion_command.c",
            "App/Tasks/Src/wheel_leg_task.c",
            "App/Tasks/Src/wheel_leg_actuator.c",
            "App/Tasks/Src/wheel_leg_dual_hold.c",
            "App/Tasks/Src/wheel_leg_bench.c",
            "App/Tasks/Src/wheel_leg_observer.c",
            "App/Services/Src/motor_command.c",
            "Control/WheelLeg/Src/lqr_k.c",
            "Control/WheelLeg/Src/leg_pos.c",
            "tests/support/wheel_leg/Src/wheel_leg_control.c",
            "tests/support/wheel_leg/Src/leg_trajectory.c",
        )
        for flags in ([], ["-DBALANCE_WHEEL_DOB_ENABLE=1", "-DWHEEL_REQUEST_TORQUE_LIMIT_ENABLED=1"]):
            exe = work / ("dob.exe" if flags else "braking.exe")
            subprocess.run([
                "gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                "-DROBOT_NATIVE_LQR=1", "-DROBOT_LEGS_ONLY_CALIBRATION=0",
                "-DMOTOR_COMMAND_TX_ENABLED=1", "-DBALANCE_NATIVE_COM_OFFSET_M=0.0f", *flags,
                "-I", str(work), *[f"-I{ROOT / directory}" for directory in includes],
                str(case), *[str(ROOT / source) for source in sources], "-lm", "-o", str(exe),
            ], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
