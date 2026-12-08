"""Exercise late ID1 references and STOP timing using the real H7 group sender."""
import ast
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
FIXTURE = r"""
#include "runtime.h"
#include "motor_foc.c"
_Static_assert(MOTOR_FOC_TARGET_PERIOD_MS == 2U, "vehicle control period");
_Static_assert(MOTOR_FOC_COMMAND_PERIOD_MS == 2U, "CAN group period");
_Static_assert(GROUP_TARGET_LIMIT_MS == 7U && GROUP_RELEASE_LIMIT_MS == 8U,
               "vehicle target age and release protection");
#include <stdio.h>

FDCAN_HandleTypeDef hfdcan1;
unsigned critical;
volatile FdcanDeadlineDebug g_fdcan_deadline;
const JointCalibration g_joint_calibration[JOINT_CALIBRATION_COUNT] = {{0}};
static uint32_t now_us, frame_count, frame_id;
static uint8_t frame[8];

uint32_t HAL_GetTick(void) { return now_us / 1000U; }
uint32_t HAL_FDCAN_GetTimestampCounter(const FDCAN_HandleTypeDef *can)
{
    assert(can == &hfdcan1);
    return (uint16_t)now_us;
}

uint32_t CAN_CommunicationBlocked(void) { return 0U; }
void JointCalibration_Apply(MotorFeedback *feedback) { (void)feedback; }
void FdcanDeadline_Init(void) {}
void FdcanDeadline_AbortAll(void) {}
uint32_t FdcanDeadline_TakeExpired(void) { return 0U; }

HAL_StatusTypeDef Fdcan_SendBounded(const FDCAN_TxHeaderTypeDef *header, const uint8_t data[8])
{
    assert(header->Identifier == GROUP_CURRENT_BASE || header->Identifier == GROUP_CURRENT_BASE + 1U);
    assert(header->IdType == FDCAN_STANDARD_ID && header->DataLength == FDCAN_DLC_BYTES_8);
    assert(header->FDFormat == FDCAN_CLASSIC_CAN);
    ++frame_count;
    frame_id = header->Identifier;
    memcpy(frame, data, sizeof(frame));
    return HAL_OK;
}

static void reset(void)
{
    MotorFoc_Init();
    now_us = frame_count = 0U;
    failure_active_mask = MOTOR_FOC_NODE_MASK;
    for (unsigned slot = 0U; slot < 8U; ++slot) {
        if (!selected(slot)) continue;
        g_motor_foc.node[slot].epoch = g_motor_foc.transport_epoch;
        g_motor_foc.node[slot].session_ready = 1U;
        g_motor_foc.node[slot].inhibit = 0U;
    }
}

static void publish(uint32_t at_us)
{
    const int16_t targets[8] = {100, -150, 200, 0, -250, 300, -350, 0};
    now_us = at_us;
    assert(send_group_currents(MOTOR_FOC_NODE_MASK, targets, HAL_GetTick(),
                               g_motor_foc.transport_epoch, failure_events));
    assert(!critical);
}

static void reference(uint32_t at_us, uint8_t sequence, unsigned age_us)
{
    uint8_t fast[7] = {0};
    fast[5] = sequence;
    now_us = at_us + age_us;
    assert(MotorFoc_OnGroupFast(COMPACT_FAST_BASE + 1U, fast, HAL_GetTick(), (uint16_t)at_us));
    assert(!critical);
}

static void expect_frame(unsigned count, unsigned group, unsigned sequence)
{
    assert(frame_count == count);
    assert(frame_id == GROUP_CURRENT_BASE + group);
    assert(GroupCurrent_Get(frame + 6U) == sequence);
    assert((int16_t)GroupCurrent_Get(frame) == (group == 0U ? 100 : -250));
}

static void retry_owed_group(void)
{
    reset();
    /* A's receive age crosses the wrapping 16-bit CAN timestamp counter. */
    publish(65300U);
    reference(65510U, 1U, 175U);
    expect_frame(1U, 0U, 0U);

    reference(66510U, 2U, 176U);
    assert(frame_count == 1U && g_motor_foc_phase_tx.late_reference[1] == 1U);
    reference(66650U, 2U, 10U);  /* Duplicate ID1 cannot open a slot. */
    assert(frame_count == 1U);

    reference(67510U, 3U, 50U);
    expect_frame(2U, 1U, 0U);
    reference(68510U, 4U, 176U);
    assert(frame_count == 2U && g_motor_foc_phase_tx.late_reference[0] == 1U);
    reference(69510U, 5U, 50U);
    expect_frame(3U, 0U, 1U);

    publish(70000U);
    reference(70510U, 6U, 50U);
    expect_frame(4U, 1U, 1U);
    assert(g_motor_foc_command_timing[0].max_gap_ms == 4U);
    assert(g_motor_foc_command_timing[4].max_gap_ms == 3U);
    assert(!g_motor_foc.stop_request);
}

static void deadline_still_stops(void)
{
    reset();
    publish(9700U);
    reference(10000U, 1U, 50U);
    expect_frame(1U, 0U, 0U);
    reference(11000U, 2U, 50U);
    expect_frame(2U, 1U, 0U);

    for (unsigned i = 2U; i < 8U; ++i) {
        /* Refresh the controller target so only the release watchdog can trip. */
        if (i == 5U) publish(14700U);
        reference(10000U + i * 1000U, (uint8_t)(i + 1U), 176U);
        assert(frame_count == 2U && !g_motor_foc.stop_request);
    }
    reference(18000U, 9U, 50U);
    assert(frame_count == 2U && g_motor_foc.stop_request == 1U);
    assert(g_motor_foc_failure.reason == MOTOR_FOC_FAILURE_TX_DEADLINE);
    assert(g_motor_foc_phase_tx.late_reference[0] == 6U);
    assert(g_motor_foc_phase_tx.missed_phase == 1U);
    assert(g_motor_foc_phase_tx.stale_target == 0U);
    assert(g_motor_foc_phase_tx.deadline_group == 0U);
    assert(g_motor_foc_phase_tx.deadline_release_age_ms == 8U);
}

static void target_freshness_still_stops(void)
{
    reset();
    publish(1000U);
    reference(1100U, 1U, 50U);
    reference(2100U, 2U, 50U);
    publish(5000U); /* A 4 ms iteration must not add another control period. */
    assert(g_motor_foc_phase_tx.max_publish_gap_ms[0] == 4U);
    assert(g_motor_foc_phase_tx.max_publish_gap_ms[1] == 4U);
    reference(5100U, 3U, 50U);
    reference(6100U, 4U, 50U);
    reference(11100U, 5U, 50U);
    expect_frame(5U, 0U, 2U);
    assert(!g_motor_foc.stop_request);
    reference(12000U, 6U, 50U);
    assert(frame_count == 5U && g_motor_foc.stop_request == 1U);
    assert(g_motor_foc_failure.reason == MOTOR_FOC_FAILURE_TX_DEADLINE);
    assert(g_motor_foc_phase_tx.stale_target == 1U);
    assert(g_motor_foc_phase_tx.missed_phase == 0U);
    assert(g_motor_foc_phase_tx.deadline_group == 1U);
    assert(g_motor_foc_phase_tx.deadline_target_age_ms == 7U);
    assert(g_motor_foc_phase_tx.deadline_release_age_ms == 6U);
}

int main(void)
{
    retry_owed_group();
    deadline_still_stops();
    target_freshness_still_stops();
    puts("PASS: late anchors retain phase, 7 ms stale targets and 8 ms missed releases still stop");
    return 0;
}
"""


def main():
    tree = ast.parse((ROOT / "tests/verify_wheel_leg_control.py").read_text(encoding="utf-8"))
    runtime = next(
        ast.literal_eval(node.value)
        for node in tree.body
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "runtime" for target in node.targets)
    )
    runtime = runtime.replace(
        "#define HAL_OK 0",
        "typedef int HAL_StatusTypeDef;\n"
        "uint32_t HAL_FDCAN_GetTimestampCounter(const FDCAN_HandleTypeDef *);\n"
        "#define HAL_OK 0",
    )

    with tempfile.TemporaryDirectory(prefix="lqr_group_late_reference_") as directory:
        work = Path(directory)
        (work / "runtime.h").write_text(runtime, encoding="utf-8")
        for header in ("main.h", "FreeRTOS.h", "task.h", "bsp_fdcan.h"):
            (work / header).write_text('#include "runtime.h"\n', encoding="utf-8")
        (work / "test.c").write_text(FIXTURE, encoding="utf-8")
        inputs = [work, *(ROOT / folder for folder in (
            "App/Services/Inc",
            "App/Services/Src",
            "App/Tasks/Inc",
            "BSP/Peripherals/Inc",
        ))]
        command = [
            "gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
            "-DMYLEGWHEEL_A1_CURRENT=1", "-DMOTOR_FOC_GROUP_CURRENT=1",
            *(f"-I{path}" for path in inputs),
        ]
        binary = work / "test.exe"
        subprocess.run([*command, str(work / "test.c"), "-lm", "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
