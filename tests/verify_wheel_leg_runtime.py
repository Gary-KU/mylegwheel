"""Host regression for task scheduling and nonintrusive DWT diagnostics."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
RUNTIME = r'''
#ifndef RUNTIME_STUB_H
#define RUNTIME_STUB_H
#include <assert.h>
#include <stdint.h>
#include <stddef.h>
typedef uint32_t TickType_t;
typedef uint32_t StackType_t;
typedef struct { uint32_t CTRL, CYCCNT; } FakeDwt;
typedef struct { uint32_t DEMCR; } FakeCoreDebug;
extern FakeDwt fake_dwt;
extern FakeCoreDebug fake_core;
extern uint32_t SystemCoreClock;
#if TEST_DWT
#define DWT (&fake_dwt)
#define CoreDebug (&fake_core)
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define DWT_CTRL_NOCYCCNT_Msk (1U << 25)
#define CoreDebug_DEMCR_TRCENA_Msk (1U << 24)
#endif
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define pdPASS 1
typedef struct { uint32_t before, stack_free_min_bytes, after; } WheelLegDebug;
extern volatile WheelLegDebug g_wheel_leg;
void WheelLeg_Update(void);
void WheelLeg_ObserveBetweenControls(void);
void WheelLeg_Task_Create(void);
void LqrStartupRecord_Init(void);
TickType_t xTaskGetTickCount(void);
unsigned uxTaskGetStackHighWaterMark(void *task);
void vTaskDelayUntil(TickType_t *last, TickType_t period);
int xTaskCreate(void (*fn)(void *), const char *name, unsigned stack,
                void *argument, unsigned priority, void *handle);
void Error_Handler(void);
#endif
'''
HARNESS = r'''
#include "runtime_stub.h"
#include "wheel_leg_runtime.h"
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "wheel_leg_runtime.c"

FakeDwt fake_dwt;
FakeCoreDebug fake_core;
uint32_t SystemCoreClock = 400000000U;
volatile WheelLegDebug g_wheel_leg;
static jmp_buf task_exit;
static void (*created_task)(void *);
static unsigned create_ok=1U, create_calls, record_inits, errors;
static uint32_t now, work_cycles, stack_cycles, work_ticks, first_counter;
static uint32_t observe_cycles, observe_ticks;
static unsigned update_calls, observe_calls, stack_calls, stop_after, disable_counter;
static uint32_t scan_ticks[8], update_times[512], observe_times[1536];

void LqrStartupRecord_Init(void) { ++record_inits; }
int xTaskCreate(void (*fn)(void *), const char *name, unsigned stack,
                void *argument, unsigned priority, void *handle) {
    assert(fn && !strcmp(name,"wheel_leg") && stack==1024U);
    assert(!argument && priority==4U && !handle);
    created_task=fn; ++create_calls; return create_ok;
}
void Error_Handler(void) { ++errors; }
TickType_t xTaskGetTickCount(void) { return now; }
void WheelLeg_Update(void) {
    if (update_calls==stop_after) longjmp(task_exit,1);
    assert(update_calls<512U);
    if (!update_calls) first_counter=fake_dwt.CYCCNT;
    update_times[update_calls++]=now;
    now+=work_ticks;
    fake_dwt.CYCCNT+=work_cycles;
    if (disable_counter) fake_dwt.CTRL&=~1U;
}
void WheelLeg_ObserveBetweenControls(void) {
    assert(observe_calls<1536U);
    observe_times[observe_calls++]=now;
    now+=observe_ticks;
    fake_dwt.CYCCNT+=observe_cycles;
}
unsigned uxTaskGetStackHighWaterMark(void *task) {
    assert(!task && stack_calls<8U);
    scan_ticks[stack_calls]=now; ++stack_calls;
    fake_dwt.CYCCNT+=stack_cycles;
    return 512U-stack_calls;
}
void vTaskDelayUntil(TickType_t *last, TickType_t period) {
    assert(period>0U && period<=5U);
    TickType_t next=*last+period;
    if ((int32_t)(next-now)>0) {
        uint32_t advance=next-now;
        fake_dwt.CYCCNT+=(uint32_t)((uint64_t)advance*SystemCoreClock/1000U);
        now=next;
    }
    *last=next;
}
static void reset(void) {
    now=0U;work_cycles=40000U;stack_cycles=8000U;work_ticks=0U;
    observe_cycles=80000U;observe_ticks=0U;
    update_calls=observe_calls=stack_calls=disable_counter=0U;
    fake_dwt.CTRL=0x10U; fake_dwt.CYCCNT=0xfedcba98U;fake_core.DEMCR=0x20U;
    SystemCoreClock=400000000U;
    g_wheel_leg.before=0x1234U;g_wheel_leg.after=0x5678U;
    g_wheel_leg.stack_free_min_bytes=0U;
}
static void run(unsigned count) {
    stop_after=count;
    if (!setjmp(task_exit)) created_task(NULL);
    assert(update_calls==count);
    assert(g_wheel_leg.before==0x1234U && g_wheel_leg.after==0x5678U);
}
static void group_vehicle_schedule(void) {
    reset();run(336U);
    assert(observe_calls==168U && g_wheel_leg_runtime.skipped_observation_slots==0U);
    for(unsigned i=0U;i<336U;++i) assert(update_times[i]==3U*i);
    for(unsigned i=0U;i<168U;++i) assert(observe_times[i]==6U*i+2U);
    /* 334 controls + 167 extra observations in 1002 ms = 500 Hz. */
    assert(update_times[333]==999U && observe_times[166]==998U);
    assert(update_times[334]==1002U && observe_times[167]==1004U);
    assert(stack_calls==2U && scan_ticks[0]==0U && scan_ticks[1]==1002U);

    reset();now=100U;work_ticks=4U;run(2U);
    assert(update_times[0]==100U && update_times[1]==107U);
    assert(observe_calls==1U && observe_times[0]==106U);

    reset();now=100U;work_ticks=3U;run(2U);
    assert(update_times[1]==103U && observe_calls==0U);
    assert(g_wheel_leg_runtime.skipped_observation_slots==1U);

    reset();observe_ticks=1U;run(4U);
    assert(update_times[0]==0U && update_times[1]==3U &&
           update_times[2]==6U && update_times[3]==9U);
    assert(observe_calls==2U && observe_times[0]==2U && observe_times[1]==8U);
    assert(g_wheel_leg_runtime.skipped_observation_slots==0U);

    reset();observe_ticks=2U;run(4U);
    assert(update_times[0]==0U && update_times[1]==4U &&
           update_times[2]==7U && update_times[3]==11U);
    assert(observe_calls==2U && observe_times[0]==2U && observe_times[1]==9U);

    reset();now=UINT32_MAX-2U;run(4U);
    assert(update_times[1]==0U && update_times[2]==3U && update_times[3]==6U);
    assert(observe_times[0]==UINT32_MAX && observe_times[1]==5U);

#if TEST_DWT
    reset();run(2U);
    assert(g_wheel_leg_runtime.samples==2U && g_wheel_leg_runtime.last_us==100U);
    runtime_counter_init();
    runtime_record_cycles(1200000U,400000000U);
    assert(g_wheel_leg_runtime.budget_overruns==0U);
    runtime_record_cycles(1200001U,400000000U);
    assert(g_wheel_leg_runtime.budget_overruns==1U);
#endif
}

int main(void) {
    const unsigned expected_control_period=TEST_GROUP_BENCH ? 2U :
                                           (TEST_GROUP_VEHICLE ? 3U : 5U);
    assert(WHEEL_LEG_CONTROL_PERIOD_MS==expected_control_period);
    assert(WHEEL_LEG_STACK_SAMPLE_PERIOD_MS==1000U);
    WheelLeg_Task_Create();
    assert(create_calls==1U && record_inits==1U && errors==0U);
    create_ok=0U;WheelLeg_Task_Create();assert(errors==1U && record_inits==2U);
    create_ok=1U;

    if (TEST_GROUP_BENCH) {
        reset();run(500U);
        assert(update_times[0]==0U && update_times[499]==998U);
        assert(observe_calls==0U && g_wheel_leg_runtime.skipped_observation_slots==0U);
        for (unsigned i=0U;i<500U;++i) assert(update_times[i]==2U*i);
        puts("Group bench keeps its 2ms schedule without intermediate reads");
        return 0;
    }
    if (TEST_GROUP_VEHICLE) {
        group_vehicle_schedule();
        puts("Group vehicle keeps 3ms control and averages 500Hz observation");
        return 0;
    }

    reset();uint32_t initial=fake_dwt.CYCCNT;
    run(202U);
    assert(first_counter==initial); /* Task startup must preserve the shared counter. */
    assert(stack_calls==2U && scan_ticks[0]==0U && scan_ticks[1]==1000U);
    assert(g_wheel_leg.stack_free_min_bytes==510U*sizeof(StackType_t));
    assert(update_times[0]==0U && update_times[201]==1005U);
    assert(observe_calls==303U && g_wheel_leg_runtime.skipped_observation_slots==0U);
    for (unsigned i=0U;i<202U;++i) assert(update_times[i]==5U*i);
    for (unsigned i=0U;i<101U;++i) {
        assert(observe_times[3U*i]==10U*i+2U);
        assert(observe_times[3U*i+1U]==10U*i+3U);
        assert(observe_times[3U*i+2U]==10U*i+7U);
    }
    /* Before the 1 s boundary there are 200 control snapshots and 300
       intervening snapshots, for 500 acquisitions in total. */
    assert(update_times[199]==995U && observe_times[299]==997U);
    assert(update_times[200]==1000U && observe_times[300]==1002U);
#if TEST_DWT
    assert(g_wheel_leg_runtime.available==1U && g_wheel_leg_runtime.samples==202U);
    assert(g_wheel_leg_runtime.core_clock_hz==400000000U);
    assert(g_wheel_leg_runtime.last_cycles==40000U && g_wheel_leg_runtime.last_us==100U);
    assert(g_wheel_leg_runtime.max_cycles==48000U && g_wheel_leg_runtime.max_us==120U);
    assert(g_wheel_leg_runtime.budget_overruns==0U);
    assert(fake_dwt.CTRL==(0x10U|1U) && fake_core.DEMCR==(0x20U|(1U<<24)));
#else
    assert(g_wheel_leg_runtime.available==0U && g_wheel_leg_runtime.samples==0U);
    assert(fake_dwt.CTRL==0x10U && fake_core.DEMCR==0x20U);
#endif

    reset();now=100U;work_ticks=7U;run(2U);
    assert(update_times[0]==100U && update_times[1]==112U); /* Original >5ms re-anchor. */
    assert(observe_calls==3U && observe_times[0]==109U && observe_times[1]==110U);
    assert(observe_times[2]==121U); /* Odd phase survives the re-anchor. */
    reset();now=100U;work_ticks=5U;run(2U);
    assert(update_times[1]==105U && observe_calls==0U); /* Exactly 5ms keeps the anchor. */

    reset();observe_ticks=3U;run(2U);
    assert(update_times[0]==0U && update_times[1]==5U);
    assert(observe_calls==2U && observe_times[0]==2U && observe_times[1]==7U);
    assert(g_wheel_leg_runtime.skipped_observation_slots==1U);

    reset();observe_ticks=5U;run(3U);
    assert(update_times[0]==0U && update_times[1]==7U && update_times[2]==14U);
    assert(observe_calls==3U && observe_times[0]==2U && observe_times[1]==9U);
    assert(observe_times[2]==16U && g_wheel_leg_runtime.skipped_observation_slots==2U);

    reset();now=UINT32_MAX-3U;run(202U);
    assert(stack_calls==2U && (uint32_t)(scan_ticks[1]-scan_ticks[0])==1000U);
    assert((uint32_t)(update_times[1]-update_times[0])==5U);
    assert(observe_times[0]==UINT32_MAX-1U && observe_times[1]==UINT32_MAX);
    assert((uint32_t)(observe_times[2]-update_times[1])==2U);

#if TEST_DWT
    reset();fake_dwt.CYCCNT=UINT32_MAX-199U;work_cycles=400U;stack_cycles=0U;run(1U);
    assert(first_counter==UINT32_MAX-199U && g_wheel_leg_runtime.last_cycles==400U);
    assert(g_wheel_leg_runtime.last_us==1U && g_wheel_leg_runtime.samples==1U);

    reset();work_cycles=2000001U;stack_cycles=0U;run(1U);
    assert(g_wheel_leg_runtime.last_us==5000U && g_wheel_leg_runtime.budget_overruns==1U);
    runtime_counter_init();
    runtime_record_cycles(2000000U,400000000U);
    assert(g_wheel_leg_runtime.budget_overruns==0U);
    runtime_record_cycles(2000001U,400000000U);
    assert(g_wheel_leg_runtime.budget_overruns==1U);
    runtime_record_cycles(48000001U,48000001U); /* Non-integral-MHz conversion path. */
    assert(g_wheel_leg_runtime.last_us==1000000U);
    unsigned samples=g_wheel_leg_runtime.samples;
    runtime_record_cycles(100U,0U);assert(g_wheel_leg_runtime.samples==samples);

    reset();SystemCoreClock=0U;run(1U);
    assert(!g_wheel_leg_runtime.available && !g_wheel_leg_runtime.samples);
    reset();fake_dwt.CTRL=(1U<<25)|1U;fake_core.DEMCR=1U<<24;run(1U);
    assert(!g_wheel_leg_runtime.available && !g_wheel_leg_runtime.samples);
    reset();disable_counter=1U;run(1U);
    assert(!g_wheel_leg_runtime.available && !g_wheel_leg_runtime.samples);
#endif
    puts(TEST_DWT ? "DWT scheduling/diagnostic regression passed" : "No-DWT fallback regression passed");
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory(prefix="wheel_leg_runtime_") as temp:
        work = Path(temp)
        (work / "runtime_stub.h").write_text(RUNTIME, encoding="utf-8")
        for header in ("wheel_leg_task.h", "wheel_leg_observer.h", "lqr_startup_record.h",
                       "main.h", "FreeRTOS.h", "task.h"):
            (work / header).write_text('#include "runtime_stub.h"\n', encoding="utf-8")
        (work / "harness.c").write_text(HARNESS, encoding="utf-8")
        for dwt, vehicle, bench in ((1, 1, 0), (0, 1, 0), (1, 0, 0), (0, 0, 0), (0, 0, 1)):
            binary = work / f"runtime_{dwt}_{vehicle}_{bench}.exe"
            group = vehicle or bench
            subprocess.run([
                "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", f"-DTEST_DWT={dwt}",
                f"-DTEST_GROUP_VEHICLE={vehicle}", f"-DTEST_GROUP_BENCH={bench}",
                f"-DMYLEGWHEEL_A1_CURRENT={group}", f"-DMOTOR_FOC_GROUP_CURRENT={group}",
                f"-DMOTOR_FOC_GROUP_BENCH={bench}",
                f"-I{work}", f"-I{ROOT / 'App/Services/Inc'}", f"-I{ROOT / 'App/Tasks/Inc'}",
                f"-I{ROOT / 'App/Tasks/Src'}",
                str(work / "harness.c"), "-o", str(binary),
            ], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
