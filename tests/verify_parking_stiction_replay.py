"""Replay the compiled ID3 detector against a neutral-balance parking CSV."""
import argparse
import csv
import math
from pathlib import Path
import subprocess
import tempfile

INCLUDE = Path(__file__).resolve().parents[1] / "Control/WheelLeg/Inc"
HARNESS = r"""
#include "parking_stiction.h"
#include <assert.h>
#include <stdio.h>

int main(int argc, char **argv)
{
    ParkingStiction state={0};
    ParkingStictionSample sample={0};
    (void)argv;
    const unsigned observed_mode=argc>1;
    float kiq, base, headroom, out, recorded, recorded_prev=0.0f, envelope=0.0f;
    unsigned tick, frame, period, valid;
    while(scanf("%u%u%u%u%f%f%f%f%f%f%f",&tick,&frame,&period,&valid,
                &sample.angle_rad,&sample.speed_rad_s,&sample.actual_iq_a,
                &base,&kiq,&headroom,&recorded)==11) {
        float previous=observed_mode ? envelope : state.boost_nm;
        sample.tick_ms=tick;
        sample.frame_count=frame;
        if(observed_mode) {
            /* Replay the output envelope on an already-observed event.
             * Sparse samples cannot reconstruct the detector dwell. */
            if(!valid || recorded*base<=0.0f) envelope=0.0f;
            else {
                const float cap=ParkingStiction_Cap(base,headroom);
                const unsigned turning=fabsf(sample.speed_rad_s)>PARK_STICTION_MAX_SPEED_RAD_S ||
                    fabsf(recorded)+1e-8f<fabsf(recorded_prev);
                envelope=ParkingStiction_Slew(envelope,turning ? 0.0f : cap,cap,period);
            }
            out=copysignf(envelope,base);
            recorded_prev=recorded;
        } else {
            out=ParkingStiction_Update(&state,valid ? &sample : NULL,base,kiq,headroom,period);
        }
        assert(isfinite(out) && fabsf(out)<=PARK_STICTION_MAX_NM+1e-7f);
        assert(fabsf(out)<=PARK_STICTION_FRACTION*fabsf(base)+1e-7f && fabsf(out)<=headroom+1e-7f);
        assert(out*base>=0.0f && (valid || out==0.0f));
        if(fabsf(sample.speed_rad_s)>PARK_STICTION_MAX_SPEED_RAD_S && valid) assert(fabsf(out)<=previous+1e-7f);
        printf("%.9f\n",out);
    }

    state=(ParkingStiction){0};
    sample=(ParkingStictionSample){4.0f,0.0f,.098f,100U,1U};
    out=ParkingStiction_Update(&state,&sample,-.002f,.030f,.01f,3U);
    assert(out==0.0f); /* Small commands inside the preload deadband. */
    sample.frame_count++;
    sample.tick_ms+=3U;
    out=ParkingStiction_Update(&state,&sample,-.0074f,.0968f,.01f,3U);
    assert(out<0.0f); /* Start on the first eligible frame, below 0.12 A. */
    for(unsigned i=0;i<14U;++i) {
        sample.frame_count++;
        sample.tick_ms+=3U;
        out=ParkingStiction_Update(&state,&sample,-.0106f,.139f,.01f,3U);
    }
    assert(fabsf(out+PARK_STICTION_MAX_NM)<1e-7f);
    sample.speed_rad_s=.5f;
    for(unsigned i=0;i<7U;++i) {
        sample.frame_count++;
        sample.tick_ms+=3U;
        float decaying=ParkingStiction_Update(&state,&sample,-.0106f,.139f,.01f,3U);
        assert(decaying>out && decaying<=0.0f);
        out=decaying;
    }
    assert(out==0.0f);
    assert(ParkingStiction_Update(&state,NULL,-.015f,.2f,.01f,3U)==0.0f);
    sample.speed_rad_s=0.0f;
    for(unsigned i=0;i<45U;++i) {
        sample.frame_count++;
        sample.tick_ms+=3U;
        out=ParkingStiction_Update(&state,&sample,-.0106f,.139f,.01f,3U);
    }
    assert(state.exhausted && out==0.0f); /* No repeating boost while still. */
    return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("replay_csv", type=Path)
    parser.add_argument("--observed-event", action="store_true",
                        help="replay only the envelope using already observed assist events in a sparse capture")
    parser.add_argument("--hold-sparse", action="store_true",
                        help="run the detector at 3 ms holding only actual frames between sparse samples")
    args = parser.parse_args()
    if args.hold_sparse and args.observed_event:
        parser.error("--hold-sparse and --observed-event use different replay modes")
    with args.trace.open(newline="", encoding="utf-8-sig") as source:
        rows = list(csv.DictReader(source))

    samples = []
    measured_indexes = []
    last_tick = None
    last_sample = None
    last_right_tick = None
    for row in rows:
        tick = int(row["tick_ms"])
        period = 3 if last_tick is None else (tick - last_tick) & 0xffffffff
        if args.hold_sparse and last_sample is not None and 3 < period <= 15:
            elapsed = 0
            while period > 3:
                elapsed += 3
                sample_tick = last_tick + elapsed
                fresh = all((sample_tick - arrival) & 0xffffffff <= 10
                            for arrival in (last_sample[0], last_right_tick))
                samples.append((*last_sample[:2], 3, int(last_sample[3] and fresh), *last_sample[4:]))
                period -= 3
        last_tick = tick
        valid = all(row[k] == "1" for k in ("active", "in_balance", "stick_neutral",
                                           "imu_valid", "ID3_FAST_valid", "ID7_FAST_valid"))
        valid = valid and abs(float(row["ID7_shaft_speed_rad_s"])) <= 1.0
        iq = float(row["ID3_applied_Iq_A"])
        recorded = float(row["ID3_stiction_assist_mNm"]) / 1000 if args.observed_event else 0.0
        base = -iq * .07643 - recorded  # Strip the logged assist using ID3 polarity and estimated Kt.
        if args.observed_event and not math.isfinite(recorded):
            raise ValueError("The trace must contain the measured assist column")
        headroom = max(0.0, .1 - abs(base))
        last_right_tick = int(row["ID7_FAST_rx_tick_ms"])
        last_sample = (int(row["ID3_FAST_rx_tick_ms"]), int(row["ID3_FAST_count"]),
                       period, int(valid), float(row["ID3_angle_wrapped_rad"]),
                       float(row["ID3_shaft_speed_rad_s"]), float(row["ID3_actual_Iq_A"]),
                       base, iq, headroom, recorded)
        measured_indexes.append(len(samples))
        samples.append(last_sample)
    with tempfile.TemporaryDirectory(prefix="parking_stiction_") as tmp:
        src = Path(tmp) / "replay.c"
        exe = Path(tmp) / "replay.exe"
        src.write_text(HARNESS, encoding="ascii")
        subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(INCLUDE),
                        str(src), "-lm", "-o", str(exe)], check=True)
        data = "".join(" ".join(map(str, sample)) + "\n" for sample in samples)
        command = [str(exe)] + (["observed"] if args.observed_event else [])
        result = subprocess.run(command, input=data, text=True, capture_output=True, check=True)

    replay = [float(line) for line in result.stdout.splitlines()]
    assert len(replay) == len(samples)
    assist = [replay[i] for i in measured_indexes]
    events = [(row["t_from_trigger_ms"], round(boost * 1000, 3))
              for row, boost in zip(rows, assist) if boost]
    assert len(assist) == len(rows)
    assert events
    if args.observed_event:
        recorded_peak = max(abs(sample[-1]) for sample in samples)
        assert max(map(abs, assist)) > recorded_peak
        assert all(not boost or sample[-1] for boost, sample in zip(assist, samples))
    elif args.hold_sparse:
        assert any(4773 <= int(t) <= 4833 for t, _ in events), events
    else:
        assert any(250 <= int(t) <= 280 for t, _ in events), events
    with args.replay_csv.open("w", newline="", encoding="utf-8") as dest:
        writer = csv.writer(dest)
        writer.writerow([*rows[0], "ID3_replayed_assist_mNm"])
        writer.writerows([*row.values(), boost * 1000] for row, boost in zip(rows, assist))
    print(f"{len(rows)} samples, {len(events)} assisted, peak {max(abs(value) for _, value in events):.3f} mN*m")
    print(events[:30])


if __name__ == "__main__":
    main()
