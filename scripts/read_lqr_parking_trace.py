"""Export a frozen LQR parking trace from H7 RAM without halting the target."""
import argparse
import csv
from pathlib import Path
import struct

from read_lqr_startup_record import OCD, read_blocks

ADDRESS = 0x24041000
VERSION_BY_MAGIC = {0x314B5250: "stick_release", 0x324B5250: "neutral_balance"}
PRE_ROWS, TOTAL_ROWS = 64, 760
HEADER = struct.Struct("<8I")
ROW = struct.Struct("<3I3f" + "2I5f" * 2)
COLUMNS = [
    "t_from_trigger_ms", "trigger", "tick_ms", "imu_sample_rtos_tick", "active", "stick_neutral",
    "imu_valid", "pitch_rad", "pitch_rate_rad_s", "requested_forward_m_s",
    "in_balance", "drive_ready", "drive_released", "startup_quiet_ms", "ID3_stiction_assist_mNm",
]
for node in (3, 7):
    COLUMNS.extend(f"ID{node}_{field}" for field in (
        "FAST_valid", "FAST_rx_tick_ms", "FAST_count", "angle_wrapped_rad",
        "shaft_speed_rad_s", "requested_Iq_A", "applied_Iq_A", "actual_Iq_A",
    ))


def trace_header(raw):
    magic, row_bytes, state, pre_count, pre_next, post_count, trigger_tick, _ = HEADER.unpack(raw)
    if magic not in VERSION_BY_MAGIC or row_bytes != ROW.size:
        raise ValueError("H7 RAM does not contain this parking trace format")
    if state != 3 or not 0 <= pre_count <= PRE_ROWS or not 0 < post_count <= TOTAL_ROWS - PRE_ROWS:
        raise ValueError("No complete parking trace in RAM")
    if not 0 <= pre_next < PRE_ROWS or (pre_count < PRE_ROWS and pre_next != pre_count):
        raise ValueError("Invalid parking ring cursor")
    return pre_count, pre_next, post_count, trigger_tick


def trace_rows(header, payload):
    pre_count, pre_next, post_count, trigger_tick = trace_header(header)
    trigger = VERSION_BY_MAGIC[HEADER.unpack(header)[0]]
    if len(payload) != ROW.size * (PRE_ROWS + post_count):
        raise ValueError("Incomplete parking trace payload")
    start = (pre_next - pre_count) % PRE_ROWS
    indexes = [(start + i) % PRE_ROWS for i in range(pre_count)]
    indexes.extend(range(PRE_ROWS, PRE_ROWS + post_count))
    for index in indexes:
        tick, imu_tick, flags, pitch, rate, forward, *wheels = ROW.unpack_from(payload, index * ROW.size)
        relative = (tick - trigger_tick + 0x80000000) % 0x100000000 - 0x80000000
        gate = ("", "", "", "", "")
        if trigger == "neutral_balance":
            assist = ((flags >> 8) & 0xff)
            assist = (assist - 256 if assist >= 128 else assist) * 0.1
            gate = (int(bool(flags & 32)), int(bool(flags & 64)), int(bool(flags & 128)), flags >> 16, assist)
        yield (
            relative, trigger, tick, imu_tick, int(bool(flags & 1)), int(bool(flags & 2)),
            int(bool(flags & 4)), pitch, rate, forward, *gate,
            int(bool(flags & 8)), *wheels[:7], int(bool(flags & 16)), *wheels[7:],
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", required=True, type=Path, help="destination CSV")
    parser.add_argument("--bin", type=Path, help="decode a saved RAM dump instead of connecting")
    parser.add_argument("--openocd", default=OCD)
    args = parser.parse_args()
    if args.bin:
        raw = args.bin.read_bytes()
        header = raw[:HEADER.size]
        _, _, post_count, _ = trace_header(header)
        payload = raw[HEADER.size:HEADER.size + (PRE_ROWS + post_count) * ROW.size]
    else:
        metadata = ("header", ADDRESS, HEADER.size // 4)
        header = read_blocks([metadata], args.openocd)["header"]
        pre_count, _, post_count, _ = trace_header(header)
        rows_base = ADDRESS + HEADER.size
        data = read_blocks([
            *([("pre", rows_base, pre_count * ROW.size // 4)] if pre_count else []),
            ("post", rows_base + PRE_ROWS * ROW.size, post_count * ROW.size // 4),
            metadata,
        ], args.openocd)
        if header != data["header"]:
            raise RuntimeError("Parking trace changed during read")
        payload = data.get("pre", b"").ljust(PRE_ROWS * ROW.size, b"\0") + data["post"]
    rows = list(trace_rows(header, payload))
    with args.csv.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(COLUMNS)
        writer.writerows(rows)
    print(f"Exported {len(rows)} samples ({rows[0][0]} to {rows[-1][0]} ms from {rows[0][1]})")


if __name__ == "__main__":
    main()
