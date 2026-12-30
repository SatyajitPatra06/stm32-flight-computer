#!/usr/bin/env python3
"""Turn a LOGnnnnn.BIN file from the SD card into one CSV per record type.

    python tools/decode_log.py LOG00001.BIN out_folder
"""
import csv
import struct
import sys
from pathlib import Path

ACCEL, GYRO = 2048.0, 16.4  # counts per g, counts per deg/s

RECORDS = {
    1: ("imu", "<7h", ["ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps", "temp_c"],
        lambda v: [v[0] / ACCEL, v[1] / ACCEL, v[2] / ACCEL, v[3] / GYRO, v[4] / GYRO, v[5] / GYRO,
                   v[6] / 132.48 + 25]),
    2: ("baro", "<Ihi", ["pressure_pa", "temp_c", "alt_m"], lambda v: [v[0] / 100, v[1] / 100, v[2] / 100]),
    3: ("gps", "<iiiBBH", ["lat_deg", "lon_deg", "alt_m", "fix", "sats", "hdop"],
        lambda v: [v[0] / 1e7, v[1] / 1e7, v[2] / 1000, v[3], v[4], v[5] / 100]),
    6: ("boot", "<4B4IH", ["reset_cause", "mode", "fault_type", "task", "boot_count", "pc", "lr", "cfsr", "aux"],
        lambda v: list(v)),
}


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def frames(data, stats=None):
    """Yield (type, time_ms, payload), skipping over damaged bytes."""
    stats = stats if stats is not None else {}
    stats.setdefault("bad_bytes", 0)
    i = 0
    while i + 10 <= len(data):
        if data[i] == 0xA5 and data[i + 1] == 0x5A and data[i + 3] <= 64:
            n = data[i + 3]
            end = i + 8 + n
            if end + 2 <= len(data) and crc16(data[i + 2:end]) == struct.unpack_from("<H", data, end)[0]:
                yield data[i + 2], struct.unpack_from("<I", data, i + 4)[0], bytes(data[i + 8:end])
                i = end + 2
                continue
        stats["bad_bytes"] += 1
        i += 1


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    out = Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    files, counts, stats = {}, {}, {}
    for kind, t, payload in frames(Path(sys.argv[1]).read_bytes(), stats):
        if kind not in RECORDS:
            continue
        name, fmt, cols, convert = RECORDS[kind]
        if len(payload) != struct.calcsize(fmt):
            continue
        if name not in files:
            files[name] = open(out / f"{name}.csv", "w", newline="")
            csv.writer(files[name]).writerow(["time_ms"] + cols)
        csv.writer(files[name]).writerow([t] + convert(struct.unpack(fmt, payload)))
        counts[name] = counts.get(name, 0) + 1
    for f in files.values():
        f.close()
    print(", ".join(f"{k}: {v}" for k, v in counts.items()) or "no records", f"| damaged bytes: {stats['bad_bytes']}")


if __name__ == "__main__":
    main()
