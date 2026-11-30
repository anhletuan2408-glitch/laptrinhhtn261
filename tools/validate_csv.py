#!/usr/bin/env python3
"""Validate a CSV produced by the CAR BLACKBOX firmware."""

import csv
import datetime as dt
import math
import sys
from pathlib import Path

EXPECTED = [
    "timestamp_ms", "datetime", "speed_kmh", "accel_x_g", "accel_y_g",
    "accel_z_g", "accel_mag_g", "event",
]
LEGACY_EXPECTED = [
    "timestamp_ms", "speed_kmh", "accel_x_g", "accel_y_g",
    "accel_z_g", "accel_mag_g", "event",
]
EVENTS = {"NONE", "HARD_BRAKE", "CRASH", "MANUAL_MARK", "OVERSPEED"}


def main() -> int:
    if len(sys.argv) != 2:
        print("Usage: python tools/validate_csv.py <file.csv>")
        return 2
    path = Path(sys.argv[1])
    errors = []
    rows = 0
    last_timestamp = -1
    with path.open("r", newline="", encoding="ascii") as handle:
        reader = csv.DictReader(handle)
        modern = reader.fieldnames == EXPECTED
        legacy = reader.fieldnames == LEGACY_EXPECTED
        if not modern and not legacy:
            errors.append(
                f"header={reader.fieldnames!r}, expected={EXPECTED!r}"
            )
        for line_number, row in enumerate(reader, start=2):
            rows += 1
            if None in row or any(value is None for value in row.values()):
                errors.append(f"line {line_number}: wrong column count")
                continue
            try:
                timestamp = int(row["timestamp_ms"])
                values = [
                    float(row[name]) for name in
                    ["speed_kmh", "accel_x_g", "accel_y_g",
                     "accel_z_g", "accel_mag_g"]
                ]
                if modern and row["datetime"] != "RTC_INVALID":
                    dt.datetime.strptime(row["datetime"], "%Y-%m-%d %H:%M:%S")
                if timestamp < last_timestamp:
                    errors.append(f"line {line_number}: timestamp decreased")
                if not all(math.isfinite(value) for value in values):
                    errors.append(f"line {line_number}: NaN/Inf value")
                if row["event"] not in EVENTS:
                    errors.append(f"line {line_number}: invalid event {row['event']!r}")
                last_timestamp = timestamp
            except (KeyError, TypeError, ValueError) as exc:
                errors.append(f"line {line_number}: {exc}")
    print(f"Rows: {rows}; errors: {len(errors)}")
    for error in errors[:20]:
        print(f"- {error}")
    if len(errors) > 20:
        print(f"- ... and {len(errors) - 20} more")
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
