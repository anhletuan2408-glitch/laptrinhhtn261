#!/usr/bin/env python3
"""PC Serial CSV Logger for Car Blackbox STM32F411 (USART2 @ 115200 bps).

Automatically creates a new CSV file on your PC whenever SW1 starts a recording
session (CBB_SESSION,START) and closes it cleanly on SW1 stop (CBB_SESSION,STOP).
Optionally syncs DS3231 RTC time from the PC clock on startup (--sync-rtc).

Usage:
    python tools/pc_csv_logger.py COM5
    python tools/pc_csv_logger.py COM5 --out-dir logs --sync-rtc
"""

import argparse
import datetime as dt
from pathlib import Path
import sys

try:
    import serial
except ImportError:
    print("Missing pyserial. Install with: pip install pyserial")
    sys.exit(1)

CSV_HEADER = (
    "timestamp_ms,datetime,speed_kmh,accel_x_g,accel_y_g,accel_z_g,accel_mag_g,event\r\n"
)


def next_csv_path(out_dir: Path) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    for idx in range(1, 100000):
        candidate = out_dir / f"CBB{idx:05d}.csv"
        if not candidate.exists():
            return candidate
    raise RuntimeError("No free CBBxxxxx.csv filename available")


def main() -> int:
    parser = argparse.ArgumentParser(description="Car Blackbox PC Serial CSV Logger")
    parser.add_argument("port", help="Serial port (e.g. COM5 or /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--out-dir", type=Path, default=Path("logs"))
    parser.add_argument("--sync-rtc", action="store_true", help="Send PC time to DS3231 RTC on connect")
    args = parser.parse_args()

    csv_file = None
    csv_path = None
    rows_written = 0

    with serial.Serial(args.port, args.baud, timeout=0.5) as ser:
        print(f"Connected to {args.port} @ {args.baud} bps. Press Ctrl+C to quit.")
        if args.sync_rtc:
            now = dt.datetime.now()
            cmd = f"TIME,{now.year},{now.month},{now.day},{now.hour},{now.minute},{now.second}\n"
            ser.write(cmd.encode("ascii"))
            print(f"Sent RTC sync: {cmd.strip()}")

        try:
            while True:
                raw = ser.readline()
                if not raw or not raw.endswith(b"\n"):
                    continue
                line = raw.decode("ascii", errors="ignore").strip()
                if not line:
                    continue

                if line.startswith("CBB_SESSION,START"):
                    if csv_file is not None:
                        csv_file.close()
                    csv_path = next_csv_path(args.out_dir)
                    csv_file = csv_path.open("w", encoding="ascii", newline="")
                    csv_file.write(CSV_HEADER)
                    csv_file.flush()
                    rows_written = 0
                    print(f"\n[REC START] Saving to {csv_path}")
                elif line.startswith("CBB_SESSION,STOP"):
                    if csv_file is not None:
                        csv_file.flush()
                        csv_file.close()
                        csv_file = None
                        print(f"[REC STOP] Closed {csv_path} ({rows_written} rows)")
                elif line.startswith("CBB,"):
                    payload = line[4:]  # Strip leading "CBB," -> matches 8-column CSV schema!
                    parts = payload.split(",")
                    if len(parts) != 8:
                        continue
                    if csv_file is not None:
                        csv_file.write(payload + "\r\n")
                        rows_written += 1
                        if rows_written % 10 == 0:
                            csv_file.flush()
                    if parts[7] != "NONE":
                        print(f"  [EVENT] {parts[1]} | {parts[2]} km/h | |G|={parts[6]}g | {parts[7]}")
        except KeyboardInterrupt:
            print("\nExiting...")
        finally:
            if csv_file is not None:
                csv_file.flush()
                csv_file.close()
                print(f"[CLOSED] {csv_path} ({rows_written} rows)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
