#!/usr/bin/env python3
"""Summarise one group-maze odometry telemetry CSV.

The script intentionally uses only Python's standard library so it can run on
the lab computer without installing analysis packages.
"""

import argparse
import csv
import itertools
import math
from pathlib import Path


REQUIRED_COLUMNS = {
    "timestamp_ms",
    "x_mm",
    "y_mm",
    "theta_rad",
    "left_count",
    "right_count",
}

RAW_COLUMNS = [
    "timestamp_ms", "x_mm", "y_mm", "theta_rad", "left_pwm", "right_pwm",
    "left_count", "right_count", "DN1", "DN2", "DN3", "DN4", "DN5", "signal",
]


def read_samples(path: Path):
    with path.open(newline="") as stream:
        lines = (
            line for line in stream
            if line.strip() and not line.lstrip().startswith("#")
        )
        first_line = next(lines, None)
        if first_line is None:
            return []
        first_fields = next(csv.reader([first_line]))
        if set(first_fields) >= REQUIRED_COLUMNS:
            reader = csv.DictReader(itertools.chain([first_line], lines))
        elif len(first_fields) == len(RAW_COLUMNS):
            # Older captures may start directly with numeric telemetry rows
            # before the labelled header feature was uploaded.
            reader = csv.DictReader(
                itertools.chain([first_line], lines), fieldnames=RAW_COLUMNS
            )
        else:
            raise ValueError("CSV must have the labelled header or 14 raw telemetry fields")
        columns = set(reader.fieldnames or [])
        missing = REQUIRED_COLUMNS - columns
        if missing:
            raise ValueError(f"missing telemetry columns: {', '.join(sorted(missing))}")

        samples = []
        for row in reader:
            try:
                samples.append({
                    "timestamp_ms": float(row["timestamp_ms"]),
                    "x_mm": float(row["x_mm"]),
                    "y_mm": float(row["y_mm"]),
                    "theta_rad": float(row["theta_rad"]),
                    "left_count": float(row["left_count"]),
                    "right_count": float(row["right_count"]),
                })
            except (TypeError, ValueError) as exc:
                raise ValueError(f"invalid telemetry row: {row}") from exc
    return samples


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_file", type=Path)
    parser.add_argument("--start-ms", type=float)
    parser.add_argument("--end-ms", type=float)
    parser.add_argument("--physical-angle-deg", type=float)
    parser.add_argument("--physical-end-x-mm", type=float)
    parser.add_argument("--physical-end-y-mm", type=float)
    args = parser.parse_args()

    samples = read_samples(args.csv_file)
    if args.start_ms is not None:
        samples = [sample for sample in samples if sample["timestamp_ms"] >= args.start_ms]
    if args.end_ms is not None:
        samples = [sample for sample in samples if sample["timestamp_ms"] <= args.end_ms]
    if len(samples) < 2:
        raise SystemExit("need at least two telemetry samples in the selected interval")

    first, last = samples[0], samples[-1]
    dx = last["x_mm"] - first["x_mm"]
    dy = last["y_mm"] - first["y_mm"]
    delta_theta_deg = math.degrees(last["theta_rad"] - first["theta_rad"])

    print(f"samples: {len(samples)}")
    print(f"time_ms: {first['timestamp_ms']:.0f} -> {last['timestamp_ms']:.0f}")
    print(f"encoder_counts: L {first['left_count']:.0f} -> {last['left_count']:.0f}, "
          f"R {first['right_count']:.0f} -> {last['right_count']:.0f}")
    print(f"odom_delta_theta_deg: {delta_theta_deg:.3f}")
    print(f"odom_delta_position_mm: dx={dx:.3f}, dy={dy:.3f}, "
          f"distance={math.hypot(dx, dy):.3f}")

    if args.physical_angle_deg is not None:
        print(f"heading_error_deg: {delta_theta_deg - args.physical_angle_deg:.3f}")

    physical_xy = (args.physical_end_x_mm, args.physical_end_y_mm)
    if all(value is not None for value in physical_xy):
        error = math.hypot(last["x_mm"] - physical_xy[0], last["y_mm"] - physical_xy[1])
        print(f"position_error_mm: {error:.3f}")
    elif any(value is not None for value in physical_xy):
        raise SystemExit("provide both --physical-end-x-mm and --physical-end-y-mm")


if __name__ == "__main__":
    main()
