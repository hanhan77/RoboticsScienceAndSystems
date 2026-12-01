#!/usr/bin/env python3
"""Replay measured 90-degree calibration encoder counts at two wheelbases."""

import argparse
import csv
import math
import statistics
from collections import defaultdict
from pathlib import Path


WHEEL_RADIUS_MM = 16.0
ENCODER_COUNTS_PER_REVOLUTION = 358.3
GROUP_WHEELBASE_MM = 90.0
PERSONAL_WHEELBASE_MM = 85.98


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def summarise(values):
    return {
        "n": len(values),
        "mean_error_deg": statistics.mean(values),
        "sample_sd_deg": statistics.stdev(values) if len(values) > 1 else "",
        "rmse_deg": math.sqrt(statistics.mean(value * value for value in values)),
    }


def main():
    package_dir = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--samples",
        type=Path,
        default=package_dir / "data" / "calibration90_samples.csv",
    )
    parser.add_argument(
        "--trials",
        type=Path,
        default=package_dir / "data" / "calibration90_trials.csv",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=package_dir / "results",
    )
    args = parser.parse_args()

    sample_rows = read_csv(args.samples)
    trial_rows = read_csv(args.trials)
    samples_by_trial = defaultdict(list)
    for row in sample_rows:
        samples_by_trial[row["trial_id"]].append(row)
    trials_by_id = {row["trial_id"]: row for row in trial_rows}

    if not samples_by_trial:
        parser.error("No encoder samples found.")
    if samples_by_trial.keys() != trials_by_id.keys():
        parser.error("Sample and trial files must contain the same trial IDs.")

    millimetres_per_count = (
        2.0 * math.pi * WHEEL_RADIUS_MM / ENCODER_COUNTS_PER_REVOLUTION
    )
    output_rows = []
    errors_by_wheelbase = {
        GROUP_WHEELBASE_MM: [],
        PERSONAL_WHEELBASE_MM: [],
    }

    for trial_id in sorted(samples_by_trial):
        rows = samples_by_trial[trial_id]
        start = next((row for row in rows if row["phase"] == "1"), None)
        stop = next((row for row in rows if row["phase"] == "2"), None)
        if start is None or stop is None:
            parser.error(f"{trial_id} is missing a turning or settling sample.")

        direction_sign = int(float(start["direction_sign"]))
        if direction_sign not in (-1, 1):
            parser.error(f"{trial_id} has an invalid direction sign.")
        left_delta = int(float(stop["left_count"])) - int(float(start["left_count"]))
        right_delta = int(float(stop["right_count"])) - int(float(start["right_count"]))
        differential_distance = (right_delta - left_delta) * millimetres_per_count
        gyro_magnitude_deg = direction_sign * float(
            trials_by_id[trial_id]["gyro_stop_deg"]
        )
        if gyro_magnitude_deg <= 0:
            parser.error(f"{trial_id} has an invalid direction-corrected gyro angle.")
        logged_odometry_deg = abs(float(trials_by_id[trial_id]["odom_stop_deg"]))
        group_prediction_deg = direction_sign * math.degrees(
            differential_distance / GROUP_WHEELBASE_MM
        )
        if abs(group_prediction_deg - logged_odometry_deg) > 0.02:
            parser.error(
                f"{trial_id} replay does not match the recorded 90 mm odometry "
                "stop angle."
            )

        for label, wheelbase_mm in (
            ("group_90mm", GROUP_WHEELBASE_MM),
            ("personal_85_98mm", PERSONAL_WHEELBASE_MM),
        ):
            predicted_deg = direction_sign * math.degrees(
                differential_distance / wheelbase_mm
            )
            error_deg = predicted_deg - gyro_magnitude_deg
            errors_by_wheelbase[wheelbase_mm].append(error_deg)
            output_rows.append(
                {
                    "trial_id": trial_id,
                    "direction": "L" if direction_sign > 0 else "R",
                    "condition": label,
                    "wheelbase_mm": f"{wheelbase_mm:.2f}",
                    "gyro_reference_deg": f"{gyro_magnitude_deg:.6f}",
                    "odometry_prediction_deg": f"{predicted_deg:.6f}",
                    "prediction_minus_gyro_deg": f"{error_deg:.6f}",
                }
            )

    args.output.mkdir(parents=True, exist_ok=True)
    trial_output = args.output / "wheelbase_sensitivity_trials.csv"
    with trial_output.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=output_rows[0].keys())
        writer.writeheader()
        writer.writerows(output_rows)

    summary_rows = []
    for label, wheelbase_mm in (
        ("group_90mm", GROUP_WHEELBASE_MM),
        ("personal_85_98mm", PERSONAL_WHEELBASE_MM),
    ):
        summary_rows.append(
            {
                "condition": label,
                "wheelbase_mm": f"{wheelbase_mm:.2f}",
                **summarise(errors_by_wheelbase[wheelbase_mm]),
            }
        )

    summary_output = args.output / "wheelbase_sensitivity_summary.csv"
    with summary_output.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=summary_rows[0].keys())
        writer.writeheader()
        writer.writerows(summary_rows)

    print(f"Processed {len(samples_by_trial)} paired physical calibration trials.")
    print(f"Trial results: {trial_output}")
    print(f"Summary: {summary_output}")
    for row in summary_rows:
        print(
            f"{row['condition']}: mean signed error "
            f"{row['mean_error_deg']:.3f} deg, sample SD "
            f"{row['sample_sd_deg']:.3f} deg, RMSE {row['rmse_deg']:.3f} deg"
        )
    print(
        "The 85.98 mm value was fitted to these same calibration trials; "
        "its comparison is in-sample, not held-out validation."
    )


if __name__ == "__main__":
    main()
