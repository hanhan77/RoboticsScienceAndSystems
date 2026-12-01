# Han Odometry Twin handoff

This is a runnable Processing copy of the group's `DigitalTwin_v2.zip` with
the group's original archive left unchanged. It retains the group controller
and motor model and changes only the configured wheel separation in
`DigitalTwin/Simulator.pde` from 90.00 mm to this robot's calibrated 85.98 mm.

## Group controller and model settings

- Line-follow PWM: 24
- Turn PWM: 25
- Sensor threshold: 1400
- DN2-DN4 line-follow gain: 0.01
- Wheel-balance PI: Kp 0.18, Ki 0.25
- PI update interval: 50 ms
- Filter alpha: 0.45
- Integral trim limit: +/-3 PWM
- PWM output clamp: 22-30
- Wheel radius: 16 mm
- Encoder resolution: 358.3 counts/revolution
- Odometry wheel separation: 85.98 mm

The original group Digital Twin uses 90.00 mm. Its map, controller, calibrated
motor model, and other source files are retained unchanged in this copy.

## Run

1. Extract this package.
2. Open `DigitalTwin/` as a sketch in Processing 4.
3. Run the sketch and click its window.
4. Press **Space** to start line following. Use **G** for telemetry, **T** to
   track the robot, **+/-** to zoom, and the arrow keys to pan.

To compile from Terminal on macOS, use a new output directory:

```sh
'/Applications/Processing.app/Contents/MacOS/Processing' cli \
  --sketch='./DigitalTwin' --output='/path/to/new-output' --build
```

The sketch's 85.98 mm wheelbase also feeds its encoder turn-cutoff calculation.
Thus, running the full controller at 85.98 mm changes turn behavior as well as
odometry. The quantitative one-variable wheelbase comparison instead replays
identical recorded encoder counts at 90.00 and 85.98 mm in
`analysis/compare_wheelbase.py`.

## Existing-data result and limits

The replay uses ten previously collected 90-degree calibration trials; it did
not collect new robot data. Mean direction-corrected odometry-minus-gyro error
was -4.247 degrees at 90.00 mm (RMSE 4.371 degrees), and -0.014 degrees at
85.98 mm (RMSE 1.038 degrees). The 85.98 mm value was fitted from those same
trials, so this is in-sample calibration performance, not independent
validation.

The analysis script reads `data/calibration90_samples.csv` and
`data/calibration90_trials.csv`, then writes trial and summary CSVs to
`results/`. Original capture and exclusion records are included in `data/`.
No full maze-route success or new physical run is claimed.
