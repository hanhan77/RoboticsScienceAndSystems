# Odometry stage demonstration

## What is ready

The `group-maze` Digital Twin now uses the group's `surface_ter.png` map and
the experimentally calibrated effective wheel separation of `85.98 mm`.
Pressing `V` restarts a deterministic scenario at the central vertical dead
end:

1. follow the line towards the dead end;
2. confirm line loss for 80 ms and stop;
3. wait 400 ms so the phase is visible;
4. rotate 180 degrees using differential-drive odometry;
5. reacquire the line and continue following it.

The overlay reports the current phase, predicted turn, heading error, and line
reacquisition time. The blue path is the simulated encoder-odometry trajectory.

## Verified ideal-model result

The Processing sketch was compiled and one complete fixed-step run produced:

```text
dead-end detected: 870 ms at (127.0, -23.6) mm
turn started: 1270 ms at 90.00 degrees
turn completed: 4710 ms, 180.01 degrees
predicted heading error: +0.01 degrees
line reacquired: 4720 ms, 10 ms after turn completion
```

These values are deterministic outputs of the current ideal model. They are a
baseline for comparison, not physical-robot accuracy claims.

## What this demonstrates

- the individual odometry calibration has been integrated into the group
  Digital Twin;
- the scientific-question phases can be exercised repeatably from one initial
  pose on the agreed map;
- the simulator provides measurable outputs that can be compared with the
  physical robot rather than relying only on a visual judgement.

## Current boundary

This is a Digital Twin prediction, not yet a claim of physical accuracy. The
motor model is still linear and the surface sensors are ideal image samples.
Physical trials must measure the real turn angle, pose error, and reacquisition
time. Those results will identify which model assumptions need refinement.

## Demo controls

- `V`: restart the validation scenario;
- `G`: show or hide telemetry graphs;
- `T`: toggle robot tracking;
- `+` / `-`: zoom;
- arrow keys: pan;
- `M`: switch between sandbox and live-comparison mode.
