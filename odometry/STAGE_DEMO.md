# Odometry stage demonstration

## What is ready

The `group-maze` Digital Twin now uses the group's `surface_ter.png` map and
the experimentally calibrated effective wheel separation of `85.98 mm`.
Pressing `V` restarts a deterministic scenario at the entrance to the central
vertical dead-end branch used by official route Step 2. It is an isolated
Step 2 test, not a replay from the full route's `S` position:

1. follow the line towards the dead end;
2. confirm line loss for 80 ms and stop;
3. wait 400 ms so the phase is visible;
4. rotate 180 degrees using differential-drive odometry;
5. reacquire the line, follow it for 30 mm, and stop before the Step 3
   intersection.

If the line is not visible immediately after the turn, reacquisition uses a
bounded +/-12 degree in-place scan. It never commands both wheels forwards, so
the fallback cannot translate the axle centre into the white area.

The overlay reports the current phase, predicted turn, heading error, turn
centre drift, and line reacquisition time. The blue path and yellow centre
marker show the simulated axle-centre trajectory. The 100 mm-wide body can
visually overlap white around a 20 mm line even while its centre stays fixed.
The controlled scenario does not continue into the next intersection because
Step 3 route selection is outside this Step 2 validation.

## Verified ideal-model result

The Processing sketch was compiled and one complete fixed-step run produced:

```text
dead-end detected: 390 ms at (127.0, -23.6) mm
turn started: 790 ms at 90.00 degrees
turn completed: 4230 ms, 180.01 degrees
predicted heading error: +0.01 degrees
turn centre drift: 0.000 mm
line reacquired: 4240 ms, 10 ms after turn completion
Step 2 validation complete: 4780 ms after 30.37 mm controlled following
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
