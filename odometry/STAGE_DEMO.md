# Odometry stage demonstration

## What is ready

The `group-maze` Digital Twin now uses the group's `surface_ter.png` map and
the experimentally calibrated effective wheel separation of `85.98 mm`.
Pressing `V` restarts a deterministic scenario from the group's official `S`
pose at the left entrance of `surface_ter.png`. The simulated robot follows
the agreed route to the central vertical dead-end branch used by Step 2:

1. leave `S` and follow the line using all five simulated surface sensors;
2. enter the central dead-end branch and follow the line;
3. confirm line loss for 80 ms and stop;
4. wait 400 ms so the phase is visible;
5. rotate 180 degrees using differential-drive odometry;
6. reacquire the line, follow it for 30 mm, and stop before the Step 3
   intersection.

The approach reuses the group's uploaded sensor patterns, proportional line
correction, timed centre advance, 90-degree pivot, and lost-line recovery.
Where both outer sensors see the central T junction, this validation selects
the agreed Step 2 dead-end branch instead of the uploaded code's random choice.

The surface renderer cancels the world-view y-axis flip for image pixels, so
the displayed black line is the same image location sampled by the simulated
surface sensors.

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
route pivot 1 completed: 3830 ms
route pivot 2 completed: 8410 ms
route pivot 3 completed: 12260 ms at (126.8, -44.8) mm
dead-end detected: 12790 ms at (126.5, -25.3) mm
turn started: 13190 ms at 90.43 degrees
turn completed: 16630 ms, 180.01 degrees
predicted heading error: +0.01 degrees
turn centre drift: 0.000 mm
line reacquired: 16640 ms, 10 ms after turn completion
Step 2 validation complete: 17450 ms after 30.37 mm controlled following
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
