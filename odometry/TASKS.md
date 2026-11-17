# Odometry integration tasks

This folder records the odometry work for the `group-maze` branch. The
personal `sandbox` branch and the unagreed `Micromouse_Group` folder are out of
scope.

## Status

- [x] Preserve the personal `sandbox` work in its own commit.
- [x] Use the calibrated effective wheel separation: `85.98 mm`.
- [x] Reset `x`, `y`, `theta`, and the encoder baseline at experiment start.
- [x] Publish labelled 14-column CSV telemetry over Serial and WiFi.
- [x] Use the same wheel separation in the Digital Twin.
- [x] Compile the StampC3 sketch after the integration changes.
- [x] Upload the firmware and perform a physical telemetry smoke test.
- [x] Add a repeatable Digital Twin dead-end, 180-degree turn, and line
  reacquisition demonstration on `surface_ter.png` (`V` restarts it).
- [ ] Validate a controlled 180-degree turn with repeated trials.
- [ ] Validate line reacquisition and subsequent line following.
- [ ] Compare real and Digital Twin pose, heading, and timing.
- [ ] Document subsystem limitations and results for the group report.

## Current odometry contract

The current `group-maze` baseline still provides ordinary line following and
one-direction line-loss search only. It does not yet provide the agreed
dead-end detector or a dedicated 180-degree turn state. Those behaviour states
must be added or merged by the group behaviour owner before the end-to-end
validation below can be run.

The physical telemetry row is:

```text
timestamp_ms,x_mm,y_mm,theta_rad,left_pwm,right_pwm,left_count,right_count,DN1,DN2,DN3,DN4,DN5,signal
```

`x_mm`, `y_mm`, and `theta_rad` are the encoder-based local pose. The pose is
reset at the start of each trial; the first successful encoder read after the
reset establishes the absolute-count baseline and does not add motion.

## Physical validation sequence

1. Put the robot at a marked initial pose and keep the cable clear.
2. Start telemetry and save the complete CSV, including the header.
3. Start the agreed dead-end/turn sequence.
4. Record the physical stop pose, the physical heading after the 180-degree
   turn, and the time/distance until line reacquisition.
5. Repeat the same baseline condition before varying speed or initial offset.

The first comparison should separate `odometry error` from `Digital Twin
prediction error`; motor slip, sensor thresholds, controller timing, and line
reacquisition are not automatically odometry errors.

## Analysis command

After a capture, analyse the complete CSV with:

```bash
python3 odometry/analyze_telemetry.py odometry/turn_trial_01.csv \\
  --physical-angle-deg 180
```
