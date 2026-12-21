# Calibrating a robot

A controller cannot correct measurements that are consistently wrong. First verify motor directions, actual gear ratios, effective wheel diameter, track width, sensor orientation, and field dimensions.

## 1. Establish a baseline

Start with odometry and IMU in an unobstructed area. Register a measured starting pose, command short forward and reverse moves, and measure the actual endpoint. Repeat turns in both directions. Then try longer commands and record the stop distance. Keep mechanisms stowed and keep someone at the disable control.

Do not tune PID gains from an estimator that is simultaneously jumping because of unverified range corrections. Run raw wheel-speed step tests to measure acceleration, motor response, and braking:

- Measure both wheel velocities, command-to-response delay, peak acceleration, and conservative minimum braking deceleration in each direction.
- Test under different battery voltages and loads.
- Characterize yaw separately and check lateral drift while stopping.
- Do not infer physical upper acceleration bounds from nominal command slew.
- Reject interrupted or safety-limited pulses when fitting a step response.

## 2. Fit models in Ozton Hub or `ozton-cli`

Enable the `logging` feature during characterization so recordings capture high-rate binary telemetry (`1.log`, `2.log`, …). Open runs in Ozton Hub's **Tuning** tab or invoke `ozton-cli` directly:

```sh
./sdk/target/release/ozton-cli calibrate trials.csv
./sdk/target/release/ozton-cli step /path/to/1.log 0
./sdk/target/release/ozton-cli fit-response /path/to/1.log 0
./sdk/target/release/ozton-cli fit-feedforward /path/to/1.log 0
./sdk/target/release/ozton-cli tracking-error /path/to/1.log 0
```

`calibrate` accepts CSV rows with header `version,time_us,kind,name,a,b,c,d,e` (inspect `calibration::COLUMNS` via `ozton-cli capabilities`) to fit wheel diameters, track width, tracking-pod offsets, range bias/sigma, and `Ks`/`Kv`/`Ka`. `fit-response` fits a delayed first-order model with a chronological holdout and only proposes candidate PI gains when it beats a persistence baseline.

> **Safety:** Treat computed gains as candidates to test cautiously, never as automatically validated event settings.

## 3. Verify localization separately

In a walled area, measure every sensor mount with `position_xyzh!`, enable MCL, and compare published pose against an independently measured pose. Run DSR while stationary with fresh observations. Investigate rejected or stale observations rather than loosening filter gates to hide a wiring or geometry error.

## 4. Check repeatability

Record the initial configuration, source SHA, and battery voltage for each trial. Compare time to settle, endpoint error, and overshoot across repeated runs. Use [Logging and profiling](recording.md) to check `PROFILE` timing gaps before changing PID gains. Software tests do not establish physical accuracy.
