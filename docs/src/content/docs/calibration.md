---
title: "Calibrate from sessions"
description: "Use a simulated run and repeated physical runs to test whether a change improves the model on data it has not seen."
---

## Collect comparable runs

Choose one route with a straight section and a turn. Select any Hub field layout before recording. Keep the hardware revision, field, start and route selection consistent. Capture at least one completed simulation and one completed physical run with [logging](/docs/recording/) enabled. Recorded starts must be within **75 mm and 5°**.

Match and Skills layouts include game pieces. Use the same initial setup for each repeat. Pins and cups in a distance sensor’s line of sight can affect localization. Check the recorded ranges and independent camera track when investigating a pose error.

A second real run matters. With one real recording the result is a training fit only. With more than one, Hub holds out the last real run for validation. Pick a representative run for that check.

### Four physical runs for command replay

Use one compiled calibration route with the following manoeuvres and repeat it four times. Keep the same build, route name, alliance, side and start for the simulation and all four recordings. Enable motor requests and shaft feedback (`log-motors`), registered poses and tracking inputs. Save the CAD model first. Use a consistent battery state and the same starting mechanism configuration.

1. **Straight and coast.** Check that a small speed step from rest and the switch to coast both appear in the motor log. Include a voltage step and repeat the coast from a slower speed to separate speed-loop response, viscous damping and rolling resistance. A full-speed step can saturate the motor and hide the response time.
2. **Spin and arc.** Check the IMU heading through an in-place spin and a gentle arc. Keep the robot tag in view to measure sideways drift through the turn. Allow the robot to stop between manoeuvres.
3. **Loaded stroke.** Check powered travel in both directions with a repeatable load. One-way travel cannot separate static friction from a constant load.
4. **Holdout.** Add a complete repeat last. Include the same takeoffs, turns and loaded motion. Hub reserves this whole recording for validation.

Hub replays up to 800 ms from each clean takeoff on the recorded field. A recording without a layout inherits it from the other runs. If every recording lacks a layout, the report identifies the perimeter-only fallback. Hub flags conflicting layouts.

Each slice starts at the observed camera pose or a registered robot pose within 250 ms of takeoff. Hub skips slices without a pose. Replay starts each slice with the layout’s initial piece positions. Keep takeoffs clear of pieces that moved earlier in the run.

Replay needs at least five complete frames for all motors, starting at rest. It holds recorded voltage, velocity and brake requests between samples. Missing commands, unknown position offsets, current limiting, overheating or gaps over 150 ms break a slice. Use isolated steps and avoid impacts. A command change between logged requests cannot be timed exactly.

The **Motor command replay** section compares encoder travel (or speed when position is unavailable) and terminal voltage when logged. With continuous iPhone observations, Hub also compares rightward travel, forward travel and turn relative to each takeoff. This includes arcs and pivots. When camera coverage breaks, Hub can still compare turns using the IMU.

Velocity response needs feedback at intervals of 50 ms or less. Hub fits one response correction and one damping correction per rigidly coupled shaft group. It preserves differences between installed values on the same shaft. The reported range shows the smallest installed value before and after the correction. If a trial hits the perimeter or loses power, Hub retries smaller or opposite changes against the same slices. Only changes supported by sensitivity, SVD rank, available observations and held-out validation are eligible.

Hub starts with one correction for each tread material on EVA foam. It keeps separate wheel corrections only when the replay distinguishes them and they improve both training and validation. Grip needs independent travel or a measured turn. Roller resistance needs turns. Rolling resistance needs coast samples while the wheels are still moving. Include each manoeuvre in training and validation. Skipped values keep their previous settings.

### Optional Smart Port measurements

Ordinary telemetry records when the program polls a device. Polling gaps alone cannot tell you whether a packet was lost. For an instrumented capture with `log-hardware`, call `Frame::smart_port_receipt` for each delivered packet. Supply the port and two timestamps on the same clock, one from sampling and one from delivery. Pass the sender's consecutive report number if available. Leave it absent when you only know the application's logging sequence.

Hub reads the `SMART_PORT` rows, estimates latency from the minimum delay and jitter from the delay range, and checks the estimates against the held-out capture. Source counter gaps support a loss estimate only in recordings without telemetry gaps. A device clock with an unknown offset cannot establish latency. Review the skip reasons in the device section before applying the result.

## Align sessions

1. Open **Calibration** and choose **Include** beside each saved session, **Use all sessions**, or **Add sessions…** to load files from elsewhere. Route names appear beside the filename when the recording contains route start events. You can also search by route in **Settings → Recordings**.
2. Review the session offsets and position and heading errors. Completed runs use route start events. Independent pose tracks use matching motion and must cover the same trajectory. Include a distinctive turn to help separate possible clock offsets.
3. A combined file already contains its robot and camera observations. Standalone phone sessions enter the same list. Hub excludes ambiguous matches from hardware fitting and reports insufficient evidence. No simulated field estimates enter calibration.
4. Include comparable physical and simulation sessions to fit hardware parameters. Check the reported validation results before staging changes.

## Decide whether to apply the fit

Wheel diameter, track width and tracking-wheel offsets come from the assembly. Older projects discard fitted overrides for those dimensions on load. Rebuild firmware to use the assembly dimensions.

Compare raw encoder travel, the registered localization estimate and independent camera travel over the same interval. If encoder and camera travel agree while the estimated pose drifts, investigate localization. If encoder travel disagrees with the camera, check wheel selection, gearing and slip. Voltage differences under load call for checking battery and wiring resistance.

If the result helps the training runs but makes the holdout worse, keep the existing profile and collect another run. Check for a changed battery, loose wheel or shifted camera mount before repeating the fit.

## Apply and verify

Review **Proposed project calibration changes** for the current and proposed value of each affected setting. **Unset** means there is no project calibration override for that setting.

Choose **Apply to project**, then **Save Project**. Rebuild firmware to include the updated profile in the configured drivetrain. Start a new simulation to use the profile there. Earlier recordings and staged builds retain their original data.

Run the same test again and compare against the saved baseline. To remove the profile, use **Clear project calibration**, save and rebuild. Keep the previous project revision if you need to restore specific values.

## Where settings live

**Apply to project** stages the fitted measurements. **Save Project** writes them to components in `robot.ozton`. Firmware can use the motor models and sensor noise estimates. Simulation also uses the fitted contact, damping, electrical and timing parameters.

For a CAD project, open **Robot → Physics → Device properties**. Select a wired device and set its report latency, jitter and loss rate. Jitter adds a uniformly sampled delay from zero through the chosen number of milliseconds. Motor velocity response is an additional time constant for the installed speed loop. A fitted response overrides that setting by port and cartridge. Fitted damping uses the CAD joint ID. Under **Wheel contacts**, choose the tread to edit. A measured profile takes precedence over the corresponding manual settings when the simulator compiles the robot.

Save and restart the simulation. The document associates fitted values with component IDs, including port-addressed sensors. Keep the nominal values when the data cannot identify the cause.

## Adding a calibration method

In `ozton_analysis::calibration`, implement a `CalibrationMethod` function that reads the shared `FitContext` and returns a `MethodResult` with a partial typed calibration profile and diagnostic sections. The context includes the current project profile with updates from earlier methods. Hub validates and merges each update in registration order. The merged result supplies the exact value preview and the Apply action. Use `Run::samples` for route telemetry, `Run::observed_motion` for independent displacement and `Data::compare` for regression against the simulation baseline. Record the reason when the evidence is insufficient.

Register the function in `DEFAULT_METHODS` for Hub. Place methods that supply inputs to command replay before replay. A caller can also pass a method list to `Dataset::with_methods` or `fit_sessions_with_methods`. New persisted quantities need a typed profile field and a consumer.
