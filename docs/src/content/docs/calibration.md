---
title: "Calibrate from paired runs"
description: "Use a simulated run and repeated physical runs to test whether a change improves the model on data it has not seen."
---

## Collect comparable runs

Choose one route with a straight section and a turn. Keep the hardware revision, field, start and route selection consistent. Capture at least one completed simulation and one completed physical run with [logging](/docs/recording/) enabled. Recorded starts must be within **75 mm and 5°**.

A second real run matters. With one real recording the result is a training fit only. With more than one, Hub holds out the last real run for validation. Pick a representative run for that check.

### Four physical runs for command replay

Use one compiled calibration route with the following manoeuvres and repeat it four times. Keep the same build, route name, alliance, side and start for the simulation and all four recordings. Enable motor requests and shaft feedback (`log-motors`) and tracking inputs. Save the CAD model first. Use clear foam tiles, a consistent battery state and the same starting mechanism configuration.

1. **Straight and coast.** Check that a small speed step from rest and the switch to coast both appear in the motor log. Include a voltage step as well so the fit can distinguish speed-loop response from mechanical drag. A full-speed step can saturate the motor and hide the response time.
2. **Spin and arc.** Check the IMU heading through an in-place spin and a gentle arc. Allow the robot to stop between manoeuvres.
3. **Loaded stroke.** Check powered travel in both directions with a repeatable load. One-way travel cannot separate static friction from a constant load.
4. **Holdout.** Add a complete repeat last. Include the same takeoffs, turns and loaded motion. Hub reserves this whole recording for validation.

Hub replays up to 800 ms from each clean takeoff in the simulator's empty calibration field. It needs at least five complete frames for all motors, starting at rest. It holds recorded voltage, velocity and brake requests between samples. Missing commands, unknown position offsets, current limiting, overheating or gaps over 150 ms break a slice. Use isolated steps and avoid impacts. A command change between logged requests cannot be timed exactly.

The **Motor command replay** section compares encoder travel (or speed when position is unavailable), terminal voltage when logged, IMU turn and optional iPhone straight travel. Velocity response needs feedback at intervals of 50 ms or less. Hub fits one response correction and one damping correction per rigidly coupled shaft group alongside the two tire scales. It preserves differences between installed values on the same shaft. The reported range shows the smallest installed value before and after the correction. If a trial hits the perimeter or loses power, Hub retries smaller or opposite changes against the same slices. Only changes supported by sensitivity, SVD rank, available observations and held-out validation are eligible.

Tire grip and omni lateral resistance are shared scales. Grip needs independent iPhone travel or an IMU turn in training and validation. Lateral resistance needs turns in both. The fit checks whether the simulator responds independently to each change and whether the held-out error falls. Review the skip reasons before applying. Skipped values keep their previous settings.

## Load and pair the evidence

1. Open the matching project. Choose **Calibration → Add recordings…** and select the OZLOG files.
2. Review the **Sim**, **Real** and **Holdout** labels. Check the recorded revision, duration and start pose. Resolve any rejected recordings before comparing values.
3. If an [iPhone](/docs/ios/) observed the real robot, attach its robot-tag recording to that specific run. Include the full route so Hub can align clocks from motion.
4. Review the proposed changes. The available evidence determines which parameters can be estimated. **No supported changes from these runs** is a reason to inspect the selected channels and manoeuvres.

## Decide whether to apply the fit

A consistent distance scale error suggests checking wheel diameter and gearing. Heading disagreement during pivots makes track width worth checking. Voltage differences under load call for looking at battery and wiring resistance. Compare any proposed correction with your physical measurements and the held-out run.

If the result helps the training runs but makes the holdout worse, keep the existing profile and collect another run. Check for a changed battery, loose wheel or shifted camera mount before repeating the fit.

## Apply and verify

Choose **Apply to project**, then **Save Project**. Rebuild firmware to include the updated profile in the detected drivetrain. Start a new simulation to use the profile there. Earlier recordings and staged builds retain their original data.

Run the same test again and compare against the saved baseline. To remove the profile, use **Clear project calibration**, save and rebuild. Keep the previous project revision if you need to restore specific values.

## Where settings live

**Apply to project** stages the selected values in memory. **Save Project** writes the calibration under `calibration` in the project's `ozton.json`. Both firmware and simulation read the calibrated drivetrain geometry. A simulation also applies the fitted sensor and physics values. A range calibration is keyed by port, so review it after rewiring.

For a CAD project, open **Robot → Physics → Device timing**. Select a wired device and set its report latency, jitter and loss rate. Jitter adds a uniformly sampled delay from zero through the chosen number of milliseconds. Motor velocity response is an additional time constant for the installed speed loop. A fitted response overrides that setting by port and cartridge. Fitted damping uses the CAD joint ID. The simulation loads these absolute values and the grip scales from the project profile each time it compiles the robot.

Save the project and start a new simulation. The CAD bundle stores these settings in `cad/robot.ozcad/bundle.json` under `configuration.components`. They follow the component ID across port changes and reimports of the same assembly. Installed joint damping uses the CAD joint ID. Clearing the calibration in `ozton.json` leaves these component settings in place. Commit both files to share the same setup.
