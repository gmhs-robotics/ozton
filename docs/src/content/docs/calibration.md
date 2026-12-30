---
title: "Calibrate from paired runs"
description: "Use a simulated run and repeated physical runs to test whether a change improves the model on data it has not seen."
---

## Collect comparable runs

Choose one route with a straight section and a turn. Keep the hardware revision, field, start and route selection consistent. Capture at least one completed simulation and one completed physical run with [logging](/docs/recording/) enabled. Recorded starts must be within **75 mm and 5°**.

A second real run matters. With one real recording the result is a training fit only. With more than one, Hub holds out the last real run for validation. Pick a representative run for that check.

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

For a CAD project, open **Robot → Physics → Device timing**. Select a wired device and set its report latency, jitter and loss rate. Jitter adds a uniformly sampled delay from zero through the chosen number of milliseconds. Motor velocity response is an additional time constant for the installed speed loop. Leave it at zero unless a measured trace supports a change.

Save the project and start a new simulation. The CAD bundle stores these settings in `cad/robot.ozcad/bundle.json` under `configuration.components`. They follow the component ID across port changes and reimports of the same assembly. Installed joint damping uses the CAD joint ID. Clearing the calibration in `ozton.json` leaves these component settings in place. Commit both files to share the same setup.
