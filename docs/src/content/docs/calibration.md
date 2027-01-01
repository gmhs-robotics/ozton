---
title: "Calibrate from sessions"
description: "Use physical recordings and a Hub-generated simulation to fit and validate hardware parameters."
---

## Collect comparable runs

Choose one compiled autonomous route with straight travel, turns and stops. Include repeated mechanism strokes when you want to assess their response. Keep the robot build, field layout, alliance, side and starting pose consistent. Device measurements can span revisions of the same application with unchanged hardware. Hub compares trajectories only for matching builds and starts within **75 mm and 5°**.

Enable [logging](/docs/recording/) for route events, registered poses, tracking and the devices you want to measure. Record each attempt in its own SD or USB recording. Calibration uses the samples up to a stop or failure, or the last recorded sample if the end event is missing. Use the same field setup and startup mechanism configuration each time. A fixed, field-registered camera with a visible robot tag provides an independent check on translation and yaw.

One physical run supports a training fit. With multiple physical runs, Hub holds out the last recording for validation. Include a representative repeat last.

### Optional Smart Port measurements

Ordinary telemetry records when the program polls a device. Polling gaps alone cannot tell you whether a packet was lost. For an instrumented capture with `log-hardware`, call `Frame::smart_port_receipt` for each delivered packet. Supply the port and two timestamps on the same clock, one from sampling and one from delivery. Pass the sender's consecutive report number if available. Leave it absent when you only know the application's logging sequence.

Hub reads the `SMART_PORT` rows, estimates latency from the minimum delay and jitter from the delay range, and checks the estimates against the held-out capture. Source counter gaps support a loss estimate only in recordings without telemetry gaps. A device clock with an unknown offset cannot establish latency. Review the skip reasons in the device section before applying the result.

## Run calibration

1. Open **Calibration** and choose **Include** beside each physical recording, or use **Add sessions…** to import SD files. Include a camera recording for each run if available. Combined recordings already carry their camera observations.
2. Save the project with the route you want to simulate. Select **Run calibration**. Hub builds the project and runs the route at **Ultra** quality. One baseline serves the matching recordings and is saved in the project's simulation recordings.
3. Hub uses the last physical recording’s route, alliance, side and start pose, and the recorded field. For SD logs without a field ID, it uses the route's configured layout or the game default. The route's saved placement supplies any preload.
4. Review the alignment, skipped inputs and held-out results before applying the proposal. A stopped simulation can still provide a baseline for the devices it exercised. Check the stop reason and the sample counts for each fit.

## Decide whether to apply the fit

Hub fits supported motor, power, tracking and sensor measurements from available samples. Existing wheel contact and joint damping settings stay in the project. Use the recorded response to tune PID and stopping settings.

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

Register the function in `DEFAULT_METHODS` for Hub. A caller can also pass a method list to `Dataset::with_methods` or `fit_sessions_with_methods`. New persisted quantities need a typed profile field and a consumer.
