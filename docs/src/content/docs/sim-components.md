---
title: "Onshape and simulation components"
description: "Turn an assembly into a driveable model and check that each motor, wheel and sensor is connected to the right part."
---

## Prepare the assembly

Open the assembled robot in Onshape. Verify that the chassis is rigid, every moving shaft has the intended freedom and gear relations connect the shafts that should move together. Confirm wheel size, motor cartridges and which way the front faces. Visual alignment alone does not define a joint.

The [starter](/docs/simulator/) already has an imported bundle. For a new import, use an Onshape account with access to the document. Hub reads `ONSHAPE_ACCESS_KEY` and `ONSHAPE_SECRET_KEY` from its environment, or the per-user `~/.config/ozton/onshape.json` with `access_key` and `secret_key` fields. An absolute `XDG_CONFIG_HOME` replaces `~/.config`. If either key variable is set, provide both. Keep credentials outside the project.

## Import and inspect

1. Open the robot project in Hub and save any pending changes.
2. Go to **Robot → Model → Onshape assembly**. Paste the URL of the assembly tab into **Onshape URL**. Choose **Fetch from Onshape**.
3. Read **Last import report**. Compare the part, body, revolute, gear relation, wheel, sensor and motor counts with the assembly. Check for a missing Brain or battery before trusting mass estimates.
4. Select components in the tree. Inspect the highlighted geometry and the properties for that selection. Resolve custom parts and uncertain assignments before continuing.
5. Save the project. Commit `robot.ozton`. **Reload model** reads the local document. Fetch again to import a newer assembly.

## Create named devices

1. Open **Robot → Devices** with the port icon on the top bar. Select **Add a device → Motor**, choose a physical component, then select its Smart Port. Occupied ports are dimmed.
2. Name the motor `intake`, then set the cartridge and direction. Select **Done**, review **Generated fields** and save the project.
3. Rebuild. Inside `#[ozton::main]`, move the initialized motor into your robot with `let intake: ozton::vexide::smart::motor::Motor = hw.intake;`. Moving it twice is a compile error. Rewiring the component preserves its name. Renaming or deleting a field requires updating any Rust references.

Select a device row to edit it. Select its port badge to rewire it. **Cancel** discards the draft. **Delete** removes the Rust field and leaves the physical component in place.

Use **Physical wiring** to assign ports without creating fields, for example before adding a drivetrain. An explicit Onshape port tag can supply wiring. Use **Additional physical components** for parts absent from CAD.

Add the Brain display and either controller explicitly, even on a robot with no other devices. The starter names its display `display` and primary controller `controller`. Use `Hardware::ports()` for expected Smart Port diagnostics and `Hardware::footprint()?`, `Hardware::tracking_origin()` and `Hardware::calibration()` for metadata. Unused ports and the underlying peripherals stay private.

### Device coverage

| Selection | Firmware behavior |
| --- | --- |
| Motor, rotation, inertial, distance | V5 or EXP motor and typed sensors. A surveyed sensor with a mount uses `Mounted<Sensor>`. Each device has a unique field such as `hw.lift_motor`. |
| Optical, Vision, AI Vision, GPS, electromagnet | Native vexide devices. Configure GPS offsets and starting position in meters and initial heading in vexide degrees. Configure vision signatures in Rust. |
| Serial and radio link | Select a free port and baud rate or a link ID and manager/worker role. A competition radio reserves its port for diagnostics only. |
| Three-wire | Choose Brain or an expander Smart Port, then A–H. Digital input covers switches. Digital output covers solenoids and LEDs. Other choices include analog input, PWM, servo, motor, accelerometer, addressable LEDs, gyroscope, light sensor, line tracker and potentiometer. |
| Paired three-wire | Encoders and ultrasonic range finders reserve A+B, C+D, E+F or G+H together. Select the first port. An expander is shared internally across its named devices. |

This covers the device constructors in vexide 0.9.0-beta.1. Battery telemetry is a module API. The workcell arm and light tower have device type codes only. Firmware support does not imply sensor simulation. The simulator models the existing physical motors, rotation, distance and inertial devices. The host SDK tracks ADI banks and serial mode, but does not simulate external three-wire hardware, serial or radio peers, advanced camera observations, optical readings, GPS fixes or electromagnet forces.

## Connect the drivetrain

1. Select **Devices → Add a device → Drivetrain**. Choose the wired motor ports for **Left** and **Right**. To release a motor owned by a standalone field, first select that device and select **Delete**.
2. In **Tracking**, select up to eleven mounted sources, including at most one IMU. A rotation source needs a passive tracking wheel. The drive always includes its motor encoders.
3. In **Settings**, enter a Rust name and expand **Wheels and origin**. Use **Choose drive wheels** to select the actual wheels on both sides. Check shaft connections, wheel diameter, track width and gearing. Hub validates the selected sides against CAD. Select **Done**, save and rebuild.

To edit an existing drivetrain, select its named device in **Devices**. The starter names this compound device `drivetrain`. Its `hw.drivetrain` owns the model, tracking sources and velocity configuration. Initialize it as shown in [Tracking and localization](/docs/localization/). Removing the drive releases its components without creating any standalone fields. For a project with no drive, skip these steps.

## Test components in isolation

| Symptom | Inspect first |
| --- | --- |
| Motor spins and wheel stays still | Motor-to-joint binding and gear relation |
| Model creeps or hops on startup | Wheel contact height, interpenetrating geometry and joint limits |
| Mechanism moves through a frame member | Collision geometry and the allowed motion of both bodies |
| Rubber band or string pulls sideways | Attachment bodies, anchor coordinates and routing through the mechanism |
| Sensor rays start in the chassis | Selected component, mount frame and bearing |

Use **Starting pose** to inspect the initial joint configuration. Check range of motion before adding a load. Use **Physics** for the physical configuration and **Tracking** for manual AprilTag placement. Then run a short practice session and compare joint movement with motor input.

## Update an existing model

Save a known working revision before reimport. Hub retains authored configuration for matching component IDs. If a replacement part lost its identity, use **Detach for reimport** on the old part when prompted, save, fetch again and assign the port to the replacement. Check the import report, wiring and starting pose after every assembly change.

## Match the model to measurements

Use the [calibration runs](/docs/calibration/) to separate losses before changing **Physics**. Each measurement has one owner.

| Observation | Where to adjust it |
| --- | --- |
| Slow start in both directions | Installed motor friction replaces the catalog no-load loss. |
| Speed-dependent coast-down | Viscous damping on the coupled joints. Gear efficiency belongs to the CAD relation. |
| Driven wheels slip on tile | Select the wheel under **Wheel contacts**. Foam grip scales peak and sliding friction for its material pair. Rolling resistance opposes tread rotation. |
| Omni wheels resist a sideways pull | Roller resistance responds to load. Bearing drag responds to speed. An unmeasured omni wheel still has roller inertia. |
| Supply voltage drops under load | Pack resistance acts on total battery draw. Set Smart Cable length per motor under **Device properties** to estimate wire, connector and eFuse resistance. A measured series resistance replaces this estimate. |
| Heading error grows with turn angle | IMU scale error is fractional. A value of 0.01 adds 1% to the measured turn. Stationary calibration removes bias only. |

Save the project and start a new simulation after changing a component. Each physics preset uses Rapier traction. **Physics experiments** groups the switches for isolating sensor noise, motor limits, heat, battery sag and mechanical drag.

Wheel width comes from CAD bounds. Reimport wheels if the import report warns that geometry was missing. When a composite wheel exposes distinct rim meshes, the importer measures the roller radius and projects each part’s inertia onto its bearing axis. Otherwise a single equivalent roller uses an estimated 5% of wheel mass and the solid-cylinder inertia ratio. This estimate needs a sideways pull test. A measured roller profile can replace it.

Brake shorts the winding at the motor bridge. Hold uses the position controller. Its gain remains an estimate. The V5 pack uses the catalog discharge curve. You can set any nonnegative cutoff. A cutoff above the loaded pack voltage produces a simulated brownout, even at full charge.

Rotation reports start at 20 ms. Firmware can request intervals in 5 ms increments. Smart Port latency is additional delivery time. The rotation velocity filter and the clear-sheet infrared return are estimates. The default detection threshold assumes a head-on reference target at the two-metre range limit. A close clear panel may return a reading, while a weaker reflection allows a target behind it to register. Setting `min_return` to zero accepts any positive return. Check distance readings against the actual field before relying on a wall reset. The portable PVC perimeter and clear robot panels have different optical properties.
