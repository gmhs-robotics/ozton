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
5. Save the project. Keep `cad/robot.ozcad/bundle.json` and `meshes.glb` together. **Reload model** reads the local model. Fetch again to import a newer assembly.

## Connect the drivetrain

In **Wiring**, assign the actual Smart Ports and Rust names. In **Drivetrain**, check the detected differential drive. Follow one side from motor to shaft to wheel, then check the other. Review the effective gear ratio and wheel contact positions. Save before compiling.

Use `#[ozton::main("cad/robot.ozcad")]` on the Rust entry point. In the grouped starter, `hw.drivetrain` owns the drive model and tracking sources. Initialize them as shown in [Tracking and localization](/docs/localization/). Keep mechanism motors outside that drive group.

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
