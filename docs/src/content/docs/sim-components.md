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
