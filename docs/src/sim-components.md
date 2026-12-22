# Robot components and simulation accuracy

A component represents an installed device or a structural member. Keep the identity of each CAD part. Create a separate physics body only where two parts can move independently.

For example, bolt a rail, crossbar and gussets together and their masses, centre of mass, inertia and collision shapes belong to one rigid assembly. A hit on the end of the rail produces a force and a moment on the assembly. Joints transmit loads to moving assemblies. A wheel, pivoting arm or independently spinning gear needs its own motion. Two gears fixed to the same shaft can have different tooth clearances while sharing one rotating body. A separate solver joint for every screw adds work and can introduce artificial flex.

The 28002A fixture has a chassis and 16 rotating bodies. `SimRobotSpec::structures()` exposes each rigid body and its CAD occurrence paths. Collision accuracy depends on the imported compound shapes. Thin rails, overhangs and intake openings deserve inspection. This model cannot predict individual bolt stress, frame bending or permanent damage.

## Where the code lives

```text
Robot project
  Cargo.toml + Rust firmware ── host build ── V5 SDK calls
  robot.yaml + cad/robot.ozcad/ ── compile ── installed robot
                                              │
hub/ozton-sim/                 SDK bridge and simulated competition clock
hub/ozton-sim-core/src/
  spec/bundle.rs               wiring, CAD bindings and robot construction
  components/
    electrical/                battery, brain, motor, radio, smart_port
      motor/                   cartridge, drive, encoder, profile, thermal
    mechanical/                chassis, structure, contact, chain, spring
      gears/                   standard.rs, hs.rs, hs_v2.rs and shared spur geometry
      wheels/                  omni.rs, traction.rs and shared contact limits
    sensors/                   distance, imu, rotation
  physics/                     rigid bodies, contact solver, joints and sampling
  field/                       placement and field materials
hub/ozton-sim-opt/             host build, recordings, batch goals and calibration
hub/ozton-hub/ + ozton-cli/    interactive practice and headless runs
robot/v5-sim/                  optional route, path and pose observations
```

A device owns its response and state. The solver supplies shared inputs such as contact velocity, normal impulse, shaft angle and bus voltage. For example, the motor draws current from the battery, the gear transmits shaft torque after taking up clearance, and the wheel exchanges impulses with the tile. The encoder counts shaft travel even when the wheel skids. Pose error can therefore grow without a simulator rule that moves the estimate away from truth.

## Gear and wheel families

Each family file lists all its sizes. The Onshape importer checks the part number first, then uses the part label and available geometry. Reimport CAD to apply updated wheel masses. Opening an existing bundle preserves its stored mass properties.

| Family | Sizes | Behaviour |
| --- | --- | --- |
| Standard and original high-strength gears | 12, 36, 60, 84 teeth | Each family supplies its face width. The high-strength 12T pinion is steel. |
| High-strength v2 gears | 24, 36, 48, 60, 72, 84 teeth | The 24T gear is steel. Pitch radius determines how far the shaft turns to take up clearance. |
| Omni wheels | 2, 2.75, 3.25, 4 inches | Free rollers resist lateral motion through bearing resistance and drag. |
| Traction wheels | 2.75, 3.25, 4 inches | A continuous tread resists lateral motion directly. |

The [VEX gear catalog](https://www.vexrobotics.com/gears.html) and [wheel catalog](https://www.vexrobotics.com/wheels.html) identify the parts. Measure backlash, grip and roller drag on your assembly. The defaults are provisional.

For a gear without a CAD size, set `"size": {"series": "high_strength_v2", "teeth": 48}` in its gear entry. Supply either `backlash_rad` at the shaft or `backlash_m` for the full tangential travel at the pitch circle. The same tangential gap allows half as much rotation on a 48T gear as on a 24T gear.

For an omni wheel, add a `rollers` object to the wheel entry to simulate each roller's spin. The following example uses synthetic measurements.

```json
{
  "components": {
    "wheels": {
      "wheel-body": {
        "rollers": { "count": 12, "radius_m": 0.005, "inertia_kg_m2": 1e-8 }
      }
    }
  }
}
```

Count the equally spaced contact positions around the rim, including staggered rows. Radius and spin inertia describe one roller. As the wheel turns, the contact point selects the active roller. Unloaded rollers coast and slow under bearing drag. The solver uses one wheel collider, so it cannot predict impacts in gaps between rollers. Omit `rollers` to use the negligible-inertia approximation with rolling resistance and drag. Traction wheels reject roller geometry.

## Installing and measuring parts

Use the [Onshape workflow](sdk-sim.md) and bind ports in `robot.yaml`. A Brain or battery added before its CAD model is available runs the same component code. Include its mass once. Profiles use stable device, body, joint and relation IDs from the bundle. Rewiring a port preserves the device's measurements. The following excerpt from `cad/robot.ozcad/overrides.json` uses illustrative IDs and values. Merge only entries that apply to the assembly.

```json
{
  "components": {
    "gears": {
      "intake-pinion": {
        "joint_id": "shaft-a",
        "meshes": ["mesh-ab"],
        "occurrence": ["intake", "pinion"],
        "backlash_rad": 0.012
      }
    },
    "chains": { "sprocket-relation": { "slack_rad": 0.02 } },
    "springs": { "arm-hinge": { "rest_rad": 0.4, "stiffness_nm_per_rad": 1.2, "damping_nm_s_per_rad": 0.05 } },
    "wheels": { "wheel-body": { "mu_slide": 0.55, "peak_slip_mps": 0.07 } },
    "motors": { "left-front": { "series_resistance_ohm": 0.08, "initial_temperature_c": 32.0 } },
    "imus": { "heading": { "calibration_ms": 1500 } },
    "rotations": { "tracker": { "shaft_clearance_rad": 0.01 } },
    "distances": { "front": { "half_angle_rad": 0.03, "min_return": 0.1 } },
    "smart_ports": { "front": { "latency_ms": 10, "jitter_ms": 2, "loss_probability": 0.01 } },
    "self_contacts": [["arm-body", "frame"]]
  }
}
```

- A gear owns full reversal travel at its shaft. The mesh converts both contributions to the same shaft and engages one flank at a time. Avoid counting the same measured gap twice. Zero play retains rigid coupling. A unique gear on the rotating body binds automatically. Where several fit, give the exact occurrence path and mesh IDs. Without an unambiguous part, the model retains a shaft and relation binding.
- A chain replaces a specified relation with an uncrossed drive. Slack is measured at the driven shaft. Individual links, tensioner deformation and skipped teeth are outside this model. A spring acts on a named hinge. Enable self-contact for specific pairs that can collide, up to 30 pairs. Check the collision shapes first.
- The [V5 motor](https://kb.vex.com/hc/en-us/articles/360035591332-V5-Motor-Overview) reports cartridge-dependent counts. The model samples shaft travel, derives velocity from count differences, limits current as it heats and distinguishes PWM supply draw from winding current. Electrical and thermal constants need bench validation.
- The [rotation sensor](https://kb.vex.com/hc/en-us/articles/360051368331-Using-the-Rotation-Sensor-with-VEX-V5) follows its shaft. A loose hub takes up clearance after reversals. The inherited 4096 effective counts per turn is an adjustable assumption in `counts_per_rev`. Centidegrees are the reporting unit.
- The [inertial sensor](https://api.vex.com/v5/home/cpp/Smart_Port_Devices/Inertial_Sensor.html) integrates local angular velocity. Motion during calibration contaminates the estimated zero rate. Each unit has its own state. The default 60 ms calibration is accelerated. Measure the actual startup interval for timing tests. Pitch and roll still use simulated attitude.
- The [distance sensor](https://kb.vex.com/hc/en-us/articles/360050696511-Using-the-Distance-Sensor-with-VEX-V5) checks the 20–2000 mm range. A configured beam samples the centre and rim. Moving assemblies can block it. The mounting body is excluded to avoid hitting the sensor housing. Surface angle and range affect return strength and jitter. The diffuse-return approximation and confidence values need measurements for each target material. The default centre ray has no measured beam width.
- Smart Port reports retain capture timestamps through delay and loss. A stale observation can affect a controller even when its captured value was exact. Keep the same seed and wiring to repeat a trial.

A field setup file can also vary grip and initial piece placement. Pass its path as the field argument. For example, the following JSON uses match scoring.

```json
{
  "layout": "override_match",
  "components": {
    "placement_jitter_m": 0.005,
    "tiles": [{ "min_m": [0, 0], "max_m": [1, 1], "grip_scale": 0.6 }],
    "pieces": { "friction": 0.5, "restitution": 0.1 }
  }
}
```

## Installing a rubber band on an odometry pod

1. In the Onshape assembly, create an explicit **Mate connector** on the chassis part and another on the moving pod part. Put the connector origins at the points where the band pulls. Give them distinct names such as `Odo Band Frame` and `Odo Band Pod`. Keep the pod's **Revolute** mate. The band can be omitted from the CAD geometry.
2. Reimport the assembly in the Hub. Open **Simulation & Onshape CAD → Rubber bands → Add rubber band**, then select each named connector. The connectors must belong to separate simulated rigid bodies.
3. Measure the installed band with a ruler and force gauge. Enter the anchor spacing in millimetres where the band starts to pull, with zero force, then enter measured pulling forces in newtons at longer spacings. Cover the full travel of the pod. For a loop or multiple bands sharing the same hooks, measure the total pull of the installed arrangement.
4. Select **Keep band**, then **Save Overrides**, and start a new simulation. Edits use stable connector IDs, so renaming a connector in Onshape preserves the binding after reimport.

The band pulls along the line between the anchors, including while the robot is disabled. Its leverage changes as the pod moves. The model goes slack below the first measurement, interpolates between measurements, and holds the final measured force at greater spacings. It models a direct pull between two anchors. Routing around a pulley or guide would require additional modeling.

## Running firmware without Ozton

Point Hub or `ozton-cli sim-run` at a Rust project with a model and port mapping. The tested route uses host-buildable vexide 0.9.0-beta.1 with its default SDK. The builder selects the host SDK through Cargo configuration and isolates the lockfile with Cargo 1.97 or newer. No simulator calls are required for driver control or autonomous execution. Set `package.default-run` for a project with several binaries.

A V5-only executable, target-specific assembly or a different runtime without a compatible host SDK requires an adapter. Check each SDK device used by the robot. Optical, vision, GPS and pneumatic behaviour are outside this validation. Host CPU and memory measure the desktop process.

For optional integration add a path dependency on `robot/v5-sim` named `v5-sim`. These functions are inert on the Brain. Ozton re-exports them as `ozton::sim`. Host builds enable logging on direct Ozton dependencies so existing motion and localization telemetry reaches the viewer.

```rust,ignore
use v5_sim::{Pose, expect_route, path_sample, report_pose, route_completed};

expect_route();
for (i, point) in planned_points.iter().enumerate() {
    path_sample(1, i as u64, *point);
}
// During the real control loop, publish the robot's own estimate.
report_pose(Pose { x_m, y_m, heading_rad });
// Call only after the routine has finished successfully.
route_completed();
```

Use a fresh path ID and zero-based indices. Without an estimate, localization metrics are null. Without a route event, completion means the requested duration elapsed. Explicit completion ends an autonomous run after a 250 ms recording tail. Compare motion over equal time windows, especially when coasting.

Repeat the firmware compatibility check from the repository root with `cargo test --locked --manifest-path hub/Cargo.toml -p ozton-cli --test standalone -- --ignored`. It builds a temporary robot, drives it with scripted sticks, runs autonomous and compares the same firmware with observations enabled.

## Which errors can flip an autonomous result?

These priorities estimate risk for drivetrain autonomous runs. A mechanism that must hit a narrow scoring window can move backlash or compliance to P0.

| Priority | What to verify | How a run can fail |
| --- | --- | --- |
| P0 | Wiring, gear sign, field origin, start, contact geometry, firmware timing and independently observed success | A clean return can mask a missed score, collision or timeout. Unsupported devices can invalidate the whole run. |
| P1 | Wheel grip under load, effective radius, battery sag, startup calibration, latency and missed observations | A stop overshoots, a wall reset fails or the estimated heading diverges. Measure these first. |
| P2 | Gear clearance, chain slack, motor mismatch, hot starts, rolling resistance, piece placement | Reversals and repeated cycles lose travel or exceed the deadline. Verify cold and warm runs. |
| P3 | Frame flex, wear, damaged parts, local surface and optical properties | Rigid assemblies and approximate returns miss some failures. Inspect problems that repeat at a specific contact. |
| P4 | Cosmetic mesh and fastener detail with no change in mass or collision shape | Low impact on motion. Prioritize clearance over visual detail. |

Place optional `sim-goals.json` beside the robot manifest. Each key matches the requested route argument. Unspecified goals produce null success. The following example checks position, heading, elapsed time and collision time. A scoring routine can also require `"minimum_score": {"skills": 2}`, or a `red` or `blue` threshold.

```json
{
  "default": {
    "position": { "x_m": 0.0, "y_m": 0.75, "tolerance_m": 0.05 },
    "heading": { "deg": 0, "tolerance_deg": 3 },
    "deadline_s": 3.0,
    "max_collision_s": 0.0
  }
}
```

Run a spread of starting positions and headings with `ozton-cli sim-batch ROBOT default empty 20 12 5 4 1.5` for 20 trials, 12 seconds, 5 mm jitter, four workers and 1.5 degrees of heading jitter. Record failures by criterion.

## First real driving session

1. Survey starts, wheel rollout, mass distribution and free travel at reversals. Record battery state and motor temperatures. Verify port direction and units at low speed.
2. Capture synchronized overhead poses plus firmware commands, DRIVE and motor observations. Include starts, stops, reversals, turns in both directions, a loaded push and a complete routine. Measure goal outcomes independently.
3. Align separate recordings with two distinct events visible in both. Use `ozton-cli sim-calibrate ROBOT ROBOT_LOG 100 fitted.json camera.json`. The camera log path is relative to the reference file. Replace the example times with observed event times in seconds.

```json
{
  "log": "iphone.log",
  "source": "camera",
  "robot_events_s": [1.2, 15.7],
  "camera_events_s": [0.5, 15.0],
  "max_gap_s": 0.1
}
```

4. Compare motor speed with shaft observations and chassis motion with independent camera motion. DRIVE-only command reconstruction is diagnostic. Do not infer slip from two estimates that both use drive encoders.
5. Reserve unseen runs for verification. Compare endpoint, heading, elapsed time, collisions and score. In particular, count real failures the simulator predicted would pass. Keep provisional parameters separate until the model predicts those held-out runs.
