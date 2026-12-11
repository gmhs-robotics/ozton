# Ozton robot description

Host-only Serde schema and deterministic Rust generator. The authoritative project hardware file is robot.ron. RON is an adapter over the typed schema, not the runtime representation. No parser enters the V5 dependency graph.

Lengths use M, Mm, Cm, In, Ft; angles use Deg or Rad. Coordinates are right/forward/up in the fixed survey, yaw CCW from forward. Footprint extents are from the survey origin, and tracking_origin is a floor-level translation in those same coordinates. The Hub derives the rebased footprint and range mounts from this description; never duplicate them in ozton.json. Height may be None; the Hub's display height is then illustrative.

Device entries own smart port, kind, motor cartridge and direction, optional surveyed mount, and an inventory label. Differential groups define ordered motor names and driver/driven tooth-count chains. Tracking declares drive encoder use, ordered wheel/range devices and the IMU. Named settings have typed variants for lengths, angles, scalar gains, SI velocities/accelerations, milliseconds, flags and counts. All references and dimensions are validated before generation; domain-specific constraints still belong to Ozton's builders.

Open a Rust project in Hub, select Robot setup, create or edit robot.ron, then **Save RON + generate Rust**. For agents:
```sh
ozton-hub description-read /path/to/project
ozton-hub description-generate /path/to/project
```

Generation writes src/robot_config.rs and refuses to overwrite a handwritten file. The generated module uses regular Ozton quantities, footprint, device constructors and gearing; the consuming code chooses tracking composition and controller builders. Firmware needs the Ozton dependency; host build scripts using the module need ozton-math. The generated SOURCE_RON exists only on the host and enables a stale-source check in build.rs. If generation is interrupted, the build must reject stale generated configuration. The Hub also regenerates changed descriptions automatically before building; no runtime or firmware build-script RON parser is introduced.

In Override, robot.ron and generated Rust are checked in; build.rs refuses source mismatch or tracking topology inconsistent with the handwritten survey. Custom mechanism behavior, autonomous and driver code are unchanged. New device kinds, ADI devices, non-differential models, additional units and settings can be introduced as schema variants without introducing arbitrary Rust expressions into configuration. GUI edits serialize a normalized RON representation and do not preserve comments. Historical logs do not yet embed a description snapshot.

See fixtures/override for the actual migrated survey. Hub CI parses it, compares generated Rust against the fixture and compiles the footprint against ozton-math.

## Build integration

The Hub provides `scaffold-build DIRECTORY` and a Generate build.rs action for applications without an existing build script. The template uses shared dependency-free `build_support.rs` from the sibling Ozton checkout. Existing build scripts are never overwritten. For applications already using host-side ozton-math, `path_support.rs` supplies the shared precomputed path writer; use `build::generate_file` for each handwritten generator. No new Cargo dependency is required for this migration.
