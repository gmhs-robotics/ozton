# Ozton robot description

Host-side schema for `robot.yaml` physical descriptions and CAD-derived hardware extraction (`ozcad`, `shafts`, `wiring`, `calibration`).

## Hardware sources

- **CAD projects** store geometry, Smart Port wiring, drivetrain detection, and calibration in `cad/robot.ozcad/` (owned by `ozton-robot-model`, interpreted here for differential drivetrain extraction and macro codegen via `#[ozton::main("cad/robot.ozcad")]`).
- **Non-CAD projects** describe chassis footprint, Smart Port devices, and optional surveyed sensor mounts in `robot.yaml`.

## Conventions

- Lengths accept `m`, `mm`, `cm`, `in`, and `ft`; angles accept `deg` and `rad`.
- Coordinates are right / forward / up (`+X` right, `+Y` forward, `+Z` up) relative to the robot origin; zero yaw faces forward (`+Y`) and positive yaw turns left (CCW).
- Footprint extents are measured from the survey origin, and `tracking_origin` is a floor-level translation (`z == 0`) in those same coordinates.
- Hardware definitions stay in `cad/robot.ozcad/` or `robot.yaml`; never duplicate derived footprint or sensor mounts into `ozton.json` or generated Rust config files.
