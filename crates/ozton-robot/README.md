# Ozton robot description

The `document` module reads a GLB 2.0 file containing the `OZTON_robot` extension and embedded CAD. The `assembly` module resolves installed devices, wiring, mounts and drivetrain geometry for Hub and the `#[ozton::main]` macro. Build through Hub with a valid Cargo project.

## Conventions

- Lengths accept `m`, `mm`, `cm`, `in`, and `ft`; angles accept `deg` and `rad`.
- Coordinates are right / forward / up (`+X` right, `+Y` forward, `+Z` up) relative to the robot origin; zero yaw faces forward (`+Y`) and positive yaw turns left (CCW).
- Footprint extents are measured from the survey origin, and `tracking_origin` is a floor-level translation (`z == 0`) in those same coordinates.
