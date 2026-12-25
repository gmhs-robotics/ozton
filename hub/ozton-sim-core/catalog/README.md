# Hardware and contact catalog

Edit one part, rebuild, then reimport any CAD whose stored properties should change.
Cargo watches the catalog directory, including new and removed files. The build
generates Rust constants, a [hardware index](../src/hardware.rs), family tables
and a symmetric friction matrix. Running the simulator requires no catalog files.

## Add a variant

Copy a file in the appropriate family. Use a lowercase file stem starting with a
letter, with underscores and digits as needed. The directory identifies the family.
For example, [the original 12-tooth pinion](hardware/gear/hs_12t.toml) contains

```toml
skus = ["276-2251"]
series = "hs"
teeth = 12
material = "steel"
```

A new tooth count in an existing series needs just one new file. Give it its own
stock number and update the measurements. Use multiple stock numbers in one
file for equivalent products. Test from the repository root with
`cargo test --manifest-path hub/Cargo.toml --locked -p ozton-sim-core -p ozton-sim-onshape`.

| Directory | What belongs here |
| --- | --- |
| [hardware/gear](hardware/gear) | One file per series and tooth count. Series are `standard`, `hs`, and `hs_v2`. |
| [hardware/wheel](hardware/wheel) | `kind` of `omni` or `traction`, `diameter_in`, and `mass_kg`. Use `legacy = true` for an older product sharing a size. |
| [hardware/flex](hardware/flex) | One diameter and Shore A hardness per product. Group relabeled stock numbers together. |
| [hardware/bands](hardware/bands) | Dimensions, brand, labels and a [compound](hardware/compound). Keep file stems stable because projects store them. Existing `order` values preserve menu and enum order. New models append by default. |
| [hardware/device](hardware/device) | One device per file, including the [Brain](hardware/device/brain.toml), [battery](hardware/device/battery.toml) and [radio](hardware/device/radio.toml). |
| [hardware/motor](hardware/motor) | Separate V5 and EXP electrical, thermal and curve measurements. [Cartridges](hardware/cartridge) own V5 output ratings. |
| [hardware/structure](hardware/structure), [sheet](hardware/sheet), [cable](hardware/cable) | Stock properties for cut or variable-length parts. |
| [simulation](simulation) | Family defaults, CAD fallbacks and solver parameters. |

## Shared properties

- `skus` lists globally unique stock numbers, primary first. `aliases` contains
  lowercase CAD label fragments. Prefer a distinctive phrase over a generic word.
- `mass_kg` is the mass of one part. Use `current_a` for sensor draw, `box_m`
  for three fallback extents, and the units in each field name for dimensions.
  Omit unknown optional measurements. A gear or Flex wheel without a stock mass
  uses geometry and bulk density on import.
- `material` references the file stem of a [bulk material](../../../common/ozton-physics/catalog/materials) with
  `density_kg_m3`. `surface` references a contact material with static `mu_s`
  and sliding `mu_k`. A material file may define both properties. For example,
  [ABS](../../../common/ozton-physics/catalog/materials/abs.toml) has density and contact data. The [Flex model](simulation/flex.toml)
  uses a rubber density estimate and a silicone surface.
- Record a measurement for two surfaces once in [contacts.toml](../../../common/ozton-physics/catalog/contacts.toml)
  with a source. The Toggle and Flex wheel use 1.5 static and 1.2 sliding.
  A missing pair uses the geometric mean of each coefficient. A measured pair
  missing only `mu_k` uses the configured sliding fraction.
- Optional `[metadata]` tables hold provenance, notes or vendor fields and stay
  out of generated code. Keep them at the end of the file. Family-specific
  data drives the corresponding typed model. The common index exposes only
  explicit properties, so callers can distinguish missing data from defaults.

## Behavior and import

The [importer](../../ozton-sim-onshape/src/vex_catalog.rs) checks the part number
and label for exact SKUs before trying aliases, names and dimensions. A unique
revolute mate can assign a motor or rotation sensor. Review ambiguous joints,
ports and polarity in the project. Gear meshes require explicit CAD relations.
Reimport preserves applicable project overrides.

The simulator has separate [motor curves](../src/components/electrical/motor/cartridge.rs)
for V5 and EXP. A new device protocol, force law, gear series or connection
requires a Rust implementation. Giving an unfamiliar device a TOML file alone
only makes its data available to code.

## Field parts with CAD

[cup.toml](../../../common/ozton-field/catalog/override/cup.toml) and
[pin.toml](../../../common/ozton-field/catalog/override/pin.toml) supply mass.
The [CAD measurement code](../../../common/ozton-field/build/piece_geometry.rs) reads each pair
of meshes in lower, upper order. Both halves share the divider origin. It computes
the collision shapes, floor support and nesting distance from the vertices.
[Stack assembly](../../../common/ozton-field/src/catalog/stack.rs) pairs the
finishes for each recorded variant and seats the pin on the cup axis. The field
setup and loader use the same calculation, including for inverted releases.

The [portable perimeter](../../../common/ozton-field/src/portable.rs) is a square.
The build measures its inside span, wall thickness and wall height. The metal
perimeter continues to use nominal measurements in the field catalog.

Replace the corresponding baked, metre-scale GLB in
[assets/fields/override](../../../assets/fields/override) and rebuild. Cargo watches
both files. The [field build script](../../../common/ozton-field/build.rs) reads
`field.glb` for the perimeter, tile, pin and cup, and `override.glb` for the tape,
goals, loader and Toggle. It emits Rust constants in Cargo's output directory.
Firmware and Hub consume those constants offline. A missing node, unbaked
transform or duplicate dimension in a part file fails the build.

The exports contain local parts. Keep assembly locations absent from the
meshes, rules and intentional clearances in the [setup](../../../common/ozton-field/catalog/game.toml)
or the relevant part file. The [measurement code](../../../common/ozton-field/build/cad.rs)
assumes the current local axes and part topology. Recheck those assumptions
when changing the export process. The simulator uses a convex pin and hollow
tapered cup to approximate the meshes. It computes inertia using the catalog mass
and the collision shape. Recheck floor contact and nesting with
`cargo test --locked -p ozton-field --features simulation initial_pieces_rest`.

Measured [contact surfaces](../../../common/ozton-field/catalog/surfaces) remain separate. IMU and distance
sensor measurement models live with `ozton-tracking`.
