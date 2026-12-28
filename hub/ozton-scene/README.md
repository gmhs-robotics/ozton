# Ozton scene

A Rust library for field placement, CAD materials and playback. Hub owns GPU buffers, cameras and viewport controls. The library reads the original CAD and decoded sessions without a graphics context.

## Assets

- [Override field exports](../../common/ozton-game/fields/override) contains the base geometry, game fixtures and layout. GLB root names identify reusable parts. The layout binds their surfaces to catalog IDs. Match and skills placements come from the simulation field specification.
- [Shared finishes](../../common/ozton-game/catalog/finishes.toml) defines sRGB swatches, linear roughness and metallic factors, optional opacity, transmission, index of refraction and surface type. Hub and Blender share the catalog. The vertex buffer carries a build-local finish index, which the exporter resolves to a named material with its optical properties, grain axis, scale and variation before invoking Blender. These values approximate the visible finishes. They have no effect on physics.
- [VEX part finish rules](catalog/vex.toml) maps VEX numbers, cleaned Onshape labels and assembly-specific feature names. Multi-surface parts use the source GLB color factors as identifiers within that part. Unrecognized assignments keep the source appearance and appear in the Hub journal.
- `texture::Surface::tile` produces repeatable 512 × 512 linear RGBA8 tiles. Subtract 0.5 from each channel to read tangent slopes in RG, roughness offset in B and relative albedo variation in A. Use `repeat_m()` for the physical repeat distance. Hub embeds filtered mip levels starting at 256 × 256.

The build also bakes a field-wide wear map in [wear.rs](build/wear.rs). Its overlapping tyre paths and scuffs represent prior use. The viewport samples its mip levels in field coordinates. Blender packs the same map and uses it to vary the colour of the diffuse tile nodes. The torn foam and compressed seams are visual geometry. They do not change contacts or simulation timing.

## Robot geometry

Keep the full-resolution GLB in the project CAD bundle. Each instance references a source mesh and retains its node chain, occurrence path and transform. Materials are assigned before Hub builds viewport levels of detail. A specific occurrence can use a different finish without changing other copies of the mesh.

Hub recognizes passive hardware from the part number, name and assembly context. For example, a shaft collar exported as `Cut-Extrude2` identifies other copies of its mesh within the same GLB. The same feature name on an unrelated mesh stays independent. Flex wheel hubs remain individually selectable.

For closed 276-2172 chains, Hub locates the roller axes in the source mesh and follows the pitch between neighboring pins. In setup, distant views show rollers, pins and side plates. Close views and picking retain the original triangles.

In simulation and body-pose replay, a chain wrapping two equal sprockets advances one link per tooth. The renderer measures shaft rotation relative to the chain carrier, so scrubbing the recording also restores the chain phase. The renderer and solver share pin spacing and hanging curves. Relative shaft rotation shifts slack between the spans. With chain tension enabled the solver transmits angular impulse when a span pulls taut. Optional link contacts resolve oriented link envelopes against field and game geometry and feed impulses back to the shaft and carrier. This constrained path model does not simulate derailment, breakage or free links. Open or ambiguous routes and recordings without the required body poses retain the CAD geometry.

Select a clear sheet to see its measured gauge. **Use polycarbonate** applies the material to the selected occurrence. For previously saved sheets, select the part in the viewport and choose **Use CAD thickness** to restore both gauge and developed area. The gauge comes from opposing faces, so bending a sheet does not turn the depth of the bend into its thickness.

The bundled drivetrain is covered by the standard tests. To check the external CAD Lab fixture as well, set `OZTON_CAD_LAB_BUNDLE` to its absolute `cad/robot.ozcad` directory and run `cargo test --locked -p ozton-scene -p ozton-hub --lib -- --include-ignored`.

An optional `materials.json` beside `meshes.glb` contains an array of overrides. Use the complete occurrence path and one catalog ID for each original primitive in GLB order.

```json
[
  {"occurrence": ["assembly-id", "part-id"], "slots": ["aluminum"]}
]
```

Duplicate or missing paths, unknown materials and incorrect slot counts produce load errors. Reload the project after editing the file. Keep a copy of local overrides when replacing the CAD bundle.

## Playback

Sample `replay::Frame::at(session, seconds)` on the recording timeline. Query pose, joint, simulator body and piece tracks independently. Missing tracks remain absent. Robot-relative body playback uses the chassis pose at the body snapshot timestamp. A piece retains its original index even when other pieces go inactive.

Robot and field data use metres, right / forward / up, and radians. The glTF view maps these coordinates to (right, up, −forward). Piece quaternions are XYZW in view coordinates. Apply the project CAD alignment and unit scale before placing the assembly.

Run `cargo check --locked -p ozton-scene -p ozton-hub` from the repository root. Open the drivetrain example in Hub to inspect playback and viewport rendering.
