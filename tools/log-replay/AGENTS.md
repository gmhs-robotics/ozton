# Ozton Robot Hub — agent interface

This directory contains the host-only engineering environment. It is an independent Cargo workspace, not a VEX firmware crate.

## First actions

From the Ozton root:

```sh
nix develop .#hub
cargo run --release --manifest-path tools/log-replay/Cargo.toml -- capabilities
cargo run --release --manifest-path tools/log-replay/Cargo.toml -- inspect /absolute/path/to/run.log
```

Agents should build once (`cargo build --release --manifest-path tools/log-replay/Cargo.toml --bin ozton-hub`) then invoke `tools/log-replay/target/release/ozton-hub` directly. The default target must be a desktop host, not thumbv7a-vex-v5. If the root Cargo config sets a VEX target, run in this crate directory or add an explicit host target. No X11, GPU, simulator, or Brain connection is needed for the CLI.

All analysis commands use JSON stdout, schema_version=1, with errors on stderr and a nonzero process exit. The CLI-only export command emits JSONL or human-readable text. `capabilities` lists command signatures. `serve` accepts one JSON request per stdin line, e.g. `{"id":1,"args":["inspect","/path/run.log"]}`. `mcp` exposes the same read and calibration operations through local JSON-RPC stdio MCP tools; configure your coding agent with the absolute binary path and args ["mcp"]. This adapter has not yet been integration-tested with an MCP client. It does not start a network server.

## Typical agent workflow

1. Inspect a log. Verify build provenance, sessions, clock offset, mode intervals, registration and recorded outcome. Preserve source line numbers. Do not infer actual contact or score from estimated pose.
2. Discover channels with `channels LOG 0`; exact channel names include stream identity. Use `events LOG 0 0 200`, `query LOG 0 KIND START END OFFSET LIMIT`, or `series LOG 0 CHANNEL START END OFFSET LIMIT`. Time is seconds relative to the session; raw timestamps remain in fields.
3. Select the appropriate enabled interval, exclude collisions, stale samples, interrupted commands and estimator resets, and verify units. Compare repeated runs; no global claim from a single experiment.
4. For geometry and feedforward, use `calibrate CSV [EXPERIMENT]`. The CSV schema is version,time_us,kind,name,a,b,c,d,e. Inspect calibration::COLUMNS for meanings. Fit-response uses a first-order delayed model and a chronological holdout; only a candidate PI is returned when the fitted positive-gain model beats a persistence baseline. Never treat it as proof of stability or deploy it automatically.
5. Report parameters, units, sample counts, error/holdout metrics, evidence and limitations. Preserve unmeasured values as missing. Do not convert request values to measured voltage or RPM without checking the logged semantics.
6. Write actual firmware changes only if the user explicitly requests them; use a separate validated change. The hub itself never writes firmware.

## Robot projects

```sh
ozton-hub init ./robots/mybot MyBot
ozton-hub validate ./robots/mybot/robot.json
ozton-hub import ./robots/mybot /path/to/run.log
ozton-hub runs ./robots/mybot
```

Edit robot.json to set physical dimensions, center offset, sensor mounts, drive geometry/gear ratios, expected ports, controller settings and optional CAD references. Mark geometry_measured only after survey. Placeholder values are not measurements. CAD metadata is not yet an articulated model importer. Controller/tracking/mechanism blocks are extensible JSON, not validated firmware-specific Rust generation. New projects disable historical Override auto-survey. Known historical Override builds in the viewer get surveyed chassis footprint and range mounts only; height remains a placeholder unless configured.

Use `cargo run --release --features gui --bin ozton-replay -- robot.json` for geometry preview, or append robot.json after a run log to use it in replay. The UI is a consumer of the same core; no analysis logic should be duplicated there.

Keep changes to this standalone crate; do not add firmware dependencies, network fetches, simulator state or invented telemetry. All recording decoding belongs to the shared binary schema and Hub.

## Path planning
The plan schema and Rust export live in `src/planner.rs`. `plan-inspect PLAN_JSON [ROBOT_JSON]` reports authored geometry, sample counts, center bounds and sharp reversals; `plan-rust PLAN_JSON` returns the host-side Rust module. Both are also available through MCP. Use the actual robot limits in the application's build.rs and call the generated write_path helper to emit precomputed samples and their exact limits. Do not invent gains or claim that geometric checks guarantee safe obstacle clearance. Do not replace Ozton's host path parameterization with an independent approximation. The GUI writes editable JSON, so agents can author plans directly using the same schema.

## Firmware deployment
A Rust application folder is the project. Use project-info to inspect Cargo metadata and optional ozton.json; builds are ignored local artifacts in .ozton/builds. Build and upload are independent. Use build DIRECTORY competition|logging [nix], builds DIRECTORY and verify-build DIRECTORY ID. Never assume the latest build is the user's intended build. Physical upload is a direct user action: the Hub UI has a one-click Upload button for the selected staged artifact and slot, while the CLI requires explicit authorization, exact artifact ID and slot, with --confirm. Never trigger physical upload through MCP, analysis, or tuning actions; do not start, stop or otherwise manipulate the robot through those actions. Build scripts execute arbitrary project code, so only build trusted projects. 
