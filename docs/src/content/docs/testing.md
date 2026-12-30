---
title: "Behavior tests and MCP"
description: "Repeat an autonomous routine with controlled variation, save the failures and replay a specific seed."
---

## Define what passing means

A **route** is compiled Rust. A **behavior profile** describes simulated interactions and checks. For example, a profile can wait until the robot faces a target, require it to stay still, then release a piece. An assertion can fail the test if the release never occurs.

Open **Behaviors** and create or select a profile. Choose **Add node** or right-click the canvas. Drag between sockets to connect nodes. Use **Arrange** and **Fit** to see the complete graph. The [example profiles](https://github.com/gmhs-robotics/ozton/blob/main/examples/drivetrain-28002a/behaviors.json) show how to connect conditions, stability checks, actions and counters. For a first test, choose one measurable outcome and a deadline shorter than the run. A simulated release and a successful capture are separate outcomes.

Choose the route and **Assign to route**. If several profiles apply, check their update order and **Save Project**. The profiles share the simulation clock.

## Run a batch in Hub

1. Open a simulation in **Field**, refresh the routines and select the route. Stay in setup and choose a mode other than **Disabled**.
2. Open **Behavior tests**. If the section is missing, verify that a valid profile is assigned to this route.
3. Select **Test physics** and set a small seed count. Start with zero position and heading variation. Then add a measured amount of start variation in millimetres and degrees.
4. Select **Run tests**. Inspect the pass rate and each seed’s releases, contacts and captures. Use **Open replay** for the first failure.

Compare changes using the same seeds, physics settings, duration and starting distribution. Keep one failure as a regression case.

## Connect an MCP client

In **Settings → Agent & MCP**, check **Local MCP server** and its loopback address. Configure a Streamable HTTP client for the displayed endpoint, normally `http://127.0.0.1:8721/mcp`. Approve the connection in Hub. For a separate headless process, run from the checkout root

```sh
cargo run --locked -p ozton-hub -- --mcp
```

**Standalone mode** requires explicit paths. **Read-only tools** allows inspection and blocks simulations. Start with `workspace_state` to check the selected project and recording. Use `inspect`, `channels` and `events` before requesting individual numeric samples with `series`.

## Submit a repeatable job

On a trusted project with simulation access, call `sim_routes` to build the host program and discover its route labels. For the unchanged drivetrain starter, use these arguments with `sim_job_submit`.

```json
{
  "kind": "batch",
  "route": "Drivetrain Test",
  "mode": "auton",
  "duration_s": 10,
  "seeds": [41, 42, 43],
  "jitter_mm": 10,
  "heading_jitter_deg": 2,
  "save_logs": "all"
}
```

Use the returned `job_id` with `sim_job_status` to view progress, failures and replays. `sim_job_cancel` stops scheduling and shuts down workers. An explicit `seeds` list replaces `count` and `seed`. Use `routes` instead of `route` to compare several compiled labels in one build. A supplied `start_pose` is `[x_m, y_m, heading_rad]`.

The shared runner accepts up to 512 runs across route, seed and parameter combinations. For longer sweeps, `save_logs` can be `failures` or `none`. A job finishing successfully only tells you that it ran. Use assertions and inspect the recordings to establish what the robot achieved.

## Submit the same test from a terminal

Keep Hub running with the starter open. From a second terminal in the Ozton checkout, use the desktop binary as a client. These commands use shell quoting for Bash.

```sh
./target/debug/ozton sim-routes
./target/debug/ozton sim-job-submit '{"route":"Drivetrain Test","seeds":[41,42,43],"duration_s":10,"jitter_mm":10,"heading_jitter_deg":2,"save_logs":"all"}'
./target/debug/ozton sim-job-status
```

Pass a job ID after `sim-job-status` for details or after `sim-job-cancel` to stop it. Asynchronous CLI jobs need the desktop process to own the workers. If Hub is in standalone mode, pass the project directory to `sim-routes` and add a `directory` field to the submission.

For synchronous scripts without Hub running, use `sim-run` or `sim-batch` with an explicit `"directory"` field. Both execute through the same simulation runner and wait for completion: `sim-run` saves a replay log and mounts the project `sd/` directory (serialized with the workspace writer lock), while `sim-batch` and asynchronous `sim-job-*` workers keep isolated storage.

```sh
./target/debug/ozton sim-run '{"directory":"examples/drivetrain-28002a","duration_s":10,"seed":42}'
./target/debug/ozton sim-batch '{"directory":"examples/drivetrain-28002a","count":4,"duration_s":10,"jitter_mm":10,"heading_jitter_deg":2}'
```
