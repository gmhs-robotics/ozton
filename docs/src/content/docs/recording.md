---
title: "Recording and replay"
description: "Capture a run, align the clocks and find the first moment at which the robot departed from the plan."
---

## Choose what to record

Firmware logging is off by default. A Hub starter exposes the following project feature in `Cargo.toml`. If the table already exists, edit its entries in place.

```toml
[features]
logging = ["ozton/logging"]
```

In **Firmware → Settings → Logging**, choose **Preset** for the project feature above. For a narrower capture, choose **Custom**, clear **Include project preset** and expand the channels and Cargo features. Select the channels you need. Build and check the staged artifact before [uploading](/docs/deploy/).

| Question | Useful SDK features |
| --- | --- |
| Where did the estimator put the robot? | `log-robot-pose`, `log-localization`, `log-tracking` |
| Why did a controller stop? | `log-motion`, `log-path`, `log-events` |
| Did a wheel stall or voltage sag? | `log-motors`, `log-hardware` |
| Was a sensor reading plausible? | `log-ranges`, `log-mcl` |
| What moved or ran slowly? | `log-joints`, `log-profile` |

`ozton/logging` includes the standard channels. `ozton/logging-all` adds the higher-volume particle stream. A channel also needs a producer. Enabling localization logs alone cannot create a pose on a robot without tracking.

Hub firmware builds and host simulations pass the application and Ozton revisions, working tree states, target and profile into the startup `BUILD` row. Compare it with the staged artifact before attributing a run to a change. A dirty tree can produce different binaries at the same revision. Unavailable revisions appear as `unknown`.

Brain SD logs use the first seven characters of the robot application commit and the card’s run number, for example `d49b821-25.log`. Filter Recordings by that prefix to find runs from the same revision. Builds without a known commit keep numeric filenames. The counter continues across builds.

If detailed recording overwhelms the Controller link, enable a USB preview during application initialization.

```rust
ozton::diagnostics::serial::set_usb_preview(Some(std::time::Duration::from_millis(100)));
```

With SD recording active, this sends priority records and up to ten robot poses per second over USB. SD still receives all selected channels. Pass `None` for full USB output. The preview has no effect on host recordings or when the card fails to open. Check `SD_QUEUE` and `TELEMETRY_GAP` for recording loss.

OZLOG v6 requires matching firmware, Hub and iPhone companion builds. Keep an
OZLOG v5 Hub if you need to open an existing v5 recording.

## Build a session

Start a session with **+** beside **Sessions**. Pick the field and physics, then select **Choose sources → Add source**. Use **Overview** for the combined view and a source tab to inspect its data.

- **USB** lets you select the Brain or a paired Controller port.
- **iPhone** accepts a [paired phone sharing poses](/docs/ios/). Add several phones and one USB robot in either order.
- **Simulation** has its own robot and clock. Set up the simulation before launch.
- **Recording** opens an immutable file in its own session. Use **Open recordings…** or drag several Brain SD logs into Hub to open them together in separate sessions.

Choose **Empty**, **Override Skills** or **Override Match** for the whole session. Choose **Estimate** on a populated field to use robot CAD and measured motion to estimate unobserved objects and lifts. Physics estimation starts off. Field and physics settings lock during live capture and simulation. Estimates are for visualization only. A recorded field track takes precedence even when some samples are missing.

**Start pose missing** means Hub is receiving robot poses over USB, but the firmware has not registered its starting position. The recording keeps those samples. The live field needs a fresh, trusted position. **Waiting for controller radio reply** means Hub is retrying the link.

## Run field control from the PC

Connect a paired **V5 Controller** as a USB source. Find **Field control** under **Sources** in the **Control & Pose** sidebar, including when the phone is selected. If the sidebar is hidden, use the controls above the live view. Check the port label when several robots are connected. Direct Brain USB provides telemetry and mode readback. A running simulation has the same controls and uses simulation time.

- **Start match** uses the game's competition sequence. Open **Timing** to change Ready, Auton, Break and Driver in seconds. Zero skips a phase. **Reset match** restores the preset.
- For a single period, choose **∞** (zero seconds), **15 s** or **Custom** under **Manual**, then click **Auton** or **Driver**. Timed periods finish in Disabled. Unlimited periods continue until you switch modes. Manual selections replace any running sequence. **Disabled** requests a stop without ending the recording.
- Connecting alone sends no field commands. You can select any mode before the robot program starts. The Controller acknowledgement and the Brain's last reported mode are separate. A dash means Hub has no current robot report.

### Supervised autonomous run

1. With the project open, choose **Field → Sessions → +**, select the field and physics, then choose **Choose sources**. Add **USB**, then **iPhone** and pick the phone sharing poses. Overview shows the combined session. Either source can be added first.
2. In **Field control**, choose **Disabled** and verify the Controller shows Pause. Start your program on the Brain and select the route.
3. Check both readings in **Sources**. **Connected** means the USB link is open. **Tag locked** means the phone has a fresh robot observation. Check that **Recording** appears above the scene.
4. For an untimed run, choose **∞** and **Auton**. When finished, choose **Disabled**, verify the robot has stopped, then choose **Recording → Pause and Save**. When the menu shows **Paused · Saved**, choose **Open Recording** to review the run.

The PC sends timed transitions over USB. A disconnected cable or a stopped PC can prevent the next command, including Disabled. Keep the field clear and the physical stop accessible. Verify the mode on the hardware if Hub reports a failed command.

## Record several inputs together

With a project open, Hub starts recording automatically when the first live source is ready. Additional sources join the same OZLOG file in the project’s **runs** directory as they connect. Each source retains its timestamps and stream identities. Simulation recording starts before launch. Without a project, Hub shows a live preview only. Opening a recording never starts a new capture.

Select a source row in **Sources** to make it primary and manage its controls. Expand **Timing and overlay** beneath another source to compare clocks or toggle its overlay.

Choose **Recording → Pause and Save** above the field. Live viewing continues. When the menu shows **Paused · Saved**, use **Open Recording**, **Show in Folder** or **Save Copy…**. **Resume Recording** appends to the same file with a gap. No samples from before recording or from the gap are saved. Closing the session finalizes the file.

Find past runs in the project’s **Recordings** tab. Search by source name, UTC start time or filename. The library protects recordings from deletion while their Field session is open, including during a pause.

## Investigate a missed turn

1. Press **Space** to pause. Scrub the timeline or select an event in **Events & Diagnostics**. Choose **Go live** to return to the current input after inspecting history.
2. In **Telemetry & Motion**, compare the turn command, measured heading and wheel travel. Find the first disagreement. Inspect the battery trace at that point.
3. Check the source, age and origin of the displayed pose. An estimated or predicted pose alone cannot establish that a mechanism made contact.
4. Open the two runs in Field and choose **Layout → Compare poses**. Select a recording, session and pose source for each side.

## Read the comparison

Select **One event** to align a common instant, **Two events** for matching instants in order to account for drift, or **Shared clock** when both streams declare the same clock instance.

Set **Maximum interpolation gap** to the largest interval you are willing to bridge and choose **Compare**. Start with the number of matched samples. The report separates exact matches from interpolated ones and lists samples outside the overlap, over the gap limit or across resets.

Check position in millimetres and heading in degrees. RMS summarizes the differences across matched samples. The 95th percentile shows how large most differences were. Use **Inspect maximum** to jump to the largest discrepancy and look for a reset, bad alignment or a real tracking error.

A missing interval means the measurements are unavailable. Avoid reading a paused overlay as proof the robot stopped. If USB and SD disagree, check gap markers, session boundaries and capture integrity before comparing motion. For repeatable differences, [calibrate from paired runs](/docs/calibration/).

## Inspect an interrupted upload

Use the read-only MCP tool `output_history` with `source` set to `build+upload` for build and transfer messages, or `usb` for capture diagnostics. The default process is `hub`. Use `source: "mcp"` to see tool calls and client IDs. Filter by `contains`, `level` or `since_ms` (Unix milliseconds). Pass back `next_cursor` with the same filters until it is null, including when a page has no matches. Journals cover all projects on the host. Treat diagnostics as private even though common credential markers are redacted.

Use `runs` with `include_batches: true` to include saved simulation jobs. Pass `limit` and follow `next_offset` with `offset`. Check the actual recording with `inspect` before treating a filename hint as a source. Check the `BUILD` row for the project and SDK revisions, target and dirty flags. Missing or unknown revisions cannot identify an installed binary.
