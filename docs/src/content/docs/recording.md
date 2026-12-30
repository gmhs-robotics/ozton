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

If detailed recording overwhelms the Controller link, enable a USB preview during application initialization.

```rust
ozton::diagnostics::serial::set_usb_preview(Some(std::time::Duration::from_millis(100)));
```

With SD recording active, this sends priority records and up to ten robot poses per second over USB. SD still receives all selected channels. Pass `None` for full USB output. The preview has no effect on host recordings or when the card fails to open. Check `SD_QUEUE` and `TELEMETRY_GAP` for recording loss.

## Capture a source

- **USB** — connect the Brain or a paired V5 Controller. Choose **Field → Add source → USB robot**. Hub connects when one V5 device is available. If several are available, select one and choose **Connect**. Once logging-enabled firmware is running, look for samples. USB works without an SD card.
- **SD card** — logging firmware opens a numbered `.log` on a writable card. Copy the completed file to the computer. Preserve the original if Hub reports damage.
- **Simulation** — run a [practice session](/docs/simulator/). The recording can include simulated body motion and firmware estimates from the same run.
- **Phone** — [pair and share poses](/docs/ios/), then choose **iPhone…** and pick a phone. Preview starts immediately. Choose **Record iPhone** to save a standalone capture.

Use **Disconnect & review** for a USB log or **Stop & review** for a standalone iPhone or simulation capture. Let saving finish before closing the project. To review a file later, use **Open recording…** and select the relevant session when offered.

## Run field control from the PC

Connect a paired **V5 Controller** as a USB source. Find **Field control** under **Sources** in the **Control & Pose** sidebar, including when the phone is selected. If the sidebar is hidden, use the controls above the live view. Check the port label when several robots are connected. Direct Brain USB provides telemetry and mode readback. A running simulation has the same controls and uses simulation time.

- **Start match** uses the game's competition sequence. Open **Timing** to change Ready, Auton, Break and Driver in seconds. Zero skips a phase. **Reset match** restores the preset.
- For a single period, choose **∞** (zero seconds), **15 s** or **Custom** under **Manual**, then click **Auton** or **Driver**. Timed periods finish in Disabled. Unlimited periods continue until you switch modes. Manual selections replace any running sequence. **Disabled** requests a stop without ending the recording.
- Connecting alone sends no field commands. You can select any mode before the robot program starts. The Controller acknowledgement and the Brain's last reported mode are separate. A dash means Hub has no current robot report.

### Supervised autonomous run

1. With the project open, choose **Field → Add source → New live session**. Add **USB robot**, then **+ iPhone** and pick the phone sharing poses. The views open side by side. Either source can be added first.
2. In **Field control**, choose **Disabled** and verify the Controller shows Pause. Start your program on the Brain and select the route.
3. Check both readings in **Sources**. **Connected** means the USB link is open. **Tag locked** means the phone has a fresh robot observation. Choose **Record session** once for both inputs.
4. For an untimed run, choose **∞** and **Auton**. When finished, choose **Disabled**, verify the robot has stopped, then choose **Stop recording**. Use **Review last recording** when ready to leave the live view.

The PC sends timed transitions over USB. A disconnected cable or a stopped PC can prevent the next command, including Disabled. Keep the field clear and the physical stop accessible. Verify the mode on the hardware if Hub reports a failed command.

## Record several inputs together

Add the sources to one live session. Hub keeps a USB log from connection. The iPhone preview starts without writing a log. **Record session** starts capture for the included preview phones and follows the USB log, including earlier USB samples. **Stop recording** closes the session file and the phone captures it started. The USB connection and any separately started captures stay open.

Open **Session options** to change which inputs to include or adjust clock alignment. The recording uses the alignment in effect at the start. Independent clocks stay independent until you align matching events in **Source options**. For existing recordings, use **Save session**.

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

Use the read-only MCP tool `output_history` with `source` set to `build+upload` for build and transfer messages, or `usb` for capture diagnostics. The default process is `hub`. Use `process: "mcp"` to read the headless journal. Filter by `contains`, `level` or `since_ms` (Unix milliseconds). Pass back `next_cursor` with the same filters until it is null, including when a page has no matches. Journals cover all projects on the host. Treat diagnostics as private even though common credential markers are redacted.

Use `runs` with `include_batches: true` to include saved simulation jobs. Pass `limit` and follow `next_offset` with `offset`. Check the actual recording with `inspect` before treating a filename hint as a source. Check the `BUILD` row for the project and SDK revisions, target and dirty flags. Missing or unknown revisions cannot identify an installed binary.
