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

## Capture a source

- **USB** — connect the Brain or a paired V5 Controller. Choose **Field → Add source → USB robot**, select the device and choose **Connect**. Once logging-enabled firmware is running, look for samples. USB works without an SD card.
- **SD card** — logging firmware opens a numbered `.log` on a writable card. Copy the completed file to the computer. Preserve the original if Hub reports damage.
- **Simulation** — run a [practice session](/docs/simulator/). The recording can include simulated body motion and firmware estimates from the same run.
- **Phone** — [pair and share poses](/docs/ios/), then open **Phone camera** and start recording.

Use **Stop & review** for an active capture. Let saving finish before closing the project. To review a file later, use **Open recording…** and select the relevant session when offered.

## Run field control from the PC

Connect a paired **V5 Controller** as a USB source. The **FC** bar appears above live views in that session, including the phone view. Check the port label when several robots are connected. Direct Brain USB provides telemetry and mode readback. A running simulation has the same controls and uses simulation time.

- **Start match** uses the game's competition sequence. Open **Timing** to change Ready, Auton, Break and Driver in seconds. Zero skips a phase. **Reset match** restores the preset.
- For a single period, choose **∞** (zero seconds), **15 s** or type a duration under **Manual**, then click **Auton** or **Driver**. Timed periods finish in Disabled. Unlimited periods continue until you switch modes. Manual selections replace any running sequence. **Disabled** requests a stop without ending the recording.
- Connecting alone sends no field commands. You can select any mode before the robot program starts. The Controller acknowledgement and the Brain's last reported mode are separate. A dash means Hub has no current robot report.

For a supervised autonomous run, add the phone and start its capture. Choose **Disabled** on the Controller's FC bar and verify the Controller shows Pause. Start the program on the Brain and select the route. Check both live sources and choose **Record session**. Select **∞** and **Auton**. When the run ends, choose **Disabled**, verify the robot has stopped, then **Finish session recording**.

The PC sends timed transitions over USB. A disconnected cable or a stopped PC can prevent the next command, including Disabled. Keep the field clear and the physical stop accessible. Verify the mode on the hardware if Hub reports a failed command.

## Record several inputs together

With a project open, choose **Add source → New live session**. Attach the USB, phone, simulation or recorded sources you want. Check each source’s robot identity and **Include in recording** setting. If clocks are independent, align matching events in **Source options** first.

Select **Record session**. Hub uses the starting alignment for the included inputs. Choose **Finish session recording** to finalize the mixed OZLOG file. For a session made from existing recordings use **Save session recording**. Reopen the file and check that each source has data over the interval you intend to compare.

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
