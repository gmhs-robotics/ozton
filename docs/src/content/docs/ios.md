---
title: "Ozton for iPhone"
description: "Use the camera to measure field position, share robot poses with Hub or follow a practice session remotely."
---

## Open the companion

On a Mac with Xcode, open the project from the checkout root.

```sh
open "ios/Ozton Hub.xcodeproj"
```

Select the **Ozton Hub** scheme and run on an iPhone simulator to explore the interface. For live capture, select a physical iPhone and configure your team’s signing in Xcode. Allow camera access when prompted. You can scan the field offline.

## Get a field fix

Open **Tools → Field scan** and frame the stock VEX GPS wall strips. Solid lines indicate measured portions of a strip. Dashed extensions come from the field map. A recognizable strip can appear before the view constrains a camera pose.

If you see **No fix**, bring more wall geometry into view, reduce glare and check that the camera has a calibrated format. Keep the strip edges visible. A brief overlay from a previous frame does not mean a new fix is available.

**Settings → Camera → Auto** prefers 1080p at 60 fps to reduce camera work. For small or distant markers, try 4K at 30 fps. Manual choices persist. The resolution and target frame rate stay fixed during each scan. The scanner shows the camera delivery rate and analysis rate separately.

## Pair with a desktop

1. Open the robot project in Hub. In **Devices → Tracking**, choose a reachable Wi-Fi, USB tether or Tailscale interface and select **Start listener**.
2. Select **Pair iPhone → QR code**. On the phone, open **Hub → Connect to Hub → Scan pairing QR**.
3. For manual pairing, copy the displayed URL, token and certificate fingerprint. Use the desktop address shown for the chosen interface. A loopback address refers to the phone itself.
4. Open **Hub → Watch sessions** to confirm the connection. **Simulation jobs** shows workers and completed seeds.

Keep the QR code private. Choose **Pair iPhone** again for each additional phone. Match the short ID next to **This phone** with its row in desktop **Devices**.

To add a desktop, tap the current connection in the Hub tab and scan the other desktop’s code. Tap a row in **Saved Hubs** to switch. Ozton keeps the other Hubs connected while the app is open. Only the selected Hub receives poses. Switching stops sharing, so start it again when ready. Repeated scans and manual pose sends use the same source.

- On iPhone, **Disconnect** keeps the pairing. **Forget Hub** removes just that Hub from the phone.
- On desktop, **Stop listener** keeps all phones saved until you start the listener again at the same address. **Revoke** removes one phone. **Stop and forget** resets all access.
- If you previously shared one pairing token, use **Stop and forget** once and pair each phone separately to move all phones to individual credentials.

## Measure the robot

In **Robot → Tracking**, add a tag manually. Enter its ID, black edge length, centre and orientation. Save the project. Use **Tools → Print tags** on the phone, print at actual size, and measure the black square. Preserve the white margin. For a vertical mount keep the printed top upright.

The scanner supports `tag36h11` IDs 200–255. Valid project mounts take priority. For offline work, add or copy a local mount under **Tools → Robot & AprilTags**.

### Fixed camera

Place the phone on a tripod and tap **Scan & Lock GPS**. Hold the camera still while the app collects consistent fixes. After lock it switches to tag tracking and, when paired, begins sharing poses. Re-scan if the tripod moves. A slow slide without rotation can escape motion detection.

### Moving camera

Enable **Robot tag pose** in **Field scan**. Keep both wall strips and the tag visible. The app needs a GPS fix and a recognized mount in the same exposure. Choose **Send pose** for one fix or **Share live pose** for a stream.

## Record and review

In Hub choose the field and physics in a new Field session, then choose **Choose sources → Add source → iPhone…** and pick the phone sharing poses. Hub shows live data immediately. With a project open, Hub automatically records phone observations. For [a supervised run](/docs/recording/#supervised-autonomous-run), add the USB robot to the same session and check the recording indicator. The phone sends timestamped observations without camera frames. Expect gaps if detection or connectivity drops.

Adding the same phone again selects its source in the current session. You can also use it in a separate session. If you revoke a phone or pause the listener, affected sessions save the last accepted observations. Recording resumes automatically in the same file when a source is available, unless you stopped recording manually.

For remote viewing, **iPhone 60 FPS mode** is on by default for HTTPS pairings. The phone caches the display mesh and uses Metal to draw pose updates at up to 60 Hz. This display rate is independent of camera measurement frequency. Turn the mode off under **Devices → Tracking** to keep meshes on the desktop and stream JPEG images instead. The phone also switches to JPEG if a mesh is too large. Robot inspection and surface picking use separate requests in either mode.

Under **Devices → Tracking**, replay controls and job cancellation require **iPhone playback and jobs**. Enable it only if every paired phone should have those controls.
