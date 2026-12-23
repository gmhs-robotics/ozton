---
title: "Ozton design specification"
description: "Brand, theme, component, and interaction requirements for Ozton Hub, iOS, and the documentation."
section: "Testing and tuning"
---

This specification consolidates the v2.1 design for Ozton Hub, the iOS companion, and the documentation. Layout measurements and workflow requirements are design targets. Consult the current client when planning implementation or verifying support for a capability.

## Identity

![Ozton mark](/assets/mark.svg)

| Asset | Repository path | Use |
| --- | --- | --- |
| Mark | `design/mark.svg` | Compact identity and favicon |
| Dark-surface lockup | `design/lockup.svg` | Mark and wordmark on carbon |
| Light-surface lockup | `design/lockup-light.svg` | Mark and wordmark on light or gold |
| App icon | `ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png` | Desktop Hub and iOS |

Use **Ozton** and **Ozton Hub** in prose. Preserve lowercase lettering in the artwork and literal crate, binary, and API names. Use one mark across the product family and set product names as live text beside it. Keep team and school attribution in a byline on team materials, such as “Garces Memorial · 28002A.”

Preserve the vector proportions, cut geometry, and outlined lettering. Leave clear space equal to one quarter of the symbol height around the artwork. Use the mark at 16 px or wider and the lockup at 128 px or wider. Use Override Gold on carbon and `#121317` on light or gold. Use one contrasting ink for monochrome reproduction and test the smallest physical cut before producing decals. For the app icon, center the mark at 64% of the width of a solid `#121317` square and let the platform apply its mask.

Give the field, editor, or recording the largest uninterrupted area. Reserve one accent for the active task, such as the selected trajectory, and keep surrounding commands neutral. Keep brand gold fixed in identity artwork and use a monochrome header mark when a game accent is active. Use original assets and reserve grids, shapes, and motion for information the operator needs.

On the documentation landing page, use the lockup once. Lead task pages with the command or outcome. Keep branding out of machine-readable CLI output, generated Rust, and logs. Preserve CLI exit codes.

## Color and typography

Resolve each role through the active mode. Resolve action, focus, and selection through the selected accent. Default a new desktop installation to dark mode and Override. Respect saved preferences and native appearance settings. Use the existing desktop `Palette` and theme helpers at runtime and share the same semantic roles through the SwiftUI environment. Keep theme values centralized within each client.

| Token | Role | Dark | Light |
| --- | --- | --- | --- |
| `deep` | Canvas and viewport | `#0C0D10` | `#D3D8E0` |
| `bg` | Window shell | `#121317` | `#E5E8ED` |
| `panel` | Group or inspector | `#1B1D22` | `#FBFCFD` |
| `raised` | Popup or raised surface | `#22242A` | `#EDF0F4` |
| `border` | Separator | `#3A3C43` | `#BDC4CE` |
| `text` | Label and readable content | `#ECECEE` | `#12151A` |
| `dim` | Secondary text after contrast verification | `#8B8D95` | `#515864` |
| `dimmer` | Decoration | `#62646B` | `#727A87` |
| `muted` | Disabled label | `#B7BAC4` | `#515864` |
| `outline` | Control outline | `#848894` | `#6E737E` |
| `onAction` | Label on an accent fill | `#121317` | `#FFFFFF` |
| `danger` | Error indicator or destructive action | `#FF969A` | `#A81924` |
| `dangerPressed` | Pressed destructive label | `#FFCBCF` | `#791020` |
| `onDanger` | Label on a danger fill | `#1B1D22` | `#FBFCFD` |
| `yellow` | Yellow palette color | `#EBC328` | `#796103` |
| `red` | Red palette color | `#E0414A` | `#C8111C` |
| `blue` | Blue palette color | `#4D7BF0` | `#0D50FB` |
| `green` | Green palette color | `#4FBF62` | `#1E732C` |

| Accent | Dark | Light |
| --- | --- | --- |
| Override | `#F5C518` | `#7C6100` |
| Cyan | `#53CCE9` | `#076C85` |
| PushBack | `#F39A3B` | `#9D5100` |
| HighStakes | `#BFF03C` | `#506E01` |

Keep alliance colors independent of UI state. Give each status a label and shape, with an error description alongside its red indicator. Target 4.5:1 contrast for ordinary text and 3:1 for controls and focus indicators against adjacent surfaces.

Use platform sans for reading surfaces and Override Pixel for short desktop display labels where available. Preserve existing font preferences. Desktop size and line-height targets are 22/28 for titles, 15/22 for body, 13/18 for metadata, and 18/24 for key values. On iOS use semantic Dynamic Type styles, including Title 2, Body, and Footnote. Use monospaced digits for live values, reserve digit width, right-align numbers, and show units. Display missing readings as an em dash with the accessible label “Unavailable.”

## Components

Use logical pixels on desktop and points on iOS. Let controls and rows grow with their content. Each inset has one owner, including full-width lists that supply their own row padding. Align headings, labels, and values along consistent edges.

| Space | Use |
| --- | --- |
| 4 | Label to hint |
| 8 | Related controls |
| 12 | Rows of fields |
| 16 | Group inset and iOS safe-area margin |
| 24 | Sections |
| 32 | Major regions |
| 48 | Empty-state padding where space permits |

| Measurement | Desktop | iOS |
| --- | --- | --- |
| Panel radius | 0 | 16 for groups |
| Button minimum | 72 × 32 | 50 high for prominent actions, using available width |
| Button horizontal inset / gap | 12 / 8 | 16 / 8 |
| Button icon / radius | 16 / 6 | 20 / 12 |
| Button type | 14/20 semibold | Headline |
| Toolbar icon target | 32 × 32 | At least 44 × 44 |
| Row / field minimum height | 36 / 32 | 52 / 44 |
| Control outline | 1 | 1 |
| Focus ring width / gap | 2 / 2 | 2 / 2 |

Use native iOS list margins when they provide more space. Use a single verb and an object where needed. Center a button's icon and label as one unit. Give each task one primary action and keep destructive actions out of the default Return binding. Use native iOS symbols and bundled desktop vectors with consistent stroke weight and meaning.

| Variant | Appearance and behavior |
| --- | --- |
| Primary | Action fill with an `onAction` label |
| Secondary | Raised fill with a 1-unit outline and readable label |
| Quiet | Clear fill with a readable label |
| Danger | Danger label and outline on clear. In a destructive confirmation, use danger fill with an `onDanger` label. |
| Icon | Quiet styling, an accessible name, and on desktop a tooltip with the actual shortcut |

Apply states in this order of precedence: disabled, busy, pressed, hover, rest. On desktop, use sRGB channel interpolation to blend 8% of the label color into the fill for hover and 14% for press. For primary buttons blend `#121317` into the action fill in both modes. Use `dangerPressed` for pressed destructive labels. Touch controls work independently of hover. Keep the focus-visible action ring independent of selection.

For disabled controls, use a panel fill, muted label, dashed outline, and an adjacent reason. Block activation. For busy controls, retain width and keyboard focus, show progress, block repeated requests, and announce completion once. Keep the original label when changing it would resize the row.

### Fields, lists, and feedback

- **Fields** place labels above inputs with a gap of 4, a side inset of 12, and a 1-unit outline. Keep units visible and separate from the editable value. Allow partial numeric edits and validate on commit. Retain invalid text and explain the valid range inline. Enter commits, Escape restores the previous value, and iOS numeric keypads offer Done. Use switches for immediate binary settings and segments for two to four short options. Use a menu when labels exceed the available space.
- **Lists** use a 16-unit inset and, on iOS, 12 between icon and text. Let two-line rows grow. Use a 3 px leading rail with a raised surface or a tab underline for desktop selection. Use a checkmark or native tab on iOS. Distinguish selection, focus, and hover. Reserve chevrons for navigation. Keep sortable table headers visible, right-align numbers, and expose sort direction. Give charts units, a time range, a legend, and a text readout at the cursor.
- **Feedback** preserves content during refresh. Use determinate progress for real totals and a spinner when duration is unknown. Put validation beside the field, persistent connection loss in a banner, and noncritical completion in the status line. Use a desktop dialog at most 440 px wide with a 24 px inset and 8 px action gap. Restore focus to its opener. Use native sheets for short iOS tasks. Keep Cancel available until the operation commits.
- **Motion** uses 100 ms for local feedback and 160 ms for custom panel transitions without delaying input. Snap live values directly to data and disable cosmetic motion under reduced motion.

## Desktop Hub

Use the system window frame, egui theme helpers, and the shared Macroquad field renderer. At 1280 × 720, the default layout has a 48 px command bar and a 240 px navigator, a 752 px center including separators, and a 288 px inspector. Keep connected editors flush with 1 px dividers and put padding inside groups. The center owns a 44 px session tab strip and 56 px transport. Use a 2 px active tab underline.

| Client width | Default pane behavior |
| --- | --- |
| At least 1010 px | Show navigator, field, and inspector |
| 769–1009 px | Collapse navigation into a toolbar menu |
| 480–768 px | Also move the inspector to a dismissible overlay |
| Below 480 px | Allow the field to use the available width |

When resizing, preserve 480 px of field space plus 1 px per visible divider where possible. Clamp navigator widths to 200–320 px and inspector widths to 256–400 px. Give dividers an 8 px hit band and restore default widths on double-click. Remember manual widths per workspace independently of automatic collapse. At low heights collapse log detail ahead of transport. Put overflow commands and their shortcuts in a labeled menu and keep the active upload destination visible.

Offer New project, Open project, Open recording, and recent items at launch. Restore the last workspace when reopening a project. Pair robot geometry with editable properties and the path planner with a top view and selected waypoint inspector. Keep Build, Upload, and Replay distinct. Build stages an artifact, Upload transfers it to the selected slot, and Replay opens a viewer session. Name the artifact and slot before upload and explain blocked actions inline, for example “Stop Live USB capture to upload.” Preserve the current upload behavior.

Keep selection, playhead, and camera through pane changes. Restore a maximized editor to its prior layout and expose Reset layout in View. Preserve F1 for Quick Actions and Ctrl+Shift+B for Build. Read other shortcuts from the command map. Tab traverses controls, arrows move within lists, Space toggles playback when the timeline has focus, and Escape dismisses the top layer. Preserve text editing shortcuts. Scope wheel zoom to the viewport and offer Fit field, Zoom, and Reset view with a visible or menu alternative to each gesture. Use the Linux file portal where available. Scale once and snap fine strokes to physical pixels.

### Viewer data and ownership

Expose a single Viewer destination with Field, Events, Diagnostics, and an inspector. Open recording and legacy Replay commands enter this viewer. **+ Source** offers USB, Camera, Replay, and Simulation, followed by a device, stream, recording, or simulation picker.

Normalize time, coordinates, units, pose, paths, entities, events, and validity into one typed, time-indexed scene model before rendering. Keep source timestamps and provenance separately and leave missing channels unavailable. Use one renderer per scene schema. Identical normalized frames and view settings must produce identical geometry, layers, inspector readings, charts, and event rows. Source-specific capabilities belong in controls or setup, such as an auxiliary raw camera preview. Label traveled and planned paths with a solid and dashed legend.

| Identity | Owns |
| --- | --- |
| `sessionId` | Source adapter, clock, bounded history, capture destination, diagnostics, and run state |
| `viewId` | A session reference, viewport, selection, and overlays |
| `groupId` | An ordered set of tabs and its selected view |
| `windowId` | A resizable tree of tab groups and its focused group |

Use stable IDs independent of kind, path, and device label. Support multiple sessions per source type with independent clocks, captures, and run state. For an exclusive device already in use, offer New view of session or Select another device and preserve the current connection. The inspector and shortcuts follow the focused view and show its target name. Deployment commands keep a separately selected hardware target.

| Action | Result |
| --- | --- |
| Open | Create an independent session in a new tab in the focused group, including when reopening the same file. |
| New view of session | Share source, clock, and controls while keeping viewport, selection, and overlays independent. |
| Split right or below | Move the chosen tab to an adjacent group. For a lone tab, offer a second view or source picker. |
| Move tab | Support reorder, move between groups, detach, and reattach through dragging and equivalent tab menu and Quick Actions commands. |
| Detach or reattach | Move the existing view across windows and preserve its viewport, playhead, and connection. |

Use native window management and per-window scaling. Persist the group tree and restore windows to available displays. Require an explicit action before starting hardware or resuming physical writes after restore.

Keep transport size consistent. Display source identity, instance name, state, and elapsed time. Use capability flags for connect, record, pause, seek, step, speed, and reset. Distinguish a frozen display from paused acquisition. Synchronize compatible timebases only on explicit request. Give duplicate titles stable suffixes and expose full device or path details in tooltips and accessible names.

Keep hidden sessions running according to their explicit state while skipping hidden drawing. Bound per-session queues, isolate simulation workers, and keep recording independent of display frame drops. Allow source failures to retry in their own tab. When one of several views closes, retain the session. Closing the last view of an active session offers Keep running in navigator, Stop and close, or Cancel. Finalize recordings before release and resolve affected sessions together when closing a window or the application.

## iOS companion

Start on Tools. Tools, Hub, and Settings each retain their own navigation stack. List local tools first and supported remote tools below with a Connect action when offline. For a gated tool, open the connection flow and return to the requested tool after connection. Hub owns discovery, supported manual connection, active host, and Disconnect. Settings owns appearance, units, permissions help, and diagnostics. Global Hub status opens the same connection controls from every root.

### Field scan

Open the scanner from Tools in one tap. Push the live camera screen, hide the tab bar, and retain Back and Hub status. Request camera permission on entry and keep the scan available offline. Use native navigation gestures, safe areas, sheets, and at least 44 pt touch targets. Keep the primary action above the home indicator. In landscape, move the summary beside the preview when space permits. At accessibility text sizes, stack values and allow the summary to scroll. Announce meaningful state changes once.

| State | Screen and action |
| --- | --- |
| Permission denied | Explain why camera access is needed and offer Open Settings or Back. |
| Searching | Show live preview and one actionable hint, such as “Aim at two adjacent walls” when supported by detector data. |
| Partial | Show observed edges, measured counts when available, and a specific recovery cue. |
| Valid, offline | Show the local orientation and offer Connect to Hub in a sheet. Require a separate Send pose action after pairing. |
| Valid, connected | Enable Send pose when the pose is fresh and the operation is idle. Recheck all four conditions and the destination at dispatch. Confirm success after acknowledgment. |
| Lost or disconnected | Stop sending, mark the last reading stale, retain local capture if authorized, and offer retry or Reconnect. Discard stale pending samples. |

Share one app-wide connection model. Track host connection, robot link, camera authorization, tracking, and send state independently. Keep the authorized live preview and local estimate through a Hub disconnect. Suspend capture in the background, invalidate stale poses, and recheck permission on return.

Draw the full field outline only for a valid pose. Use a dark halo beneath bright strokes. Distinguish observed strips and inferred edges with solid and dashed lines and a legend. Derive overlays from the same crop, rotation, and mirroring as the preview. Show the source frame, orientation convention, and units in details. Keep acquisition independent of view refresh and retain the latest frame under load. Target 30 decoded frames per second on the intended phone and report measured decode rate, preview rate, stale frames, and capture-to-overlay latency.

## Acceptance checks

- Check both modes and every available accent. Exercise keyboard focus, screen reader labels, enlarged text, reduced motion, long names, values crossing digit boundaries, and the relevant empty, working, success, denied, stale, disconnected, and failure states.
- Exercise Linux at 1280 × 720, 1440 × 900, 1920 × 1080, and widths of 768 and 1010 px. Check 100%, 125%, and 200% scale where available, including input, clipboard, and dialogs on Wayland and X11. Exercise keyboard-only project open, pane resize, replay seek, and failed build.
- Feed the same fixture through all four viewer adapters and compare rendered content excluding source controls. Run two instances per kind, using virtual devices where appropriate. Scrub one replay, reset one simulation, and disconnect one camera while checking the other clocks and data. Split, detach, reattach, and close a shared USB view during recording. Verify continuous capture, one device handle, preserved viewport, correct shortcut target, and worker shutdown.
- Exercise iPhone at 320, 390, and 430 pt widths, in landscape, at the largest Dynamic Type size, and with VoiceOver. Check offline launch, denied camera, valid local pose, connection, send, dropout, retry, and return from background.
- Use fixtures or mocks for external actions during visual tests. Report the sizes tested, before and after captures, changed values, and unverified hardware or operating systems. Compare rendering frame times on the same device and input. Use device measurements for live performance claims.

## Design references

- [Fluent design tokens](https://fluent2.microsoft.design/design-tokens)
- [Xcode project window](https://developer.apple.com/documentation/xcode/configuring-the-xcode-project-window)
- [Blender areas](https://docs.blender.org/manual/en/latest/interface/window_system/areas.html)
- [GNOME keyboard guidance](https://developer.gnome.org/hig/reference/keyboard)
- [Apple typography](https://developer.apple.com/design/human-interface-guidelines/typography)
- [Apple touch target guidance](https://developer.apple.com/videos/play/wwdc2024/10085/?time=845)
