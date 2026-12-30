---
title: "Design reference"
description: "Match the documentation and app interfaces when building an integration, a chart or a new control."
---

## Choose the right palette

The [website styles](https://github.com/gmhs-robotics/ozton/blob/main/docs/src/styles/global.css) define CSS properties for both themes. The [Hub palette](https://github.com/gmhs-robotics/ozton/blob/main/hub/ozton-hub/themes/ozton.toml) supplies the desktop and generated iPhone colors. Each surface has its own contrast values.

| Role | Site dark | Site light | Hub dark | Hub light |
| --- | --- | --- | --- | --- |
| Background | `#121317` | `#FBFCFD` | `#121317` | `#F3F5F8` |
| Panel | `#1B1D22` | `#F2F4F7` | `#1B1D22` | `#FFFFFF` |
| Main text | `#F6F6F7` | `#12151A` | `#ECECEE` | `#161920` |
| Accent | `#F5C518` | `#7C6100` | `#F5C518` | `#9A6700` |

For a website component, use the semantic CSS properties so a theme change updates text, borders and surfaces together.

```css
.reading {
  background: var(--bg-panel);
  color: var(--fg);
  border: 1px solid var(--border);
  border-radius: var(--radius);
  font: 0.9rem var(--font-mono);
  font-variant-numeric: tabular-nums;
}
```

## Make measurements easy to read

Use the site’s sans-serif stack for instructions and the monospace stack for code, ports and changing values. Put the unit next to the quantity or in the column heading. Keep precision stable as the value updates.

In a trace legend, name the source and quantity. **Estimated heading (°)** and **Camera heading (°)** tell the reader which two signals they are comparing. Use a distinct line style or marker as well as color. Leave a visible gap when the measurement is missing.

## Label actions by their effect

Use **Build** for a local operation and a destination such as **Upload to slot 3** for a transfer. Show the selected robot and build beside the action. For an unavailable control, explain the condition that would enable it.

Check keyboard focus, a narrow viewport, long route names and both themes. For palette changes, [regenerate the companion colors](/docs/contributing/) and inspect the result alongside the desktop.
