# Design system (v2.1)

The **Ozton Design Contract v2.1** lives in `design/` at the root of the repository and keeps Ozton Hub (desktop), Ozton Hub (iOS), and this documentation visually consistent.

| Asset | File | Purpose |
| --- | --- | --- |
| Brand mark | `design/mark.svg` | 64×64 Override Gold icon (also used as the docs favicon). |
| Lockup (dark) | `design/lockup.svg` | 292×64 mark + `#ECECEE` wordmark for dark surfaces. |
| Lockup (light) | `design/lockup-light.svg` | 292×64 mark + `#12151A` wordmark for light surfaces. |
| Design tokens | `design/tokens.json` | Machine-readable colors, spacing, radii, desktop & iOS layout metrics, and control rules. |
| Interactive spec | `design/ozton-design-v2.1.html` | Full visual reference with downloadable vector masters and token inspector. |

## Vector masters

<div style="display:flex;align-items:center;gap:2rem;flex-wrap:wrap;margin:1rem 0 1.5rem;">
  <img src="assets/mark.svg" alt="Ozton mark" width="64" height="64">
  <img class="ozton-lockup-dark" src="assets/lockup.svg" alt="Ozton lockup (dark)" width="260">
  <img class="ozton-lockup-light" src="assets/lockup-light.svg" alt="Ozton lockup (light)" width="260">
</div>

## Core palette (`tokens.json`)

### Dark surfaces

<div class="ozton-swatches">
  <div class="ozton-swatch"><div class="ozton-swatch-chip" style="background:#0C0D10"></div><div class="ozton-swatch-meta"><strong>deep</strong> (canvas)<br><code>#0C0D10</code></div></div>
  <div class="ozton-swatch"><div class="ozton-swatch-chip" style="background:#121317"></div><div class="ozton-swatch-meta"><strong>bg</strong> (window)<br><code>#121317</code></div></div>
  <div class="ozton-swatch"><div class="ozton-swatch-chip" style="background:#1B1D22"></div><div class="ozton-swatch-meta"><strong>panel</strong> (group)<br><code>#1B1D22</code></div></div>
  <div class="ozton-swatch"><div class="ozton-swatch-chip" style="background:#22242A"></div><div class="ozton-swatch-meta"><strong>raised</strong> (popup)<br><code>#22242A</code></div></div>
  <div class="ozton-swatch"><div class="ozton-swatch-chip" style="background:#3A3C43"></div><div class="ozton-swatch-meta"><strong>border</strong><br><code>#3A3C43</code></div></div>
  <div class="ozton-swatch"><div class="ozton-swatch-chip" style="background:#ECECEE"></div><div class="ozton-swatch-meta"><strong>text</strong><br><code>#ECECEE</code></div></div>
</div>

### Accents (season themes)

<div class="ozton-swatches">
  <div class="ozton-swatch"><div class="ozton-swatch-chip" style="background:#F5C518"></div><div class="ozton-swatch-meta"><strong>Override</strong> (brand)<br><code>#F5C518</code> / <code>#7C6100</code></div></div>
  <div class="ozton-swatch"><div class="ozton-swatch-chip" style="background:#53CCE9"></div><div class="ozton-swatch-meta"><strong>Cyan</strong><br><code>#53CCE9</code> / <code>#076C85</code></div></div>
  <div class="ozton-swatch"><div class="ozton-swatch-chip" style="background:#F39A3B"></div><div class="ozton-swatch-meta"><strong>PushBack</strong><br><code>#F39A3B</code> / <code>#9D5100</code></div></div>
  <div class="ozton-swatch"><div class="ozton-swatch-chip" style="background:#BFF03C"></div><div class="ozton-swatch-meta"><strong>HighStakes</strong><br><code>#BFF03C</code> / <code>#506E01</code></div></div>
</div>

*(Values shown are `dark` / `light` pairs from `design/tokens.json`.)*

## Layout & control metrics

| Token | Desktop (`logical px`) | iOS (`pt`) |
| --- | --- | --- |
| Primary spacing scale | `4, 8, 12, 16, 24, 32, 48` | `4, 8, 12, 16, 24, 32, 48` |
| Panel / group radius | `0` | `16` |
| Control radius | `6` | `12` |
| Button height | `32` (icon `16`) | `50` (icon `20`) |
| Field height | `32` | `44` (min target `44`) |
| Focus ring | `2` width, `2` offset | `2` width, `2` offset |
| Motion feedback / panel | `100 ms` / `160 ms` | `100 ms` / `160 ms` |

Every interactive control defines six states (`rest`, `hover`, `press`, `focus`, `busy`, `disabled`), and explicit **Send pose** transmission requires `["connected", "valid", "fresh", "idle"]`.

## Session & view ownership

In Ozton Hub, **one renderer** handles every source schema (`USB`, `Camera`, `Replay`, `Simulation`), supporting multiple tabbed, split, or detached instances:

- **Session owns**: `source`, `clock`, `buffer`, `capture`, `runState`.
- **View owns**: `viewport`, `selection`, `overlays`.

Device icons in the desktop Robot workspace are vector-painted with `egui` in `hub/ozton-hub/src/desktop_description/icons.rs`.
