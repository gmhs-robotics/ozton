# Calibrated GPS-only moving sequence fixture

`gps-sequence-v1.json` and `gps-seq-01.jpg` through `gps-seq-06.jpg` describe a six-frame moving camera sequence around the stock VEX GPS field (`ozton-vex-gps`, revision 1) with no field AprilTags. The camera intrinsics are intentionally off-center (`1280 × 720`, `fx = 860`, `fy = 875`, `cx = 646`, `cy = 341`).

- **Frames 1 & 2:** corners of strips 1+2 and 2+3 (localized GPS-only poses).
- **Frame 3:** single wall only (strip 3 alone) — outlines strip 3 and expects **No fix** (rejects planar single-wall ambiguity).
- **Frame 4:** floor only (no walls in view) — expects no outlines and **No fix**.
- **Frame 5:** corner of strips 3+4 — clean reacquisition after loss of fix.
- **Frame 6:** corner of strips 4+1 plus a separate foreground robot `tag36h11` #200 — outlines both GPS strips and robot tag 200 while solving field pose from GPS strips 4 and 1 alone.

These synthetic intrinsics apply to this fixture only. Live handheld capture uses the per-frame intrinsics supplied by iOS.
