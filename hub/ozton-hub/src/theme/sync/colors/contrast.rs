use gpui::{Hsla, Rgba};
use gpui_component::Colorize as _;

use super::Palette;

pub(super) const WCAG_NORMAL_TEXT: f64 = 4.5;
const WCAG_UI_COMPONENT: f64 = 3.0;

pub(super) fn hsla(color: Rgba) -> Hsla {
    color.into()
}

/// Mixes `a` toward `b` by `t` (`0.0` = `a`, `1.0` = `b`) in Oklab space.
pub(super) fn mix_oklab(a: Hsla, b: Hsla, t: f32) -> Hsla {
    a.mix_oklab(b, 1.0 - t.clamp(0.0, 1.0))
}

fn relative_luminance(color: Hsla) -> f64 {
    let rgb = color.to_rgb();
    let channel = |c: f32| {
        let c = f64::from(c.clamp(0.0, 1.0));
        if c <= 0.04045 {
            c / 12.92
        } else {
            ((c + 0.055) / 1.055).powf(2.4)
        }
    };
    0.2126 * channel(rgb.r) + 0.7152 * channel(rgb.g) + 0.0722 * channel(rgb.b)
}

fn contrast_ratio(a: Hsla, b: Hsla) -> f64 {
    let la = relative_luminance(a);
    let lb = relative_luminance(b);
    let (hi, lo) = if la >= lb { (la, lb) } else { (lb, la) };
    (hi + 0.05) / (lo + 0.05)
}

fn min_contrast(fg: Hsla, surfaces: &[Hsla]) -> f64 {
    surfaces
        .iter()
        .map(|&bg| contrast_ratio(fg, bg))
        .fold(f64::INFINITY, f64::min)
}

fn best_candidate(candidates: &[Hsla], surfaces: &[Hsla]) -> Hsla {
    let mut best = candidates[0];
    let mut best_ratio = min_contrast(best, surfaces);
    for &candidate in &candidates[1..] {
        let ratio = min_contrast(candidate, surfaces);
        if ratio > best_ratio {
            best = candidate;
            best_ratio = ratio;
        }
    }
    best
}

pub(super) fn ensure_contrast(
    preferred: Hsla,
    surfaces: &[Hsla],
    fallbacks: &[Hsla],
    min_ratio: f64,
) -> Hsla {
    if min_contrast(preferred, surfaces) >= min_ratio {
        return preferred;
    }
    let white = Hsla::white();
    let black = Hsla::black();
    for &candidate in fallbacks {
        if min_contrast(candidate, surfaces) >= min_ratio {
            return candidate;
        }
    }
    let mut all = Vec::with_capacity(fallbacks.len() + 3);
    all.push(preferred);
    all.extend_from_slice(fallbacks);
    all.push(white);
    all.push(black);
    best_candidate(&all, surfaces)
}

/// Shifts a filled surface color subtly away from its foreground polarity so
/// hover/active states stay visually distinct without hurting text contrast.
pub(super) fn shift_preserving_contrast(bg: Hsla, fg: Hsla, amount: f32) -> Hsla {
    let target = if relative_luminance(fg) < relative_luminance(bg) {
        Hsla::white()
    } else {
        Hsla::black()
    };
    mix_oklab(bg, target, amount)
}

/// Picks a single switch thumb color that contrasts clearly against both the
/// checked (`primary`) and unchecked (`switch`) tracks.
fn switch_thumb_for(primary: Hsla, switch_track: Hsla, palette: Palette) -> Hsla {
    let on_action = hsla(palette.on_action);
    let panel = hsla(palette.panel);
    let text = hsla(palette.text);
    let bg = hsla(palette.bg);
    best_candidate(
        &[on_action, panel, text, bg, Hsla::white(), Hsla::black()],
        &[primary, switch_track],
    )
}

/// Nudges the unchecked switch track toward `outline` when `border` lacks
/// contrast against the app surfaces or fails to separate cleanly from the thumb.
pub(super) fn switch_track_for(primary: Hsla, palette: Palette) -> (Hsla, Hsla) {
    let bg = hsla(palette.bg);
    let panel = hsla(palette.panel);
    let outline = hsla(palette.outline);
    let border = hsla(palette.border);
    let candidates = [border, mix_oklab(border, outline, 0.5), outline];
    let mut chosen_track = outline;
    let mut chosen_thumb = switch_thumb_for(primary, outline, palette);
    let mut best_score = f64::NEG_INFINITY;
    for track in candidates {
        let thumb = switch_thumb_for(primary, track, palette);
        let track_vis = min_contrast(track, &[bg, panel]);
        let thumb_vis = min_contrast(thumb, &[primary, track]);
        let score = track_vis.min(thumb_vis);
        if track_vis >= WCAG_UI_COMPONENT && thumb_vis >= WCAG_UI_COMPONENT {
            return (track, thumb);
        }
        if score > best_score {
            best_score = score;
            chosen_track = track;
            chosen_thumb = thumb;
        }
    }
    (chosen_track, chosen_thumb)
}
