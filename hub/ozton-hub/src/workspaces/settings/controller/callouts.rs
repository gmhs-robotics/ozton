//! Positions in the diagram frame. A leader joins the label to the
//! physical control, with a horizontal run before the angled segment.
use super::*;

pub(super) const WIDTH: f32 = 608.;
pub(super) const HEIGHT: f32 = 432.;
pub(super) const BODY: f32 = 480.;
pub(super) type Position = (f32, f32);

#[derive(Clone, Copy)]
pub(super) struct Target {
    pub label: Position,
    pub anchor: Option<Position>,
    pub diameter: f32,
}

impl Target {
    pub fn shoulder(
        button: PadButton,
        origin: Position,
        bumper: Position,
        trigger: Position,
        deck: bool,
    ) -> Self {
        let right = matches!(button, RightBumper | RightTrigger);
        let rear = matches!(button, LeftTrigger | RightTrigger);
        let (x, y) = if rear { trigger } else { bumper };
        // The Deck's shoulders are at the very ends. Route its labels inward.
        let column = if deck { 154. } else { -25. };
        Self {
            label: (
                origin.0 + if right { BODY - column } else { column },
                origin.1 - if rear { 64. } else { 18. },
            ),
            anchor: Some((origin.0 + if right { BODY - x } else { x }, origin.1 + y)),
            diameter: 37.,
        }
    }

    pub fn face(button: PadButton, center: Position, diameter: f32, deck: bool) -> Self {
        if !deck {
            return Self {
                label: center,
                anchor: None,
                diameter,
            };
        }
        // Fan the small Deck cluster out in perimeter order, avoiding crossings.
        let dy = match button {
            North => -24.,
            East => 15.,
            South => 49.,
            West => 111.,
            _ => unreachable!("only the four face buttons use this cluster"),
        };
        Self {
            label: (WIDTH - 36., center.1 + dy),
            anchor: Some(center),
            diameter,
        }
    }

    pub fn line(self, anchor: Position, color: Rgba) -> impl IntoElement {
        canvas(
            |_, _, _| (),
            move |bounds, _, window, _| {
                let local = |(x, y): Position| {
                    bounds.origin
                        + point(
                            bounds.size.width * (x / WIDTH),
                            bounds.size.height * (y / HEIGHT),
                        )
                };
                let (x, y) = self.label;
                let dx = anchor.0 - x;
                let diagonal = (anchor.1 - y).abs().min(dx.abs() * 0.42);
                let mut path = PathBuilder::stroke((bounds.size.width * (1.8 / WIDTH)).max(px(1.)));
                path.move_to(local(self.label));
                path.line_to(local((anchor.0 - dx.signum() * diagonal, y)));
                path.line_to(local(anchor));
                if let Ok(line) = path.build() {
                    window.paint_path(line, color);
                }
            },
        )
        .absolute()
        .size_full()
    }
}
