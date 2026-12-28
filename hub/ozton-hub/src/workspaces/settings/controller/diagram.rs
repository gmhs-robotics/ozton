//! Button centers measured on the SVGs at 480 units wide. Keep the same
//! scale for artwork and targets so selecting a layout never moves the rows.
use super::{
    callouts::{Position, Target, BODY, HEIGHT, WIDTH},
    *,
};

struct Diagram {
    svg: &'static [u8],
    height: f32,
    bumper: Position,
    trigger: Position,
    // South, East, West and North in Hub input order, including the V5's
    // physical A/B/X/Y arrangement.
    face: [Position; 4],
    diameter: f32,
}

impl Diagram {
    fn for_layout(layout: Layout) -> Self {
        match layout {
            Layout::Auto | Layout::Xbox => Self {
                svg: include_bytes!("../../../../assets/controllers/xbox-series.svg"),
                height: BODY * 959. / 1417.,
                bumper: (93., 24.),
                trigger: (138., 7.),
                face: [(362., 134.), (394., 104.), (330., 104.), (362., 72.)],
                diameter: 35.,
            },
            Layout::PlayStation => Self {
                svg: include_bytes!("../../../../assets/controllers/dualsense.svg"),
                height: BODY * 952. / 1460.,
                bumper: (81., 21.),
                trigger: (112., 7.),
                face: [(383., 115.), (412., 87.), (354., 87.), (383., 59.)],
                diameter: 32.,
            },
            Layout::Nintendo => Self {
                svg: include_bytes!("../../../../assets/controllers/switch-pro.svg"),
                height: BODY * 945. / 1397.,
                bumper: (90., 23.),
                trigger: (133., 7.),
                face: [(365., 130.), (397., 100.), (333., 100.), (365., 70.)],
                diameter: 35.,
            },
            Layout::Vex => Self {
                svg: include_bytes!("../../../../assets/controllers/v5.svg"),
                height: 340.,
                bumper: (74., 33.),
                trigger: (111., 13.),
                face: [(371., 178.), (340., 208.), (340., 148.), (309., 178.)],
                diameter: 32.,
            },
            Layout::Deck => Self {
                svg: include_bytes!("../../../../assets/controllers/steamdeckFront.svg"),
                height: BODY * 414. / 1024.,
                bumper: (65., 6.),
                trigger: (36., 2.),
                face: [(450., 49.), (464., 35.), (435., 35.), (450., 20.)],
                diameter: 34.,
            },
        }
    }

    fn origin(&self, deck: bool) -> Position {
        // Leave room above for both shoulders and beside the Deck for ABXY.
        (
            if deck { 32. } else { (WIDTH - BODY) / 2. },
            (HEIGHT - self.height + 88.) / 2.,
        )
    }

    fn target(&self, button: PadButton, origin: Position, deck: bool) -> Target {
        match button {
            LeftBumper | RightBumper | LeftTrigger | RightTrigger => {
                Target::shoulder(button, origin, self.bumper, self.trigger, deck)
            }
            South | East | West | North => {
                let (x, y) = self.face[button as usize];
                Target::face(button, (origin.0 + x, origin.1 + y), self.diameter, deck)
            }
        }
    }
}

impl Hub {
    pub(super) fn controller_diagram(
        &self,
        g: Prompts,
        active: PadButton,
        width: f32,
        cx: &Context<Self>,
    ) -> Div {
        let p = g.p;
        let diagram = Diagram::for_layout(g.layout);
        let deck = g.layout == Layout::Deck;
        let scale = width / WIDTH;
        let length = |v| ui_px(v * scale);
        let origin = diagram.origin(deck);
        let at = |(x, y): Position| {
            div()
                .absolute()
                .left(length(x))
                .top(length(y))
                .size_0()
                .flex()
                .items_center()
                .justify_center()
        };
        let mut map = div()
            .relative()
            .flex_none()
            .w(length(WIDTH))
            .h(length(HEIGHT))
            .child(
                svg()
                    .data(diagram.svg)
                    .absolute()
                    .left(length(origin.0))
                    .top(length(origin.1))
                    .w(length(BODY))
                    .h(length(diagram.height))
                    .text_color(p.muted),
            );
        let mut controls = div().absolute().size_full();
        for action in PadButton::ALL {
            let button = g.bindings.button(action);
            let target = diagram.target(button, origin, deck);
            let size = target.diameter * scale;
            let size = if let Some(anchor) = target.anchor {
                let color = if action == active { p.accent } else { p.muted };
                map = map.child(target.line(anchor, color));
                // Keep the real button clickable as well as its detached label.
                let dot = div()
                    .id(("pad-anchor", button as usize))
                    .flex_none()
                    .size(length(if deck { 19. } else { 28. }))
                    .flex()
                    .items_center()
                    .justify_center()
                    .child(
                        div()
                            .size(length(10.))
                            .rounded_full()
                            .border_1()
                            .border_color(p.deep)
                            .bg(color),
                    );
                controls =
                    controls.child(at(anchor).child(self.binding_target(dot, action, g, cx)));
                size.max(24.).min(width / 10.)
            } else {
                size
            };
            let label = div()
                .id(("pad-map", button as usize))
                .flex_none()
                .rounded_full()
                .border_2()
                .border_color(p.accent.opacity(0.))
                .when(target.anchor.is_some(), |el| el.p(length(2.)))
                .when(active == action, |el| el.border_color(p.accent))
                .hover(move |s| s.border_color(p.accent))
                .child(g.physical_at(button, size));
            controls =
                controls.child(at(target.label).child(self.binding_target(label, action, g, cx)));
        }
        map.child(controls)
    }
}

#[cfg(test)]
mod tests {
    use super::{Diagram, Layout, PadButton, Position, BODY, HEIGHT, WIDTH};

    #[test]
    fn callouts_clear_the_art_and_point_into_it() {
        for (layout, _) in Layout::OPTIONS {
            let diagram = Diagram::for_layout(layout);
            let deck = layout == Layout::Deck;
            let origin = diagram.origin(deck);
            let inside = |(x, y): Position| {
                (origin.0..=origin.0 + BODY).contains(&x)
                    && (origin.1..=origin.1 + diagram.height).contains(&y)
            };
            for button in PadButton::ALL {
                let target = diagram.target(button, origin, deck);
                let (x, y) = target.label;
                let radius = target.diameter / 2.;
                assert!(
                    (radius..=WIDTH - radius).contains(&x),
                    "{layout:?} {button:?}"
                );
                assert!(
                    (radius..=HEIGHT - radius).contains(&y),
                    "{layout:?} {button:?}"
                );
                assert!(inside(target.anchor.unwrap_or(target.label)));
                assert_eq!(target.anchor.is_some(), !inside(target.label));
            }
        }
    }
}
