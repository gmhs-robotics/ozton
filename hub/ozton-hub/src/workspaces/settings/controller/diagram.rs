//! Button centers measured on the SVGs at 480 units wide. Keep the same
//! scale for artwork and targets so selecting a layout never moves the rows.
use super::*;

const WIDTH: f32 = 480.;
const HEIGHT: f32 = 370.;
const TRIGGER_OFFSET: f32 = 36.;

struct Diagram {
    svg: &'static [u8],
    height: f32,
    bumper: (f32, f32),
    // South, East, West and North in Hub input order, including the V5's
    // physical A/B/X/Y arrangement.
    face: [(f32, f32); 4],
    diameter: f32,
}

impl Diagram {
    fn for_layout(layout: Layout) -> Self {
        match layout {
            Layout::Auto | Layout::Xbox => Self {
                svg: include_bytes!("../../../../assets/controllers/xbox-series.svg"),
                height: WIDTH * 959. / 1417.,
                bumper: (118., 17.),
                face: [(362., 134.), (394., 104.), (330., 104.), (362., 72.)],
                diameter: 35.,
            },
            Layout::PlayStation => Self {
                svg: include_bytes!("../../../../assets/controllers/dualsense.svg"),
                height: WIDTH * 952. / 1460.,
                bumper: (97., 15.),
                face: [(383., 115.), (412., 87.), (354., 87.), (383., 59.)],
                diameter: 32.,
            },
            Layout::Nintendo => Self {
                svg: include_bytes!("../../../../assets/controllers/switch-pro.svg"),
                height: WIDTH * 945. / 1397.,
                bumper: (111., 16.),
                face: [(365., 130.), (397., 100.), (333., 100.), (365., 70.)],
                diameter: 35.,
            },
            Layout::Vex => Self {
                svg: include_bytes!("../../../../assets/controllers/v5.svg"),
                height: WIDTH * 945. / 1397.,
                bumper: (111., 16.),
                face: [(365., 168.), (333., 200.), (333., 136.), (301., 168.)],
                diameter: 32.,
            },
            Layout::Deck => Self {
                svg: include_bytes!("../../../../assets/controllers/steamdeckFront.svg"),
                height: WIDTH * 414. / 1024.,
                bumper: (56., 0.),
                face: [(450., 49.), (464., 35.), (435., 35.), (450., 20.)],
                diameter: 19.,
            },
        }
    }

    fn target(&self, button: PadButton) -> (f32, f32, f32) {
        let (left, y) = self.bumper;
        match button {
            LeftBumper => (left, y, 34.),
            RightBumper => (WIDTH - left, y, 34.),
            LeftTrigger => (left, y - TRIGGER_OFFSET, 34.),
            RightTrigger => (WIDTH - left, y - TRIGGER_OFFSET, 34.),
            South | East | West | North => {
                let (x, y) = self.face[button as usize];
                (x, y, self.diameter)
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
        let scale = width.min(400.) / WIDTH;
        let length = |v| ui_px(v * scale);
        // Center the whole assembly, including the triggers above the SVG.
        let trigger_clearance = TRIGGER_OFFSET + 20. - diagram.bumper.1;
        let top = (HEIGHT - diagram.height + trigger_clearance) / 2.;
        let at = |x, y| {
            div()
                .absolute()
                .left(length(x))
                .top(length(top + y))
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
                    .top(length(top))
                    .w(length(WIDTH))
                    .h(length(diagram.height))
                    .text_color(p.muted),
            );
        if g.layout == Layout::Vex {
            map = map
                .child(
                    at(240., 79.).child(
                        div()
                            .flex_none()
                            .w(length(116.))
                            .h(length(58.))
                            .rounded_md()
                            .border_2()
                            .border_color(p.muted)
                            .bg(p.raised),
                    ),
                )
                .child(at(240., 171.).child(g.menu()));
        }
        for action in PadButton::ALL {
            let button = g.bindings.button(action);
            let (x, y, size) = diagram.target(button);
            let target = div()
                .id(("pad-map", button as usize))
                .flex_none()
                .rounded_full()
                .border_1()
                .border_color(p.accent.opacity(0.))
                .when(g.layout != Layout::Deck, |el| el.p(length(2.)).border_2())
                .when(active == action, |el| el.border_color(p.accent))
                .hover(move |s| s.border_color(p.accent))
                .child(g.physical_at(button, size * scale));
            map = map.child(at(x, y).child(self.binding_target(target, action, g, cx)));
        }
        map
    }
}
