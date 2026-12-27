//! The silhouette and control centers share a 440 × 300 coordinate space.
use super::*;

macro_rules! shell {
    ($paint:literal) => {
        concat!(r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 440 300"><path "#,$paint,
        r#" d="M122 48Q220 58 318 48C375 39 393 65 408 119C422 170 438 251 419 273C402 293 377 285 358 265L313 227Q305 219 282 219H158Q135 219 127 227L82 265C63 285 38 293 21 273C2 251 18 170 32 119C47 65 65 39 122 48Z"/></svg>"#).as_bytes()
    };
}
const BODY: &[u8] = shell!(r#"fill="black""#);
const EDGE: &[u8] = shell!(r#"fill="none" stroke="black" stroke-width="2""#);
const SEAMS: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 440 300">
<path d="M37 119Q36 163 78 182L135 211 M403 119Q404 163 362 182L305 211 M125 57Q220 65 315 57" fill="none" stroke="black" stroke-width="2"/>
<path d="M28 161Q41 181 69 194L116 220L73 264Q42 292 26 263Q12 242 28 161Z M412 161Q399 181 371 194L324 220L367 264Q398 292 414 263Q428 242 412 161Z"/>
</svg>"#;
const HANDHELD: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 440 300">
<rect x="3" y="54" width="434" height="196" rx="38"/></svg>"#;
const DISPLAY: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 440 300">
<rect x="147" y="108" width="146" height="92" rx="5"/>
<rect x="84" y="175" width="44" height="44" rx="7"/>
<rect x="312" y="175" width="44" height="44" rx="7"/></svg>"#;
const TRIM: &[u8] =
    br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 440 300" stroke="black" fill="none">
<rect x="3" y="54" width="434" height="196" rx="38" stroke-width="2"/>
<rect x="147" y="108" width="146" height="92" rx="5"/>
<rect x="84" y="175" width="44" height="44" rx="7"/>
<rect x="312" y="175" width="44" height="44" rx="7"/>
<path d="M26 214h32m-32 5h32m-32 5h32M382 214h32m-32 5h32m-32 5h32" stroke-width="2"/></svg>"#;
const MARK: &[u8] = include_bytes!("../../../../../../docs/public/assets/mark.svg");

impl Hub {
    fn diagram_button(
        &self,
        g: Prompts,
        action: PadButton,
        active: bool,
        size: f32,
        cx: &Context<Self>,
    ) -> Stateful<Div> {
        let button = g.bindings.button(action);
        let el = div()
            .id(("pad-map", button as usize))
            .rounded_full()
            .p(ui_px(2.))
            .border_2()
            .border_color(if active {
                g.p.accent
            } else {
                g.p.accent.opacity(0.)
            })
            .hover(move |s| s.border_color(g.p.accent))
            .child(g.physical_at(button, size));
        self.binding_target(el, action, g, cx)
    }

    pub(super) fn controller_diagram(
        &self,
        g: Prompts,
        active: PadButton,
        width: f32,
        cx: &Context<Self>,
    ) -> Div {
        let p = g.p;
        let scale = width / 440.;
        let length = |v| ui_px(v * scale);
        let layer = |data: &'static [u8], color: Rgba| {
            svg().data(data).absolute().size_full().text_color(color)
        };
        // A zero-size flex container centers the actual target, including its focus ring.
        let at = |x, y| {
            div()
                .absolute()
                .left(length(x))
                .top(length(y))
                .size_0()
                .flex()
                .items_center()
                .justify_center()
        };
        let symmetric = g.layout == Layout::PlayStation;
        let deck = g.layout == Layout::Deck;
        let vex = g.layout == Layout::Vex;
        let (left, pad) = if deck {
            ((115., 134.), (53., 115.))
        } else if symmetric {
            ((151., 180.), (91., 119.))
        } else {
            ((91., 119.), (151., 180.))
        };
        let (right, face) = if deck {
            ((325., 134.), (388., 115.))
        } else if vex {
            ((352., 109.), (292., 166.))
        } else {
            ((286., 180.), (349., 127.))
        };
        let stick_size = if deck { 44. } else { 56. };
        let mut map = div()
            .relative()
            .flex_none()
            .w(ui_px(width))
            .h(length(300.))
            .when_else(
                deck,
                |el| {
                    el.child(layer(HANDHELD, p.raised))
                        .child(layer(DISPLAY, p.panel))
                        .child(layer(TRIM, p.outline))
                },
                |el| {
                    el.child(layer(BODY, p.raised))
                        .child(layer(SEAMS, p.border))
                        .child(layer(EDGE, p.outline))
                },
            )
            .child(at(left.0, left.1).child(g.stick_at(false, stick_size * scale)))
            .child(at(right.0, right.1).child(g.stick_at(true, stick_size * scale)))
            .child(at(pad.0, pad.1).child(g.dpad_at(51. * scale)));
        if symmetric || vex {
            map = map.child(
                at(220., 93.).child(
                    div()
                        .flex_none()
                        .w(length(105.))
                        .h(length(47.))
                        .bg(p.panel)
                        .border_1()
                        .border_color(p.border)
                        .rounded_md(),
                ),
            );
        }
        if deck {
            map = map
                .child(at(43., 182.).child(g.view()))
                .child(at(397., 182.).child(g.menu()));
        } else if vex {
            map = map.child(at(220., 151.).child(g.menu()));
        } else {
            let offset = if symmetric { 79. } else { 48. };
            let y = if symmetric { 83. } else { 111. };
            map = map
                .child(at(220. - offset, y).child(g.view()))
                .child(at(220. + offset, y).child(g.menu()));
        }
        map = map.child(
            at(220., if symmetric || deck { 154. } else { 93. }).child(
                svg()
                    .data(MARK)
                    .flex_none()
                    .size(length(26.))
                    .text_color(p.accent),
            ),
        );
        let (x, y) = face;
        let delta = if vex {
            30.
        } else if deck {
            27.
        } else {
            35.
        };
        let size = if deck { 25. } else { 31. };
        for action in PadButton::ALL {
            let (x, y, size) = match g.bindings.button(action) {
                LeftTrigger => (98., 19., 32.),
                RightTrigger => (342., 19., 32.),
                LeftBumper => (98., 53., 32.),
                RightBumper => (342., 53., 32.),
                South if vex => (x + delta, y, 27.),
                East if vex => (x, y + delta, 27.),
                West if vex => (x, y - delta, 27.),
                North if vex => (x - delta, y, 27.),
                South => (x, y + delta, size),
                East => (x + delta, y, size),
                West => (x - delta, y, size),
                North => (x, y - delta, size),
            };
            map = map.child(
                at(x, y).child(
                    self.diagram_button(g, action, active == action, size * scale, cx)
                        .flex_none(),
                ),
            );
        }
        map
    }
}
