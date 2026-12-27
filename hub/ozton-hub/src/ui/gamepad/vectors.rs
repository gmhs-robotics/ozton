//! Single-color vector masks. GPUI caches each shape and applies the active
//! palette at paint time, including in compact prompts and the binding map.
use super::*;

macro_rules! symbol {
    ($path:literal) => {
        concat!(
            r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 48 48"><path fill="none" stroke="black" stroke-linecap="round" stroke-linejoin="round" stroke-width="3.8" d=""#,
            $path, r#""/></svg>"#
        ).as_bytes()
    };
}

pub(super) fn face(label: &str) -> &'static [u8] {
    match label {
        "A" => symbol!("M17 35 24 13 31 35 M19.5 28H28.5"),
        "B" => symbol!("M18 13H24Q30 13 30 18.5T24 24H18H25Q31 24 31 29.5T25 35H18Z"),
        "X" => symbol!("M17 13 31 35 M31 13 17 35"),
        "Y" => symbol!("M17 13 24 24 31 13 M24 24V35"),
        "Cross" => symbol!("M15 15 33 33 M33 15 15 33"),
        "Circle" => symbol!("M34.5 24A10.5 10.5 0 1 1 13.5 24A10.5 10.5 0 1 1 34.5 24"),
        "Square" => symbol!("M14.5 14.5H33.5V33.5H14.5Z"),
        "Triangle" => symbol!("M24 13 36 33H12Z"),
        _ => unreachable!("only face buttons have a symbol"),
    }
}

pub(super) const MENU: &[u8] = symbol!("M11 15H37 M11 24H37 M11 33H37");
pub(super) const VIEW: &[u8] = symbol!("M20 20H37V34H20Z M15 27H11V13H28V15");
pub(super) const SHARE: &[u8] = symbol!("M14 32H34 M24 13V22 M14 16L17 23 M34 16L31 23");
pub(super) const PLUS: &[u8] = symbol!("M13 24H35 M24 13V35");
pub(super) const MINUS: &[u8] = symbol!("M13 24H35");

pub(super) const STICK: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 48 48">
<circle cx="24" cy="24" r="15.2" stroke="black" stroke-width="2" fill="none"/>
<path d="M24 2 21 6H27Z M24 46 21 42H27Z M2 24 6 21V27Z M46 24 42 21V27Z"/>
</svg>"#;

pub(super) const CROSS: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 48 48">
<path d="M15 1H33V15H47V33H33V47H15V33H1V15H15Z"/>
</svg>"#;

pub(super) const PAD: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 48 48">
<path fill-rule="evenodd" d="M17 3H31V17H17Z M24 6 20 12H28Z M17 31H31V45H17Z M24 42 20 36H28Z M3 17H17V31H3Z M6 24 12 20V28Z M31 17H45V31H31Z M42 24 36 20V28Z"/>
</svg>"#;

pub(super) fn mask(data: &'static [u8], color: Rgba, size: f32) -> Svg {
    svg()
        .data(data)
        .size(ui_px(size))
        .flex_none()
        .text_color(color)
}
