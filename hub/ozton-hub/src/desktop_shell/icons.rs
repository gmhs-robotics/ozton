//! Monochrome paths from the Hub design reference.
use super::*;
use crate::theme::ui_px;
pub(super) fn brand(light: bool, height: f32) -> Div {
    use std::sync::{Arc, LazyLock};
    static LOCKUPS: LazyLock<[Arc<Image>; 2]> = LazyLock::new(|| {
        [
            include_bytes!("../../../../design/lockup.svg").as_slice(),
            include_bytes!("../../../../design/lockup-light.svg").as_slice(),
        ]
        .map(|bytes| Arc::new(Image::from_bytes(ImageFormat::Svg, bytes.to_vec())))
    });
    let lockup = LOCKUPS[usize::from(light)].clone();
    div()
        .flex()
        .flex_none()
        .items_center()
        .child(img(lockup).w(ui_px(height * 292. / 64.)).h(ui_px(height)))
}
fn icon_path(name: &str) -> &'static str {
    match name {
        "ortho" => "M3 7h14v14H3zM3 7l4-4h14v14l-4 4M17 7l4-4",
        "perspective" => "M2 3l13 3v12L2 21zM15 6l7-2v16l-7-2M2 3l8-1 12 2",
        "menu" => "M3 5h18M3 12h18M3 19h18",
        "folder" => "M3 5h7l2 3h9v11H3zM3 11h18",
        "down" => "M6 9l6 6 6-6",
        "right" => "M9 6l6 6-6 6",
        "search" => "M17 10a7 7 0 1 1-14 0 7 7 0 0 1 14 0Zm-2 5 6 6",
        "terminal" => "M4 6l6 6-6 6m8 0h8",
        "side" => "M3 4h18v16H3zM15 4v16",
        "robot" => "M5 7h14v12H5zM12 3v4M3 11v4m18-4v4M9 11v2m6-2v2m-6 3h6",
        "nodes" => "M2 3h7v6H2zM15 15h7v6h-7zM9 6c7 0-1 12 6 12M2 16h5v4H2zM7 18h8",
        "field" => "m2 12 10-8 10 8-10 8zM7 8l10 8m0-8L7 16",
        "record" => "M4 3h16v18H4zM8 7v10l8-5z",
        "pulse" => "M2 12h5l3-8 4 16 3-8h5",
        "tune" => "M4 7h5m4 0h7M4 17h9m4 0h3M9 4h4v6H9zM13 14h4v6h-4z",
        "chip" => "M5 5h14v14H5zM9 9h6v6H9zM9 2v3m6-3v3m-6 14v3m6-3v3M2 9h3m-3 6h3m14-6h3m-3 6h3",
        "gear" => "m10 2 4 0 1 3 3 1 3 0 1 4-2 2 2 2-1 4-3 0-3 1-1 3h-4l-1-3-3-1H3l-1-4 2-2-2-2 1-4h3l3-1zM16 12a4 4 0 1 1-8 0 4 4 0 0 1 8 0Z",
        "plus" => "M4 12h16M12 4v16",
        "split" => "M3 4h18v16H3zM12 4v16",
        "close" => "M6 6l12 12M6 18 18 6",
        "detail" => "M21 12a9 9 0 1 1-18 0 9 9 0 0 1 18 0ZM12 3v18m0-5 7-7m-7 2 5-5m-3 14 7-7",
        "reflection" => "M21 12a9 9 0 1 1-18 0 9 9 0 0 1 18 0ZM4 14q6-5 11 0 2 2 5 1M8 8l2-1",
        "cad" => "M12 2 3 7v10l9 5 9-5V7zM3 7l9 5 9-5M12 12v10",
        "stats" => "M4 19v-5m5 5V8m5 11V4m5 15V9",
        "rewind" => "M5 5v14M19 5 9 12l10 7z",
        "play" => "M6 4v16l13-8z",
        "pause" => "M8 5v14m8-14v14",
        "display" => "M3 4h18v13H3zM12 17v3m-5 0h10",
        "usb" => "M12 22V3m-3 3 3-3 3 3M6 9v4l6 4 6-4V9",
        "camera" => "M3 6h12v12H3zM15 10l6-3v10l-6-3",
        "sim" => "M3 13h18v6H3zM6 13V9h12v4M12 9V4m-2 2 2-2 2 2",
        "popout" => "M14 4h6v6M10 14 20 4M18 13v6a1 1 0 0 1-1 1H5a1 1 0 0 1-1-1V7a1 1 0 0 1 1-1h6",
        "dock" => "M4 4h16v16H4zM4 13h7v7M11 13l5-5M16 12V8h-4",
        "corner" => "M4 9V4h5M20 15v5h-5M9 20H4v-5M15 4h5v5",
        "check" => "M5 12l5 5L20 7",
        "minus" => "M5 12h14",
        "info" => "M12 21a9 9 0 1 1 0-18 9 9 0 0 1 0 18ZM12 11v5m0-8h.01",
        "refresh" => "M20 11a8 8 0 1 0-2 5.3M20 4v7h-7",
        "stop" => "M6 6h12v12H6z",
        "eye" => "M2 12s3.5-7 10-7 10 7 10 7-3.5 7-10 7S2 12 2 12ZM12 15a3 3 0 1 0 0-6 3 3 0 0 0 0 6Z",
        "copy" => "M9 9h10v10H9zM5 15V5h10",
        "build" => "M14.7 6.3a1 1 0 0 0 0 1.4l1.6 1.6a1 1 0 0 0 1.4 0l3.77-3.77a6 6 0 0 1-7.94 7.94l-6.91 6.91a2.12 2.12 0 0 1-3-3l6.91-6.91a6 6 0 0 1 7.94-7.94l-3.76 3.76z",
        "upload" => "M12 15V3m-5 5 5-5 5 5M4 17v2a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2v-2",
        "trash" => "M3 6h18M8 6V4h8v2M6 6l1 14h10l1-14",
        "arrow_down" => "M12 5v14m-6-6 6 6 6-6",
        "chevron_up" => "M6 15l6-6 6 6",
        "maximize" => "M15 3h6v6M9 21H3v-6M21 3l-7 7M3 21l7-7",
        "minimize" => "M4 14h6v6M20 10h-6V4M14 10l7-7M3 21l7-7",
        "alert" => "M12 9v4m0 4h.01M10.3 3.9 1.8 18a2 2 0 0 0 1.7 3h17a2 2 0 0 0 1.7-3L13.7 3.9a2 2 0 0 0-3.4 0Z",
        "sun" => "M12 8a4 4 0 1 0 0 8 4 4 0 0 0 0-8Zm0-5v2m0 14v2M4.93 4.93l1.41 1.41m11.32 11.32 1.41 1.41M3 12h2m14 0h2M4.93 19.07l1.41-1.41m11.32-11.32 1.41-1.41",
        "moon" => "M20.5 14.5A8.5 8.5 0 0 1 9.5 3.5a8.5 8.5 0 1 0 11 11Z",
        "brush" => "M18.4 3.6a2.5 2.5 0 0 1 2 4l-7.2 7.2-3.8-3.8 7.2-7.2a2.5 2.5 0 0 1 1.8-.2ZM9.4 11 6 14.4c-1.5 1.5-2 3.3-2 5.6 2.3 0 4.1-.5 5.6-2l3.4-3.4",
        "edit" => "M4 20h4l10.5-10.5a2.1 2.1 0 0 0-3-3L5 17v3Zm9.5-11.5 3 3",
        "export" => "M12 3v12m0-12-4 4m4-4 4 4M4 15v3a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2v-3",
        "tag" => "M4 4h6v6H4zM14 4h6v6h-6zM4 14h6v6H4zM14 14h2v2h-2zM18 14h2v6h-6v-2",
        "link" => "M10 13a5 5 0 0 0 7.07 0l2.83-2.83a5 5 0 0 0-7.07-7.07L11 4.93M14 11a5 5 0 0 0-7.07 0L4.1 13.83a5 5 0 0 0 7.07 7.07L13 19.07",
        "ruler" => "M3 15l12-12 6 6-12 12-6-6Zm4-4 2 2m1-5 2 2m1-5 2 2",
        "layers" => "M12 2 2 7l10 5 10-5-10-5ZM2 12l10 5 10-5M2 17l10 5 10-5",
        "list" => "M8 6h13M8 12h13M8 18h13M3 6h.01M3 12h.01M3 18h.01",
        "compare" => "M16 3h5v5M4 20 21 3M21 16v5h-5M15 15l6 6M4 4l5 5",
        "crosshair" => "M12 2v4m0 12v4M2 12h4m12 0h4M12 17a5 5 0 1 0 0-10 5 5 0 0 0 0 10Z",
        "phone" => "M7 2h10a2 2 0 0 1 2 2v16a2 2 0 0 1-2 2H7a2 2 0 0 1-2-2V4a2 2 0 0 1 2-2Zm5 16h.01",
        "rotate_ccw" => "M3 12a9 9 0 1 0 3-6.7L3 8m0-5v5h5",
        "rotate_cw" => "M21 12a9 9 0 1 1-3-6.7L21 8m0-5v5h-5",
        "sliders" => "M4 21v-7m0-4V3m8 18v-9m0-4V3m8 18v-5m0-4V3M2 14h4m4-6h4m4 8h4",
        "brain" => "M4 5a2 2 0 0 1 2-2h12a2 2 0 0 1 2 2v14a2 2 0 0 1-2 2H6a2 2 0 0 1-2-2ZM7 7h10v7H7ZM8 17h3m3 0h2",
        "controller" => "M6 9h12a4 4 0 0 1 3.8 5.2l-.9 3A2 2 0 0 1 19 18.6h-.5a2 2 0 0 1-1.6-.8L15.4 16H8.6l-1.5 1.8a2 2 0 0 1-1.6.8H5a2 2 0 0 1-1.9-1.4l-.9-3A4 4 0 0 1 6 9ZM7 12h4M9 10v4M15.5 12h.01M17.5 13.5h.01",
        "radio" => "M5 12a7 7 0 0 1 14 0M8 12a4 4 0 0 1 8 0M12 12v8M10 20h4",
        "clock" => "M12 21a9 9 0 1 1 0-18 9 9 0 0 1 0 18ZM12 7v5l3 2",
        "arrow_right" => "M5 12h14m-5-5 5 5-5 5",
        "zap" => "M13 2 4 14h7l-1 8 9-12h-7l1-8Z",
        "hash" => "M5 9h14M5 15h14M10 4 8 20M16 4l-2 16",
        "palette" => "M12 22a1 1 0 0 1 0-20 10 9 0 0 1 10 9 5 5 0 0 1-5 5h-2.25a1.75 1.75 0 0 0-1.4 2.8l.3.4a1.75 1.75 0 0 1-1.4 2.8zM8.5 10.5h.01M12.5 7.5h.01M16.5 10.5h.01M6.5 14.5h.01",
        "layout" => "M3 5a2 2 0 0 1 2-2h14a2 2 0 0 1 2 2v14a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2zM3 9h18M9 21V9",
        "keyboard" => "M2 6a2 2 0 0 1 2-2h16a2 2 0 0 1 2 2v12a2 2 0 0 1-2 2H4a2 2 0 0 1-2-2zM6 8h.01M10 8h.01M14 8h.01M18 8h.01M8 12h.01M12 12h.01M16 12h.01M7 16h10",
        "plug" => "M12 22v-5M9 8V2M15 8V2M18 8v5a4 4 0 0 1-4 4h-4a4 4 0 0 1-4-4V8z",
        "database" => "M12 5c4.97 0 9-1.34 9-3s-4.03-3-9-3-9 1.34-9 3 4.03 3 9 3zM3 5v14c0 1.66 4.03 3 9 3s9-1.34 9-3V5M3 12c0 1.66 4.03 3 9 3s9-1.34 9-3",
        _ => "",
    }
}
pub(crate) fn icon(name: &str, color: Rgba) -> impl IntoElement {
    icon_sized(name, color, 16.)
}
pub(crate) fn icon_sized(name: &str, color: Rgba, size_px: f32) -> impl IntoElement {
    let path = icon_path(name);
    let data = format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path stroke="black" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" fill="none" d="{path}"/></svg>"#
    );
    svg()
        .data(data.as_bytes())
        .size(ui_px(size_px))
        .flex_none()
        .text_color(color)
}
pub(crate) fn play_icon(color: Rgba, size_px: f32) -> impl IntoElement {
    let data = r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path fill="black" stroke="black" stroke-width="1.5" stroke-linejoin="round" d="M6 4l14 8-14 8V4z"/></svg>"#;
    svg()
        .data(data.as_bytes())
        .size(ui_px(size_px))
        .flex_none()
        .text_color(color)
}
