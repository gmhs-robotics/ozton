//! Monochrome paths from the Hub design reference.
use super::*;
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
        .child(img(lockup).w(px(height * 292. / 64.)).h(px(height)))
}
pub(super) fn icon(name: &str, color: Rgba) -> impl IntoElement {
    let path=match name{
"ortho"=>"M3 7h14v14H3zM3 7l4-4h14v14l-4 4M17 7l4-4",
"perspective"=>"M2 3l13 3v12L2 21zM15 6l7-2v16l-7-2M2 3l8-1 12 2",
"menu"=>"M3 5h18M3 12h18M3 19h18",
"folder"=>"M3 5h7l2 3h9v11H3zM3 11h18",
"down"=>"M6 9l6 6 6-6",
"right"=>"M9 6l6 6-6 6",
"search"=>"M17 10a7 7 0 1 1-14 0 7 7 0 0 1 14 0Zm-2 5 6 6",
"terminal"=>"M4 6l6 6-6 6m8 0h8",
"side"=>"M3 4h18v16H3zM15 4v16",
"robot"=>"M5 7h14v12H5zM12 3v4M3 11v4m18-4v4M9 11v2m6-2v2m-6 3h6",
"field"=>"m2 12 10-8 10 8-10 8zM7 8l10 8m0-8L7 16",
"record"=>"M4 3h16v18H4zM8 7v10l8-5z",
"pulse"=>"M2 12h5l3-8 4 16 3-8h5",
"tune"=>"M4 7h5m4 0h7M4 17h9m4 0h3M9 4h4v6H9zM13 14h4v6h-4z",
"chip"=>"M5 5h14v14H5zM9 9h6v6H9zM9 2v3m6-3v3m-6 14v3m6-3v3M2 9h3m-3 6h3m14-6h3m-3 6h3",
"gear"=>"m10 2 4 0 1 3 3 1 3 0 1 4-2 2 2 2-1 4-3 0-3 1-1 3h-4l-1-3-3-1H3l-1-4 2-2-2-2 1-4h3l3-1zM16 12a4 4 0 1 1-8 0 4 4 0 0 1 8 0Z",
"plus"=>"M4 12h16M12 4v16",
"split"=>"M3 4h18v16H3zM12 4v16",
"close"=>"M6 6l12 12M6 18 18 6",
"detail"=>"M21 12a9 9 0 1 1-18 0 9 9 0 0 1 18 0ZM12 3v18m0-5 7-7m-7 2 5-5m-3 14 7-7",
"reflection"=>"M21 12a9 9 0 1 1-18 0 9 9 0 0 1 18 0ZM4 14q6-5 11 0 2 2 5 1M8 8l2-1",
"cad"=>"M12 2 3 7v10l9 5 9-5V7zM3 7l9 5 9-5M12 12v10",
"stats"=>"M4 19v-5m5 5V8m5 11V4m5 15V9",
"rewind"=>"M5 5v14M19 5 9 12l10 7z",
"play"=>"M6 4v16l13-8z",
"pause"=>"M8 5v14m8-14v14",
"display"=>"M3 4h18v13H3zM12 17v3m-5 0h10",
"usb"=>"M12 22V3m-3 3 3-3 3 3M6 9v4l6 4 6-4V9",
"camera"=>"M3 6h12v12H3zM15 10l6-3v10l-6-3",
"sim"=>"M3 13h18v6H3zM6 13V9h12v4M12 9V4m-2 2 2-2 2 2",
"popout"=>"M14 4h6v6M10 14 20 4M18 13v6a1 1 0 0 1-1 1H5a1 1 0 0 1-1-1V7a1 1 0 0 1 1-1h6",
"dock"=>"M4 4h16v16H4zM4 13h7v7M11 13l5-5M16 12V8h-4",
"corner"=>"M4 9V4h5M20 15v5h-5M9 20H4v-5M15 4h5v5",
"check"=>"M5 12l5 5L20 7",
"minus"=>"M5 12h14",
"info"=>"M12 21a9 9 0 1 1 0-18 9 9 0 0 1 0 18ZM12 11v5m0-8h.01",
"refresh"=>"M20 11a8 8 0 1 0-2 5.3M20 4v7h-7",
"stop"=>"M6 6h12v12H6z",
"eye"=>"M2 12s3.5-7 10-7 10 7 10 7-3.5 7-10 7S2 12 2 12ZM12 15a3 3 0 1 0 0-6 3 3 0 0 0 0 6Z",
"copy"=>"M9 9h10v10H9zM5 15V5h10",
_=>"",
 };
    let data = format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path stroke="black" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" fill="none" d="{path}"/></svg>"#
    );
    svg()
        .data(data.as_bytes())
        .size(px(16.))
        .flex_none()
        .text_color(color)
}
