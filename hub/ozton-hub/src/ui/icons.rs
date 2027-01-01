//! Brand lockups, Lucide font icons, bundled asset icons, and hand-drawn VEX V5 Brain/Controller glyphs.
use std::borrow::Cow;

use gpui::{
    div, img, svg, App, Div, FontWeight, Image, ImageFormat, IntoElement, ParentElement, Rgba,
    Styled,
};
use gpui_kit_assets::IconName;
use lucide_icons::{Icon, LUCIDE_FONT_BYTES};

use crate::theme::ui_px;

const LUCIDE_FONT_FAMILY: &str = "lucide";

/// Hand-drawn VEX V5 Brain silhouette matching Lucide stroke weight (2px on 24x24).
const BRAIN_SVG: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" fill="none" stroke="black" stroke-linecap="round" stroke-linejoin="round"><rect x="1.5" y="4" width="21" height="16" rx="2.5" stroke-width="2"/><rect x="4.5" y="8.5" width="11.5" height="7" rx="0.9" stroke-width="1.5"/><circle cx="5.5" cy="6.4" r="0.8" fill="black" stroke="none"/><circle cx="8.5" cy="6.4" r="0.8" fill="black" stroke="none"/><circle cx="11.5" cy="6.4" r="0.8" fill="black" stroke="none"/><circle cx="14.5" cy="6.4" r="0.8" fill="black" stroke="none"/><circle cx="17.5" cy="6.4" r="0.8" fill="black" stroke="none"/><circle cx="5.5" cy="17.6" r="0.8" fill="black" stroke="none"/><circle cx="8.5" cy="17.6" r="0.8" fill="black" stroke="none"/><circle cx="11.5" cy="17.6" r="0.8" fill="black" stroke="none"/><circle cx="14.5" cy="17.6" r="0.8" fill="black" stroke="none"/><circle cx="17.5" cy="17.6" r="0.8" fill="black" stroke="none"/><path d="M18.4 11L20.1 12L18.4 13Z" fill="black" stroke="none"/></svg>"#;

/// Hand-drawn VEX V5 Controller silhouette matching Lucide stroke weight (2px on 24x24).
const CONTROLLER_SVG: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" fill="none" stroke="black" stroke-linecap="round" stroke-linejoin="round"><path d="M12 5.3C16.7 5.3 19.8 6.1 20.8 8.6C21.8 11.1 22.3 14.6 21.7 17.1C21.3 18.7 19.5 19.2 18.3 17.9C17 16.4 16.1 14.5 14 14.5H10C7.9 14.5 7 16.4 5.7 17.9C4.5 19.2 2.7 18.7 2.3 17.1C1.7 14.6 2.2 11.1 3.2 8.6C4.2 6.1 7.3 5.3 12 5.3Z" stroke-width="2"/><rect x="9.35" y="8.1" width="5.3" height="3.8" rx="0.65" stroke-width="1.5"/><circle cx="5.95" cy="10" r="1.25" fill="black" stroke="none"/><circle cx="18.05" cy="10" r="1.25" fill="black" stroke="none"/></svg>"#;

const PHONE_SVG: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" fill="none" stroke="black" stroke-width="2" stroke-linecap="round"><rect x="6" y="2" width="12" height="20" rx="2"/><path d="M12 18h.01"/></svg>"#;

/// Register the bundled Lucide icon font from the `lucide-icons` crate.
pub(crate) fn init_fonts(cx: &App) {
    if let Err(err) = cx
        .text_system()
        .add_fonts(vec![Cow::Borrowed(LUCIDE_FONT_BYTES)])
    {
        crate::app::journal::event(
            "ERROR",
            "icons",
            format!("failed to load Lucide font: {err}"),
        );
    }
}

pub(crate) fn brand(light: bool, height: f32) -> Div {
    use std::sync::{Arc, LazyLock};
    static LOCKUPS: LazyLock<[Arc<Image>; 2]> = LazyLock::new(|| {
        [
            include_bytes!("../../../../docs/public/assets/lockup.svg").as_slice(),
            include_bytes!("../../../../docs/public/assets/lockup-light.svg").as_slice(),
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

fn lucide_icon(name: &str) -> Option<Icon> {
    Some(match name {
        "ortho" => Icon::Box,
        "perspective" => Icon::Pyramid,
        "menu" => Icon::Menu,
        "folder" => Icon::Folder,
        "down" => Icon::ChevronDown,
        "back" => Icon::ArrowLeft,
        "external-link" => Icon::ExternalLink,
        "right" => Icon::ChevronRight,
        "search" => Icon::Search,
        "terminal" => Icon::Terminal,
        "side" => Icon::PanelRight,
        "robot" => Icon::Bot,
        "nodes" => Icon::Workflow,
        "field" => Icon::Grid2x2,
        "record" => Icon::FilePlay,
        "pulse" => Icon::Activity,
        "tune" => Icon::SlidersHorizontal,
        "chip" => Icon::Cpu,
        "gear" => Icon::Settings,
        "home" => Icon::House,
        "save" => Icon::Save,
        "plus" => Icon::Plus,
        "circle" => Icon::Circle,
        "split" => Icon::Columns2,
        "split-below" => Icon::Rows2,
        "merge-panes" => Icon::Square,
        "close" => Icon::X,
        "detail" => Icon::Sparkles,
        "reflection" => Icon::MirrorRound,
        "shadow" => Icon::Eclipse,
        "cad" => Icon::Boxes,
        "stats" => Icon::ChartColumn,
        "rewind" => Icon::SkipBack,
        "play" => Icon::Play,
        "pause" => Icon::Pause,
        "display" => Icon::Monitor,
        "usb" => Icon::Usb,
        "camera" => Icon::Video,
        "sim" => Icon::Compass,
        "popout" => Icon::ExternalLink,
        "dock" => Icon::PictureInPicture2,
        "corner" => Icon::Scan,
        "check" => Icon::Check,
        "minus" => Icon::Minus,
        "info" => Icon::Info,
        "refresh" => Icon::RefreshCw,
        "stop" => Icon::Square,
        "eye" => Icon::Eye,
        "copy" => Icon::Copy,
        "build" => Icon::Wrench,
        "upload" => Icon::Upload,
        "trash" => Icon::Trash2,
        "arrow_down" => Icon::ArrowDown,
        "chevron_up" => Icon::ChevronUp,
        "maximize" => Icon::Maximize2,
        "minimize" => Icon::Minimize2,
        "alert" => Icon::TriangleAlert,
        "sun" => Icon::Sun,
        "moon" => Icon::Moon,
        "brush" => Icon::Paintbrush,
        "edit" => Icon::Pencil,
        "export" => Icon::FileOutput,
        "tag" => Icon::QrCode,
        "link" => Icon::Link,
        "ruler" => Icon::Ruler,
        "layers" => Icon::Layers,
        "list" => Icon::List,
        "compare" => Icon::GitCompareArrows,
        "crosshair" => Icon::Crosshair,
        "rotate_ccw" => Icon::RotateCcw,
        "rotate_cw" => Icon::RotateCw,
        "sliders" => Icon::SlidersVertical,
        "radio" => Icon::Radio,
        "clock" => Icon::Clock,
        "arrow_right" => Icon::ArrowRight,
        "zap" => Icon::Zap,
        "hash" => Icon::Hash,
        "palette" => Icon::Palette,
        "layout" => Icon::LayoutPanelLeft,
        "keyboard" => Icon::Keyboard,
        "plug" => Icon::Plug,
        "database" => Icon::Database,
        "flag" => Icon::Flag,
        _ => return None,
    })
}

fn custom_hardware_svg(name: &str) -> Option<&'static [u8]> {
    match name {
        "motor" => Some(br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32" fill="none" stroke="black" stroke-width="2" stroke-linejoin="round"><rect x="8" y="5" width="21" height="22" rx="3"/><path d="M8 9H3v5h5m0 4H3v5h5M14 5v22m4-16h8m-8 5h8m-8 5h8"/></svg>"#),
        "drive" => Some(br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32" fill="none" stroke="black" stroke-width="2" stroke-linejoin="round"><rect x="8" y="4" width="16" height="24" rx="3"/><path d="M3 6h5v8H3zm21 0h5v8h-5zM3 18h5v8H3zm21 0h5v8h-5zM16 10v12m-4-8 4-4 4 4"/></svg>"#),
        "smart-port" => Some(br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" fill="none" stroke="black" stroke-width="2" stroke-linejoin="round"><path d="M2 7h5V4h10v3h5v13H2zM7 15v5m5-5v5m5-5v5"/></svg>"#),
        "brain" => Some(BRAIN_SVG),
        "phone" => Some(PHONE_SVG),
        "controller" => Some(CONTROLLER_SVG),
        _ => None,
    }
}

fn bundled_asset_icon(name: &str) -> Option<IconName> {
    match name {
        // Lucide 1.95 removed brand icons; gpui-kit-assets retains github.svg in the default bundle.
        "github" => Some(IconName::Github),
        _ => None,
    }
}

pub(crate) fn icon(name: &str, color: Rgba) -> impl IntoElement {
    icon_sized(name, color, 16.)
}

pub(crate) fn icon_sized(name: &str, color: Rgba, size_px: f32) -> impl IntoElement {
    if let Some(svg_bytes) = custom_hardware_svg(name) {
        return div()
            .flex()
            .flex_none()
            .items_center()
            .justify_center()
            .size(ui_px(size_px))
            .child(
                svg()
                    .data(svg_bytes)
                    .size(ui_px(size_px))
                    .flex_none()
                    .text_color(color),
            );
    }
    if let Some(asset) = bundled_asset_icon(name) {
        return div()
            .flex()
            .flex_none()
            .items_center()
            .justify_center()
            .size(ui_px(size_px))
            .child(
                svg()
                    .path(asset.path())
                    .size(ui_px(size_px))
                    .flex_none()
                    .text_color(color),
            );
    }
    if let Some(glyph) = lucide_icon(name) {
        return div()
            .flex()
            .flex_none()
            .items_center()
            .justify_center()
            .size(ui_px(size_px))
            .font_family(LUCIDE_FONT_FAMILY)
            .font_weight(FontWeight::NORMAL)
            .text_size(ui_px(size_px))
            .line_height(ui_px(size_px))
            .text_color(color)
            .child(String::from(char::from(glyph)));
    }
    debug_assert!(false, "unknown icon name: {name}");
    div().flex_none().size(ui_px(size_px))
}
