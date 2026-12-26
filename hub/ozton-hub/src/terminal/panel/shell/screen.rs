use alacritty_terminal::{
    term::cell::Flags,
    vte::ansi::{Color, CursorShape, NamedColor, Rgb},
};

use super::{pty::Session, *};

#[derive(Clone, Copy)]
pub(super) struct Layout {
    pub bounds: Bounds<Pixels>,
    pub width: Pixels,
    pub height: Pixels,
    font_size: Pixels,
}

impl Layout {
    pub fn new(bounds: Bounds<Pixels>, w: &Window) -> Self {
        let font_size = ui_px(13.).to_pixels(w.rem_size());
        let font = w
            .text_system()
            .resolve_font(&font(crate::theme::mono_font()));
        let width = w
            .text_system()
            .advance(font, font_size, 'M')
            .map(|s| s.width)
            .unwrap_or(font_size * 0.6)
            .max(px(1.));
        Self {
            bounds,
            width,
            height: ui_px(19.).to_pixels(w.rem_size()),
            font_size,
        }
    }
    pub fn size(self) -> WindowSize {
        WindowSize {
            num_cols: ((self.bounds.size.width / self.width) as u16).max(2),
            num_lines: ((self.bounds.size.height / self.height) as u16).max(1),
            cell_width: f32::from(self.width).round() as u16,
            cell_height: f32::from(self.height).round() as u16,
        }
    }
}

fn rgba_color(c: Rgb) -> Rgba {
    rgb(u32::from_be_bytes([0, c.r, c.g, c.b]))
}

pub(super) fn indexed(i: usize, p: Palette) -> Rgba {
    match i {
        0..=15 => [
            rgb(0x191c20),
            p.red,
            p.green,
            p.yellow,
            p.blue,
            rgb(0xb56bcf),
            p.accent,
            rgb(0xc6c9ce),
            p.muted,
            rgb(0xff727c),
            rgb(0x81dc98),
            rgb(0xf6da80),
            rgb(0x85bcff),
            rgb(0xe5a5fa),
            rgb(0x78e3ea),
            rgb(0xffffff),
        ][i],
        16..=231 => {
            let value = |n: usize| [0, 95, 135, 175, 215, 255][n % 6];
            let n = i - 16;
            rgba_color(Rgb {
                r: value(n / 36),
                g: value(n / 6),
                b: value(n),
            })
        }
        232..=255 => rgb((8 + (i as u32 - 232) * 10) * 0x010101),
        i if i == NamedColor::Background as usize => p.deep,
        i if (NamedColor::DimBlack as usize..=NamedColor::DimWhite as usize).contains(&i) => {
            indexed(i - NamedColor::DimBlack as usize, p)
        }
        _ => p.text,
    }
}

pub(super) fn reply(i: usize, p: Palette) -> Rgb {
    let c = indexed(i, p);
    let byte = |n: f32| (n * 255.).round() as u8;
    Rgb {
        r: byte(c.r),
        g: byte(c.g),
        b: byte(c.b),
    }
}

struct Span {
    row: i32,
    column: usize,
    cells: usize,
    text: String,
    fg: Rgba,
    bg: Rgba,
    flags: Flags,
}

pub(super) struct Screen(Vec<Span>);

impl Screen {
    pub fn snapshot(session: &Session, p: Palette, focused: bool) -> Self {
        let term = session.term.lock();
        let view = term.renderable_content();
        let resolve = |c| match c {
            Color::Spec(rgb) => rgba_color(rgb),
            Color::Indexed(i) => {
                view.colors[i as usize].map_or_else(|| indexed(i as usize, p), rgba_color)
            }
            Color::Named(n) => {
                view.colors[n as usize].map_or_else(|| indexed(n as usize, p), rgba_color)
            }
        };
        let mut spans: Vec<Span> = Vec::new();
        for cell in view.display_iter {
            let flags = cell.flags;
            if flags.contains(Flags::WIDE_CHAR_SPACER) {
                continue;
            }
            let row = cell.point.line.0 + view.display_offset as i32;
            let column = cell.point.column.0;
            let mut fg = resolve(cell.fg);
            let mut bg = resolve(cell.bg);
            if flags.contains(Flags::INVERSE) {
                std::mem::swap(&mut fg, &mut bg);
            }
            if flags.contains(Flags::DIM) {
                fg.a *= 0.65;
            }
            if view.selection.is_some_and(|s| s.contains(cell.point)) {
                bg = p.accent;
                fg = p.on_action;
            }
            if cell.point == view.cursor.point && view.cursor.shape != CursorShape::Hidden {
                fg = p.deep;
                bg = if focused { p.text } else { p.dim };
            }
            let c = if flags.contains(Flags::HIDDEN) {
                ' '
            } else {
                cell.c
            };
            let flags = flags & (Flags::BOLD_ITALIC | Flags::ALL_UNDERLINES | Flags::WIDE_CHAR);
            if c == ' ' && bg == p.deep && !flags.intersects(Flags::ALL_UNDERLINES) {
                continue;
            }
            let wide = flags.contains(Flags::WIDE_CHAR);
            let extend = spans.last().is_some_and(|s| {
                !wide
                    && s.row == row
                    && s.column + s.cells == column
                    && s.fg == fg
                    && s.bg == bg
                    && s.flags == flags
            });
            if !extend {
                spans.push(Span {
                    row,
                    column,
                    cells: 0,
                    text: String::new(),
                    fg,
                    bg,
                    flags,
                });
            }
            let span = spans.last_mut().unwrap();
            span.cells += if wide { 2 } else { 1 };
            span.text.push(c);
            if let Some(extra) = cell.zerowidth() {
                span.text.extend(extra);
            }
        }
        Self(spans)
    }

    pub fn paint(self, layout: Layout, p: Palette, w: &mut Window, cx: &mut App) {
        let Layout {
            bounds,
            width,
            height,
            font_size,
        } = layout;
        for s in self.0 {
            let origin = bounds.origin + point(width * s.column as f32, height * s.row as f32);
            if s.bg != p.deep {
                w.paint_quad(fill(
                    Bounds::new(origin, size(width * s.cells as f32, height)),
                    s.bg,
                ));
            }
            let mut font = font(crate::theme::mono_font());
            if s.flags.contains(Flags::BOLD) {
                font.weight = FontWeight::BOLD;
            }
            if s.flags.contains(Flags::ITALIC) {
                font.style = FontStyle::Italic;
            }
            let run = TextRun {
                len: s.text.len(),
                font,
                color: s.fg.into(),
                background_color: None,
                underline: s
                    .flags
                    .intersects(Flags::ALL_UNDERLINES)
                    .then(UnderlineStyle::default),
                strikethrough: None,
            };
            let line = w
                .text_system()
                .shape_line(s.text.into(), font_size, &[run], Some(width));
            let _ = line.paint(origin, height, TextAlign::Left, None, w, cx);
        }
    }
}
