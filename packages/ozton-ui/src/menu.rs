//! Stock competition route selector with alliance and match/skills filters.
use vexide::{
    color::Color,
    competition::{self, CompetitionMode},
    display::{Display, Font, FontFamily, FontSize, Rect, Text, TouchState},
};

use crate::selector::{Background, SimpleSelectTheme};

/// A selector owns presentation while the competition runtime owns route dispatch.
pub trait RouteSelector<A> {
    fn action(&self) -> A;
    fn poll(&mut self, selection_enabled: bool) -> Option<A>;
    fn status(&mut self, message: &str);
}

/// Prebound actions indexed by [match, skills][red, blue].
/// None means the route is unavailable for that combination.
pub struct RouteChoice<A> {
    pub label: &'static str,
    pub action: A,
    pub variants: [[Option<A>; 2]; 2],
}

pub struct RouteMenu<A: Copy + 'static> {
    display: Display,
    routes: Vec<RouteChoice<A>>,
    empty: A,
    theme: SimpleSelectTheme,
    background: Option<Background>,
    alliance: usize,
    field: usize,
    selected: Option<usize>,
    page: usize,
    last_press: i32,
    enabled: bool,
    dirty: bool,
    status: String,
}

impl<A: Copy + 'static> RouteMenu<A> {
    const HEADER: i16 = 44;
    const ROW: i16 = 34;
    const PAGE_SIZE: usize = 4;
    const NAV: i16 = Self::HEADER + Self::ROW * Self::PAGE_SIZE as i16;
    const STATUS: i16 = 210;

    pub(crate) fn with_style(
        mut display: Display,
        routes: impl IntoIterator<Item = RouteChoice<A>>,
        empty: A,
        theme: SimpleSelectTheme,
        background: Option<Background>,
    ) -> Self {
        display.set_render_mode(vexide::display::RenderMode::DoubleBuffered);
        let last_press = display.touch_status().press_count;
        let mut menu = Self {
            display,
            routes: routes.into_iter().collect(),
            empty,
            theme,
            background,
            alliance: 0,
            field: 0,
            selected: None,
            page: 0,
            last_press,
            enabled: competition::mode() == CompetitionMode::Disabled,
            dirty: true,
            status: String::new(),
        };
        menu.select_first();
        menu.draw();
        menu
    }

    fn visible(&self) -> impl Iterator<Item = (usize, &RouteChoice<A>)> {
        self.routes
            .iter()
            .enumerate()
            .filter(|(_, route)| route.variants[self.field][self.alliance].is_some())
    }

    fn select_first(&mut self) {
        let selected = self.visible().next().map(|(index, _)| index);
        self.selected = selected;
        self.page = 0;
        self.status.clear();
        self.dirty = true;
    }

    fn action(&self) -> A {
        self.selected
            .and_then(|index| self.routes.get(index))
            .and_then(|route| route.variants[self.field][self.alliance])
            .unwrap_or(self.empty)
    }

    fn touch(&mut self, x: i16, y: i16) -> bool {
        if !(0..Display::HORIZONTAL_RESOLUTION).contains(&x) || y < 0 {
            return false;
        }
        if y < Self::HEADER {
            let tab = (x / (Display::HORIZONTAL_RESOLUTION / 4)) as usize;
            if tab < 2 && self.field == 0 && tab != self.alliance {
                self.alliance = tab;
                self.select_first();
                return true;
            }
            if (2..4).contains(&tab) && tab - 2 != self.field {
                self.field = tab - 2;
                self.select_first();
                return true;
            }
        } else if y < Self::NAV {
            let row = ((y - Self::HEADER) / Self::ROW) as usize;
            let selected = self
                .visible()
                .nth(self.page * Self::PAGE_SIZE + row)
                .map(|(i, _)| i);
            if let Some(index) = selected {
                self.selected = Some(index);
                self.status.clear();
                self.dirty = true;
                return true;
            }
        } else if y < Self::STATUS {
            let last = self.visible().count().saturating_sub(1) / Self::PAGE_SIZE;
            let page = if x < Display::HORIZONTAL_RESOLUTION / 2 {
                self.page.saturating_sub(1)
            } else {
                (self.page + 1).min(last)
            };
            if page != self.page {
                self.page = page;
                self.dirty = true;
            }
        }
        false
    }

    fn text(display: &mut Display, text: &str, x: i16, y: i16, color: Color) {
        display.draw_text(
            &Text::from_string(
                text,
                Font::new(FontSize::MEDIUM, FontFamily::Proportional),
                [x, y],
            ),
            color,
            None,
        );
    }

    fn draw(&mut self) {
        let width = Display::HORIZONTAL_RESOLUTION;
        let theme = self.theme;
        let area = Rect::new([0, 0], [width, Display::VERTICAL_RESOLUTION]);
        self.display.fill(&area, theme.background_default);
        if let Some(background) = self.background {
            background(&mut self.display, area, theme.background_default);
        }
        let white = Color::new(255, 255, 255);
        let tab_width = width / 4;
        for (index, label) in ["RED", "BLUE", "MATCH", "SKILLS"].into_iter().enumerate() {
            let x = index as i16 * tab_width;
            let selected = if index < 2 {
                self.field == 0 && self.alliance == index
            } else {
                self.field == index - 2
            };
            let color = match (index, selected, self.field) {
                (0, true, _) => Color::new(183, 40, 48),
                (1, true, _) => Color::new(35, 95, 195),
                (0, false, 0) => Color::new(80, 28, 32),
                (1, false, 0) => Color::new(25, 43, 86),
                (_, true, _) => theme.background_selected,
                _ => theme.background_active,
            };
            let rect = Rect::new([x + 2, 2], [x + tab_width - 2, Self::HEADER - 4]);
            self.display.fill(&rect, color);
            let text_color = if index < 2 && self.field == 1 {
                theme.text_default
            } else {
                white
            };
            Self::text(&mut self.display, label, x + 12, 12, text_color);
            if selected {
                let marker = Rect::new(
                    [x + 4, Self::HEADER - 7],
                    [x + tab_width - 4, Self::HEADER - 4],
                );
                self.display.fill(&marker, white);
            }
        }
        // Copy only the visible labels, avoiding any allocation on redraw.
        let mut rows = [None; 4];
        for (slot, (index, route)) in rows.iter_mut().zip(
            self.visible()
                .skip(self.page * Self::PAGE_SIZE)
                .take(Self::PAGE_SIZE),
        ) {
            *slot = Some((index, route.label));
        }
        for (row, item) in rows.into_iter().enumerate() {
            if let Some((index, label)) = item {
                let y = Self::HEADER + row as i16 * Self::ROW;
                let selected = self.selected == Some(index);
                if selected {
                    self.display.fill(
                        &Rect::new([3, y + 1], [width - 3, y + Self::ROW - 1]),
                        theme.background_selected,
                    );
                }
                let end = label.char_indices().nth(28).map_or(label.len(), |(i, _)| i);
                Self::text(
                    &mut self.display,
                    &label[..end],
                    12,
                    y + 7,
                    if selected {
                        theme.text_selected
                    } else {
                        theme.text_default
                    },
                );
            }
        }
        let count = self.visible().count();
        if count == 0 {
            Self::text(
                &mut self.display,
                "No routes available",
                12,
                Self::HEADER + 12,
                theme.text_default,
            );
        }
        if count > Self::PAGE_SIZE {
            Self::text(
                &mut self.display,
                "Prev",
                12,
                Self::NAV + 5,
                theme.text_default,
            );
            Self::text(
                &mut self.display,
                "Next",
                width / 2 + 12,
                Self::NAV + 5,
                theme.text_default,
            );
        }
        let status = if !self.status.is_empty() {
            self.status.as_str()
        } else if self.selected.is_none() {
            "Portable | Autonomous disabled"
        } else {
            "Portable | Route selected"
        };
        let end = status
            .char_indices()
            .nth(32)
            .map_or(status.len(), |(i, _)| i);
        Self::text(
            &mut self.display,
            &status[..end],
            8,
            Self::STATUS + 3,
            theme.text_default,
        );
        self.display.render();
        self.dirty = false;
    }
}

impl<A: Copy + 'static> RouteSelector<A> for RouteMenu<A> {
    fn action(&self) -> A {
        RouteMenu::action(self)
    }

    fn poll(&mut self, selection_enabled: bool) -> Option<A> {
        let enabled = selection_enabled && competition::mode() == CompetitionMode::Disabled;
        let mut changed = false;
        if enabled != self.enabled {
            self.enabled = enabled;
            self.dirty = true;
            self.last_press = self.display.touch_status().press_count;
        }
        if enabled {
            let touch = self.display.touch_status();
            if touch.press_count != self.last_press
                && matches!(touch.state, TouchState::Pressed | TouchState::Held)
            {
                changed = self.touch(touch.point.x, touch.point.y);
            }
            self.last_press = touch.press_count;
        }
        if self.dirty {
            self.draw();
        }
        changed.then(|| self.action())
    }

    fn status(&mut self, message: &str) {
        if self.status != message {
            self.status.clear();
            self.status.push_str(message);
            self.dirty = true;
        }
    }
}
