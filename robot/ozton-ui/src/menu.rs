//! Stock competition route selector with alliance and match/skills filters.
use std::time::{Duration, Instant};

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

/// Prebound actions indexed by `[match=0, skills=1][red=0, blue=1][left=0, right=1]`.
/// `None` means the route is unavailable for that combination.
pub struct RouteChoice<A> {
    pub label: &'static str,
    pub action: A,
    pub variants: [[[Option<A>; 2]; 2]; 2],
}

mod ports;
pub use ports::{ExpectedPort, PortDevice};
use ports::{PortInventory, PortState};
mod drawing;

pub struct RouteMenu<A: Copy + 'static> {
    display: Display,
    routes: Vec<RouteChoice<A>>,
    empty: A,
    theme: SimpleSelectTheme,
    background: Option<Background>,
    alliance: usize,
    side: usize,
    field: usize,
    selected: Option<usize>,
    page: usize,
    last_press: i32,
    enabled: bool,
    dirty: bool,
    status: String,
    ports: Option<PortInventory>,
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
            alliance: 1,
            side: 1,
            field: 0,
            selected: None,
            page: 0,
            last_press,
            enabled: competition::mode() == CompetitionMode::Disabled,
            dirty: true,
            status: String::new(),
            ports: None,
        };
        menu.select_first();
        menu.draw();
        menu
    }

    pub(crate) fn with_port_inventory(mut self, wiring: Option<&'static [ExpectedPort]>) -> Self {
        self.ports = wiring.map(PortInventory::new);
        self.dirty = true;
        self
    }

    fn visible(&self) -> impl Iterator<Item = (usize, &RouteChoice<A>)> {
        self.routes
            .iter()
            .enumerate()
            .filter(|(_, route)| route.variants[self.field][self.alliance][self.side].is_some())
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
            .and_then(|route| route.variants[self.field][self.alliance][self.side])
            .unwrap_or(self.empty)
    }

    fn touch(&mut self, x: i16, y: i16) -> bool {
        if !(0..Display::HORIZONTAL_RESOLUTION).contains(&x) || y < 0 {
            return false;
        }
        if let Some(ports) = &mut self.ports {
            if ports.open && y >= Self::STATUS && x >= Display::HORIZONTAL_RESOLUTION * 2 / 3 {
                ports.open = false;
                self.dirty = true;
                return false;
            }
            if !ports.open
                && ports.faults() > 0
                && y >= Self::STATUS
                && x >= Display::HORIZONTAL_RESOLUTION * 2 / 3
            {
                ports.open = true;
                self.dirty = true;
                return false;
            }
            if ports.open {
                return false;
            }
        }
        if y < Self::HEADER {
            let tab = (x / (Display::HORIZONTAL_RESOLUTION / 6)) as usize;
            match tab {
                0 | 1 if self.field == 0 && tab != self.alliance => {
                    self.alliance = tab;
                    self.select_first();
                    return true;
                }
                2 | 3 if tab - 2 != self.side => {
                    self.side = tab - 2;
                    self.select_first();
                    return true;
                }
                4 | 5 if tab - 4 != self.field => {
                    self.field = tab - 4;
                    self.select_first();
                    return true;
                }
                _ => {}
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
            if enabled && let Some(ports) = &mut self.ports {
                ports.reset();
            }
        }
        if enabled {
            if let Some(ports) = &mut self.ports {
                self.dirty |= ports.scan();
            }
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
