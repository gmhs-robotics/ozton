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

/// Prebound actions indexed by [match, skills][red, blue].
/// None means the route is unavailable for that combination.
pub struct RouteChoice<A> {
    pub label: &'static str,
    pub action: A,
    pub variants: [[Option<A>; 2]; 2],
}

/// Expected device type on a V5 smart port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PortDevice {
    Motor,
    Rotation,
    Inertial,
    Distance,
    Radio,
}

#[cfg_attr(not(target_os = "vexos"), allow(dead_code))]
impl PortDevice {
    const fn code(self) -> u32 {
        match self {
            Self::Motor => 2,
            Self::Rotation => 4,
            Self::Inertial => 6,
            Self::Distance => 7,
            Self::Radio => 8,
        }
    }

    const fn checks_packets(self) -> bool {
        matches!(self, Self::Rotation | Self::Inertial | Self::Distance)
    }
}

/// Application-owned wiring description. Port numbers are one-based.
#[derive(Clone, Copy, Debug)]
pub struct ExpectedPort {
    pub port: u8,
    pub device: PortDevice,
    pub label: &'static str,
}

impl ExpectedPort {
    pub const fn new(port: u8, device: PortDevice, label: &'static str) -> Self {
        Self {
            port,
            device,
            label,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(not(target_os = "vexos"), allow(dead_code))]
enum PortState {
    Empty,
    Connected,
    Checking,
    Stale,
    Missing,
    Wrong,
    Unexpected,
    Unavailable,
}

impl PortState {
    #[cfg_attr(not(target_os = "vexos"), allow(dead_code))]
    fn classify(expected: Option<PortDevice>, actual: u32, packet: Option<bool>) -> Self {
        match expected {
            None if actual == 0 => Self::Empty,
            None => Self::Unexpected,
            Some(_) if actual == 0 => Self::Missing,
            Some(kind) if kind.code() != actual => Self::Wrong,
            Some(kind) if kind.checks_packets() => match packet {
                Some(true) => Self::Connected,
                Some(false) => Self::Stale,
                None => Self::Checking,
            },
            Some(_) => Self::Connected,
        }
    }

    const fn fault(self) -> bool {
        matches!(
            self,
            Self::Missing | Self::Wrong | Self::Stale | Self::Unavailable
        )
    }

    const fn text(self) -> &'static str {
        match self {
            Self::Empty => "Empty",
            Self::Connected => "OK",
            Self::Checking => "Checking",
            Self::Stale => "No packets",
            Self::Missing => "Missing",
            Self::Wrong => "Wrong type",
            Self::Unexpected => "Unexpected",
            Self::Unavailable => "Unavailable",
        }
    }

    const fn color(self) -> Color {
        match self {
            Self::Connected => Color::new(110, 224, 155),
            Self::Empty => Color::new(145, 145, 145),
            Self::Checking | Self::Unexpected => Color::new(255, 194, 90),
            _ => Color::new(255, 115, 115),
        }
    }
}

struct PortInventory {
    expected: [Option<ExpectedPort>; 21],
    state: [PortState; 21],
    actual: [u32; 21],
    timestamp: [Option<u32>; 21],
    last_packet: [Option<Instant>; 21],
    seen_packet: [bool; 21],
    last_scan: Option<Instant>,
    open: bool,
}

impl PortInventory {
    fn new(wiring: &'static [ExpectedPort]) -> Self {
        let mut expected = [None; 21];
        for &entry in wiring {
            if (1..=21).contains(&entry.port) {
                expected[usize::from(entry.port - 1)] = Some(entry);
            }
        }
        Self {
            expected,
            state: [PortState::Checking; 21],
            actual: [0; 21],
            timestamp: [None; 21],
            last_packet: [None; 21],
            seen_packet: [false; 21],
            last_scan: None,
            open: true,
        }
    }

    fn reset(&mut self) {
        self.last_scan = None;
        self.timestamp = [None; 21];
        self.last_packet = [None; 21];
        self.seen_packet = [false; 21];
        self.state = [PortState::Checking; 21];
    }

    fn scan(&mut self) -> bool {
        // Never poll the hardware in an enabled competition mode.
        if competition::mode() != CompetitionMode::Disabled {
            return false;
        }
        let now = Instant::now();
        if self
            .last_scan
            .is_some_and(|last| now.saturating_duration_since(last) < Duration::from_millis(250))
        {
            return false;
        }
        self.last_scan = Some(now);
        let old = self.state;
        let old_actual = self.actual;
        #[cfg(target_os = "vexos")]
        {
            use vex_sdk::{
                V5_DeviceType, V5_MAX_DEVICE_PORTS, vexDeviceGetByIndex, vexDeviceGetStatus,
                vexDeviceGetTimestamp,
            };
            let mut devices = [V5_DeviceType::kDeviceTypeNoSensor; V5_MAX_DEVICE_PORTS];
            // SAFETY: this is a read-only SDK inventory with the SDK-sized buffer.
            // No duplicate SmartPort owners are constructed.
            let count = unsafe { vexDeviceGetStatus(devices.as_mut_ptr()) };
            if count < 0 {
                self.state = [PortState::Unavailable; 21];
                return old != self.state;
            }
            for (i, device) in devices.iter().take(21).enumerate() {
                if competition::mode() != CompetitionMode::Disabled {
                    break;
                }
                let actual = device.0 as u32;
                self.actual[i] = actual;
                let expected = self.expected[i].map(|entry| entry.device);
                let mut packet = None;
                if expected.is_some_and(|kind| kind.code() == actual && kind.checks_packets()) {
                    // SAFETY: valid smart-port index and matching device table entry.
                    // Read packet timestamp only; do not modify the device.
                    let stamp = unsafe {
                        let handle = vexDeviceGetByIndex(i as u32);
                        (!handle.is_null()).then(|| vexDeviceGetTimestamp(handle))
                    };
                    if let Some(stamp) = stamp {
                        if self.timestamp[i].is_some_and(|last| last != stamp) {
                            self.last_packet[i] = Some(now);
                            self.seen_packet[i] = true;
                            packet = Some(true);
                        } else if let Some(last) = self.last_packet[i] {
                            if now.saturating_duration_since(last) >= Duration::from_secs(1) {
                                packet = Some(false);
                            } else if self.seen_packet[i] {
                                packet = Some(true);
                            }
                        }
                        if self.timestamp[i].is_none() {
                            self.last_packet[i] = Some(now);
                        }
                        self.timestamp[i] = Some(stamp);
                    } else {
                        packet = Some(false);
                    }
                } else {
                    self.timestamp[i] = None;
                    self.last_packet[i] = None;
                    self.seen_packet[i] = false;
                }
                self.state[i] = PortState::classify(expected, actual, packet);
            }
        }
        #[cfg(not(target_os = "vexos"))]
        {
            self.state = [PortState::Unavailable; 21];
        }
        old != self.state || old_actual != self.actual
    }

    fn faults(&self) -> usize {
        self.expected
            .iter()
            .zip(self.state)
            .filter(|(expected, state)| expected.is_some() && state.fault())
            .count()
    }

    fn pending(&self) -> usize {
        self.expected
            .iter()
            .zip(self.state)
            .filter(|(expected, state)| expected.is_some() && *state == PortState::Checking)
            .count()
    }

    fn device_label(code: u32) -> &'static str {
        match code {
            0 => "Unused",
            2 => "Motor",
            4 => "Rotation",
            6 => "Inertial",
            7 => "Distance",
            8 => "Radio",
            11 => "Vision",
            12 => "ADI",
            16 => "Optical",
            20 => "GPS",
            29 => "AI Vision",
            _ => "Other",
        }
    }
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
            alliance: 0,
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
        if let Some(ports) = &mut self.ports {
            if y >= Self::STATUS && x >= Display::HORIZONTAL_RESOLUTION * 2 / 3 {
                ports.open = !ports.open;
                self.dirty = true;
                return false;
            }
            if ports.open {
                return false;
            }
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

    fn draw_ports(&mut self) {
        let Some(ports) = &self.ports else {
            return;
        };
        let width = Display::HORIZONTAL_RESOLUTION;
        let theme = self.theme;
        self.display.fill(
            &Rect::new([0, 0], [width, Display::VERTICAL_RESOLUTION]),
            theme.background_default,
        );
        let faults = ports.faults();
        let title = if faults != 0 {
            format!("SMART PORTS | {faults} fault(s)")
        } else if ports.pending() != 0 {
            "SMART PORTS | Checking".into()
        } else {
            "SMART PORTS | All expected OK".into()
        };
        Self::text(
            &mut self.display,
            &title,
            8,
            5,
            if faults == 0 {
                theme.text_default
            } else {
                PortState::Missing.color()
            },
        );
        let col_width = width / 3;
        for i in 0..21 {
            let x = (i / 7) as i16 * col_width;
            let y = 27 + (i % 7) as i16 * 25;
            let state = ports.state[i];
            let label = ports.expected[i]
                .map_or(PortInventory::device_label(ports.actual[i]), |entry| {
                    entry.label
                });
            let end = label
                .char_indices()
                .nth(12)
                .map_or(label.len(), |(offset, _)| offset);
            self.display.fill(
                &Rect::new([x + 2, y], [x + col_width - 2, y + 23]),
                Color::new(41, 41, 41),
            );
            let line = format!("{:02} {}", i + 1, &label[..end]);
            self.display.draw_text(
                &Text::from_string(
                    &line,
                    Font::new(FontSize::SMALL, FontFamily::Proportional),
                    [x + 5, y + 1],
                ),
                theme.text_default,
                None,
            );
            let detail = if state == PortState::Wrong {
                format!("Wrong: {}", PortInventory::device_label(ports.actual[i]))
            } else {
                state.text().into()
            };
            self.display.draw_text(
                &Text::from_string(
                    &detail,
                    Font::new(FontSize::SMALL, FontFamily::Monospace),
                    [x + 5, y + 12],
                ),
                state.color(),
                None,
            );
        }
        self.display.fill(
            &Rect::new(
                [width * 2 / 3, Self::STATUS],
                [width - 2, Display::VERTICAL_RESOLUTION - 2],
            ),
            theme.background_active,
        );
        Self::text(
            &mut self.display,
            "Routes",
            width * 2 / 3 + 8,
            Self::STATUS + 3,
            theme.text_selected,
        );
        Self::text(
            &mut self.display,
            "Disabled-only check",
            8,
            Self::STATUS + 3,
            theme.text_default,
        );
        self.display.render();
        self.dirty = false;
    }

    fn draw(&mut self) {
        if self.enabled && self.ports.as_ref().is_some_and(|ports| ports.open) {
            self.draw_ports();
            return;
        }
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
            .nth(if self.enabled && self.ports.is_some() {
                26
            } else {
                32
            })
            .map_or(status.len(), |(i, _)| i);
        Self::text(
            &mut self.display,
            &status[..end],
            8,
            Self::STATUS + 3,
            theme.text_default,
        );
        if self.enabled
            && let Some(ports) = &self.ports
        {
            let faults = ports.faults();
            let label = if faults != 0 {
                format!("Ports: {faults} bad")
            } else if ports.pending() != 0 {
                "Ports: checking".into()
            } else {
                "Ports: OK".into()
            };
            self.display.fill(
                &Rect::new(
                    [width * 2 / 3, Self::STATUS],
                    [width - 2, Display::VERTICAL_RESOLUTION - 2],
                ),
                theme.background_active,
            );
            Self::text(
                &mut self.display,
                &label,
                width * 2 / 3 + 5,
                Self::STATUS + 3,
                if faults != 0 {
                    PortState::Missing.color()
                } else {
                    theme.text_selected
                },
            );
        }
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

#[cfg(test)]
mod port_tests {
    use super::*;

    #[test]
    fn distinguishes_missing_wrong_type_and_stalled_tracking() {
        let expected = Some(PortDevice::Distance);
        assert_eq!(PortState::classify(expected, 0, None), PortState::Missing);
        assert_eq!(PortState::classify(expected, 2, None), PortState::Wrong);
        assert_eq!(PortState::classify(expected, 7, None), PortState::Checking);
        assert_eq!(
            PortState::classify(expected, 7, Some(false)),
            PortState::Stale
        );
        assert_eq!(
            PortState::classify(expected, 7, Some(true)),
            PortState::Connected
        );
        assert_eq!(PortState::classify(None, 0, None), PortState::Empty);
        assert_eq!(PortState::classify(None, 2, None), PortState::Unexpected);
    }
}
