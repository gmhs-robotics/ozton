use super::*;

impl<A: Copy + 'static> RouteMenu<A> {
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

    pub(super) fn draw(&mut self) {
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
        let tab_width = width / 6;
        for (index, label) in ["RED", "BLUE", "LEFT", "RIGHT", "MATCH", "SKILLS"]
            .into_iter()
            .enumerate()
        {
            let x = index as i16 * tab_width;
            let selected = match index {
                0 | 1 => self.field == 0 && self.alliance == index,
                2 | 3 => self.side == index - 2,
                _ => self.field == index - 4,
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
            Self::text(&mut self.display, label, x + 8, 12, text_color);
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
        let has_fault = self.enabled && self.ports.as_ref().is_some_and(|ports| ports.faults() > 0);
        let end = status
            .char_indices()
            .nth(if has_fault { 26 } else { 32 })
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
            && ports.faults() > 0
        {
            let faults = ports.faults();
            let label = format!("! {faults} port(s) bad");
            self.display.fill(
                &Rect::new(
                    [width * 2 / 3, Self::STATUS],
                    [width - 2, Display::VERTICAL_RESOLUTION - 2],
                ),
                Color::new(140, 28, 34),
            );
            Self::text(
                &mut self.display,
                &label,
                width * 2 / 3 + 6,
                Self::STATUS + 3,
                Color::new(255, 220, 220),
            );
        }
        self.display.render();
        self.dirty = false;
    }
}
