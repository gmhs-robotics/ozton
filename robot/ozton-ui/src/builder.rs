use vexide::display::{Display, Font, FontFamily, FontSize, Rect, Text};

use crate::{
    RouteChoice, RouteMenu, RouteSelector,
    menu::ExpectedPort,
    selector::{Background, SimpleSelectTheme, THEME_DARK},
};

/// A competition UI component that turns the runtime's routes into a selector.
pub trait RouteUi<A> {
    /// Present routes with their available alliance and competition selections.
    fn into_selector(
        self,
        routes: impl Iterator<Item = RouteChoice<A>>,
        empty: A,
    ) -> impl RouteSelector<A> + 'static;
}

/// A configured Brain UI, ready to attach to the competition runtime.
pub struct Ui(UiBuilder);

impl Ui {
    pub fn builder(display: Display) -> UiBuilder {
        UiBuilder {
            display,
            theme: THEME_DARK,
            background: None,
            ports: None,
        }
    }

    /// Show a startup message with the configured theme and background before
    /// handing this UI to the competition runtime.
    pub fn show_initializing(&mut self, message: &str) {
        let UiBuilder {
            display,
            theme,
            background,
            ..
        } = &mut self.0;
        display.erase(theme.background_default);
        if let Some(draw) = background {
            draw(
                display,
                Rect::new(
                    [0, 0],
                    [Display::HORIZONTAL_RESOLUTION, Display::VERTICAL_RESOLUTION],
                ),
                theme.background_default,
            );
        }
        display.draw_text(
            &Text::from_string(
                message,
                Font::new(FontSize::MEDIUM, FontFamily::Proportional),
                [8, 12],
            ),
            theme.text_default,
            None,
        );
        display.render();
    }
}

/// Configures the stock Brain route selector.
#[must_use]
pub struct UiBuilder {
    display: Display,
    theme: SimpleSelectTheme,
    background: Option<Background>,
    ports: Option<&'static [ExpectedPort]>,
}

impl UiBuilder {
    pub fn with_theme(mut self, theme: SimpleSelectTheme) -> Self {
        self.theme = theme;
        self
    }

    pub fn with_background(mut self, draw: Background) -> Self {
        self.background = Some(draw);
        self
    }

    /// Show a non-blocking warning if any configured port is disconnected or faulty.
    /// Hardware scans occur only during Disabled mode.
    pub fn with_port_inventory(mut self, wiring: &'static [ExpectedPort]) -> Self {
        self.ports = Some(wiring);
        self
    }

    /// Alias for [`Self::with_port_inventory`].
    pub fn with_ports(self, wiring: &'static [ExpectedPort]) -> Self {
        self.with_port_inventory(wiring)
    }

    pub fn build(self) -> Ui {
        Ui(self)
    }
}

impl<A: Copy + 'static> RouteUi<A> for Ui {
    fn into_selector(
        self,
        routes: impl Iterator<Item = RouteChoice<A>>,
        empty: A,
    ) -> impl RouteSelector<A> + 'static {
        let UiBuilder {
            display,
            theme,
            background,
            ports,
        } = self.0;
        RouteMenu::with_style(display, routes, empty, theme, background).with_port_inventory(ports)
    }
}

/// A custom selector factory receives exactly the registered routes in order.
/// The first choice is the default.
impl<A, F, S> RouteUi<A> for F
where
    F: FnOnce(Vec<(String, A)>) -> S,
    S: RouteSelector<A> + 'static,
{
    fn into_selector(
        self,
        routes: impl Iterator<Item = RouteChoice<A>>,
        _empty: A,
    ) -> impl RouteSelector<A> + 'static {
        let choices = routes
            .map(|route| (route.label.into(), route.action))
            .collect();
        self(choices)
    }
}
