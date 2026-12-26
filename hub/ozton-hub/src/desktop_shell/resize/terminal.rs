use super::Model;

/// Effective dock geometry in scaled UI units. Automatic fitting must not
/// overwrite the preferred height or change the starting point of a drag.
pub(in crate::desktop_shell) struct TerminalSize {
    pub height: f32,
    pub limit: f32,
    pub overlay: bool,
}

impl TerminalSize {
    pub fn resolve(model: &Model, window_height: f32) -> Self {
        Self::fit(
            window_height / model.prefs.ui_scale(),
            model.prefs.terminal_height(),
            model.terminal.maximized,
        )
    }

    fn fit(viewport: f32, preferred: f32, maximized: bool) -> Self {
        const SHELL_BARS: f32 = 48. + 48.;
        const FIELD_BARS: f32 = 44. + 56.;
        const MIN_SCENE: f32 = 144.;
        const MIN_TERMINAL: f32 = 120.;
        let available = viewport - SHELL_BARS;
        let limit = (available - FIELD_BARS - MIN_SCENE).max(MIN_TERMINAL);
        let overlay = maximized || available < FIELD_BARS + MIN_TERMINAL + 96.;
        let height = if maximized {
            available.max(MIN_TERMINAL)
        } else {
            preferred.clamp(MIN_TERMINAL, limit)
        };
        Self {
            height,
            limit,
            overlay,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn short_windows_preserve_the_field_and_restore_the_requested_height() {
        let fit = |height| TerminalSize::fit(height, 240., false);
        assert_eq!(fit(460.).height, 120.);
        assert_eq!(fit(720.).height, 240.);
        assert_eq!(TerminalSize::fit(1440., 900., false).height, 900.);
        for height in [420., 460., 540., 720., 960.] {
            let size = fit(height);
            assert!(!size.overlay);
            assert!(height - 196. - size.height >= 96.);
        }
        assert!(fit(340.).overlay);
        assert!(TerminalSize::fit(460., 240., true).overlay);
    }
}
