//! A device, session or focus handoff must not replay held controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Destination {
    Hub,
    Robot,
    Release,
}

#[derive(Default)]
pub(super) struct Route {
    pub driving: Option<u64>,
    pub browsing: bool,
    pub wait_neutral: bool,
    previous: Option<Destination>,
}

impl Route {
    pub fn update(
        &mut self,
        driving: Option<u64>,
        workspace_active: bool,
        menu: bool,
        neutral: bool,
    ) -> Destination {
        if self.driving != driving {
            self.driving = driving;
            self.browsing = false;
            self.previous = None;
        }
        if driving.is_some()
            && workspace_active
            && menu
            && !self.wait_neutral
            && self.previous.is_some()
        {
            self.browsing = !self.browsing;
        }
        let target = if driving.is_some() && workspace_active && !self.browsing {
            Destination::Robot
        } else {
            Destination::Hub
        };
        if self.previous.replace(target) != Some(target) {
            self.wait_neutral = true;
        }
        if self.wait_neutral {
            self.wait_neutral = !neutral;
            return Destination::Release;
        }
        target
    }
}

#[cfg(test)]
mod tests {
    use super::{Destination::*, Route};

    #[test]
    fn driver_handoffs_require_release_even_across_modals_and_sessions() {
        let mut route = Route::default();
        let sim = Some(1);
        assert_eq!(route.update(sim, true, false, true), Release);
        assert_eq!(route.update(sim, true, false, false), Robot);
        assert_eq!(route.update(sim, false, false, false), Release);
        assert_eq!(route.update(sim, false, false, true), Release);
        assert_eq!(route.update(sim, false, false, false), Hub);
        assert_eq!(route.update(sim, true, false, false), Release);
        assert_eq!(route.update(sim, true, false, true), Release);
        assert_eq!(route.update(sim, true, false, false), Robot);
        assert_eq!(route.update(Some(2), true, false, false), Release);
    }

    #[test]
    fn browsing_survives_settings_until_explicit_resume() {
        let mut route = Route::default();
        let sim = Some(1);
        route.update(sim, true, false, true);
        assert_eq!(route.update(sim, true, true, true), Release);
        assert_eq!(route.update(sim, false, false, false), Hub);
        assert_eq!(route.update(sim, true, false, false), Hub);
        assert_eq!(route.update(sim, true, true, false), Release);
        assert_eq!(route.update(sim, true, false, true), Release);
        assert_eq!(route.update(sim, true, false, false), Robot);
    }
}
