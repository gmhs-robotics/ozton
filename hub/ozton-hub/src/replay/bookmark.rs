use super::{Replay, Vec2, Vec3};

/// Restore the operator's framing after a focused edit without replacing the replay.
pub(crate) struct Navigation {
    direction: Vec3,
    pan: Vec3,
    shift: Vec2,
    distance: f32,
    zoom: f32,
    orthographic: bool,
    adjusted: bool,
}

impl Replay {
    pub(crate) fn align(&mut self, normal: Vec3) {
        self.fit_view();
        self.orthographic = true;
        self.animate_to(normal);
    }
    pub(crate) fn navigation(&self) -> Navigation {
        let (right, up) = self.axes();
        Navigation {
            direction: right.cross(up).normalize(),
            pan: self.pan,
            shift: self.lens_shift,
            distance: self.distance,
            zoom: self.magnification,
            orthographic: self.orthographic,
            adjusted: self.user_adjusted,
        }
    }
    pub(crate) fn restore_navigation(&mut self, view: Navigation) {
        self.pan = view.pan;
        self.lens_shift = view.shift;
        self.distance = view.distance;
        self.magnification = view.zoom;
        self.orthographic = view.orthographic;
        self.user_adjusted = view.adjusted;
        self.animate_to(view.direction);
    }
}
