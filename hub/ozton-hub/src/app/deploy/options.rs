//! Launch choices share the same project firmware settings.
use super::Deployment;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(crate) enum RunMode {
    #[default]
    Run,
    Connect,
}

impl RunMode {
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Run => "Run",
            Self::Connect => "Run and Connect",
        }
    }
}

impl Deployment {
    pub(crate) fn preset_available(&self) -> bool {
        self.firmware.as_ref().is_some_and(|f| f.logging_available)
    }

    pub(super) fn capture_blocked(&self) -> Option<&'static str> {
        (!self.logging && self.channel_count() == 0)
            .then_some("Enable logging in Upload settings to connect")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn old_preferences_default_to_run_and_remember_connect() {
        use crate::app::preferences::Preferences;
        let mut prefs: Preferences = serde_json::from_str("{}").unwrap();
        assert_eq!(prefs.run_mode, RunMode::Run);
        prefs.run_mode = RunMode::Connect;
        let encoded = serde_json::to_vec(&prefs).unwrap();
        let restored: Preferences = serde_json::from_slice(&encoded).unwrap();
        assert_eq!(restored.run_mode, RunMode::Connect);
    }

    #[test]
    fn connect_uses_the_same_logging_selection_as_build_and_upload() {
        let mut d = Deployment::default();
        assert!(d.capture_blocked().is_some());
        d.features.push("default".into());
        assert!(d.capture_blocked().is_some());
        d.features.push("ozton/log-events".into());
        assert!(d.capture_blocked().is_none());
        d.features.clear();
        d.logging = true;
        assert!(d.capture_blocked().is_none());
    }
}
