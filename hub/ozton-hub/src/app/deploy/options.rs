//! Per-transfer settings. Project defaults and staged artifacts stay intact.
use super::{selection::channel, Deployment, Operation};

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

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct NextUpload {
    pub slot: Option<u8>,
    pub cold: Option<bool>,
    pub logging: Option<bool>,
}

impl Deployment {
    pub(crate) fn upload_slot(&self) -> u8 {
        self.next.slot.unwrap_or_else(|| self.target_slot())
    }

    pub(crate) fn preset_available(&self) -> bool {
        self.firmware.as_ref().is_some_and(|f| f.logging_available)
    }

    pub(super) fn capture_blocked(&self) -> Option<&'static str> {
        if self.next.logging == Some(false) {
            Some("Choose project logging or Preset in the Upload menu to connect")
        } else if !self.preset_available() && self.channel_count() == 0 {
            Some("Select logging channels in Firmware before connecting")
        } else {
            None
        }
    }

    pub(super) fn build_options(&mut self, op: Operation) -> (Vec<String>, bool, u8, bool) {
        let next = match op {
            Operation::BuildAndUpload | Operation::BuildUploadAndRun(_) => {
                std::mem::take(&mut self.next)
            }
            Operation::Build | Operation::Upload => NextUpload::default(),
        };
        let mut features = self.features.clone();
        if next.logging.is_some() {
            features.retain(|f| !channel(f));
        }
        let mut logging = next.logging.unwrap_or(self.logging);
        if matches!(op, Operation::BuildUploadAndRun(RunMode::Connect))
            && next.logging.is_none()
            && !features.iter().any(|f| channel(f))
            && self.preset_available()
        {
            logging = true;
        }
        (
            features,
            logging,
            next.slot.unwrap_or_else(|| self.target_slot()),
            next.cold.unwrap_or(self.cold),
        )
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
    fn connect_enables_the_preset_for_this_run_only() {
        let firmware = serde_json::from_value(serde_json::json!({
            "package": "test", "binary": "test", "name": "test", "description": "",
            "slot": 1, "icon": "", "differential": true, "compress": true,
            "logging_available": true
        }))
        .unwrap();
        let mut d = Deployment {
            firmware: Some(firmware),
            ..Default::default()
        };
        assert!(d.capture_blocked().is_none());
        assert!(
            d.build_options(Operation::BuildUploadAndRun(RunMode::Connect))
                .1
        );
        assert!(
            !d.build_options(Operation::BuildUploadAndRun(RunMode::Run))
                .1
        );
        assert!(!d.logging);
    }

    #[test]
    fn capture_requires_logging_and_honors_explicit_off() {
        let mut d = Deployment::default();
        assert!(d.capture_blocked().is_some());
        d.features.push("ozton/log-motion".into());
        assert!(d.capture_blocked().is_none());
        d.next.logging = Some(false);
        assert!(d.capture_blocked().is_some());
        assert_eq!(d.next.logging, Some(false));
    }

    #[test]
    fn overrides_apply_once_to_fresh_transfers_only() {
        let mut d = Deployment {
            features: vec!["default".into(), "ozton/log-events".into()],
            slot: 2,
            next: NextUpload {
                slot: Some(6),
                cold: Some(true),
                logging: Some(false),
            },
            ..Default::default()
        };
        for op in [Operation::Build, Operation::Upload] {
            assert_eq!(d.build_options(op), (d.features.clone(), false, 2, false));
            assert_eq!(d.upload_slot(), 6);
        }
        assert_eq!(
            d.build_options(Operation::BuildAndUpload),
            (vec!["default".to_owned()], false, 6, true)
        );
        assert_eq!(
            d.build_options(Operation::BuildUploadAndRun(RunMode::Connect)),
            (d.features.clone(), false, 2, false)
        );
    }
}
