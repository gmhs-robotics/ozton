use super::{App, Artifact, Deployment};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(super) enum FirmwareView {
    #[default]
    Build,
    Staged,
    Programs,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum LoggingChoice {
    Off,
    Preset,
    Custom,
    IncludePreset(bool),
}

pub(super) fn channel(feature: &str) -> bool {
    feature
        .split_once('/')
        .is_some_and(|(_, f)| f.starts_with("log-"))
}

impl Deployment {
    pub(super) fn selected_build(&self) -> Option<&Artifact> {
        let id = self.selected.as_ref()?;
        self.artifacts.iter().find(|a| &a.id == id)
    }

    pub(super) fn channel_count(&self) -> usize {
        self.features.iter().filter(|f| channel(f)).count()
    }

    pub(super) fn logging_choice(&self) -> LoggingChoice {
        if self.custom_logging || self.channel_count() > 0 {
            LoggingChoice::Custom
        } else if self.logging {
            LoggingChoice::Preset
        } else {
            LoggingChoice::Off
        }
    }

    fn choose_logging(&mut self, choice: LoggingChoice) {
        use LoggingChoice::*;
        self.custom_logging = matches!(choice, Custom | IncludePreset(_));
        match choice {
            Off | Preset => {
                self.logging = choice == Preset;
                self.features.retain(|f| !channel(f));
            }
            IncludePreset(on) => self.logging = on,
            Custom => {}
        }
    }
}

impl App {
    pub(crate) fn set_logging_choice(&mut self, choice: LoggingChoice) {
        let Some(project) = &mut self.project else {
            return;
        };
        self.deployment.choose_logging(choice);
        if choice == LoggingChoice::Custom {
            self.deployment.advanced_settings = true;
            return;
        }
        project.firmware.logging = Some(self.deployment.logging);
        project
            .firmware
            .features
            .clone_from(&self.deployment.features);
        self.dirty = true;
    }

    // A staged transfer reads immutable bytes, so draft source changes need no rebuild.
    pub(crate) fn staged_upload_blocked(&self, artifact: Option<&str>) -> Option<&'static str> {
        if self.updating_sdk {
            return Some("Wait for the SDK update to finish");
        }
        if let Err(reason) = self.slot_port() {
            return Some(reason.0);
        }
        let id = artifact.or(self.deployment.selected.as_deref());
        (!self
            .deployment
            .artifacts
            .iter()
            .any(|a| Some(a.id.as_str()) == id))
        .then_some("Select a staged build to upload.")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn explicit_modes_replace_only_diagnostic_requests() {
        let mut d = Deployment {
            logging: true,
            features: vec!["sdk/log-path".into(), "default".into()],
            ..Default::default()
        };
        assert!(d.logging_choice() == LoggingChoice::Custom);
        d.choose_logging(LoggingChoice::IncludePreset(false));
        assert_eq!(d.channel_count(), 1);
        d.choose_logging(LoggingChoice::Off);
        assert!(!d.logging);
        assert_eq!(d.features, ["default"]);
        d.choose_logging(LoggingChoice::Preset);
        assert!(d.logging);
        assert_eq!(d.features, ["default"]);
    }
}
