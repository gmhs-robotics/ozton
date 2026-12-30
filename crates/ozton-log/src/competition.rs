use super::Value;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompetitionMode {
    Disabled,
    Autonomous,
    DriverControl,
}

impl CompetitionMode {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Disabled => "disabled",
            Self::Autonomous => "autonomous",
            Self::DriverControl => "driver_control",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompetitionSystem {
    Disconnected,
    FieldControl,
    CompetitionSwitch,
}

impl CompetitionSystem {
    const fn name(self) -> &'static str {
        match self {
            Self::Disconnected => "disconnected",
            Self::FieldControl => "field_control",
            Self::CompetitionSwitch => "competition_switch",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompetitionSource {
    Robot,
    Field,
}

impl CompetitionSource {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Robot => "robot",
            Self::Field => "field",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CompetitionStatus {
    pub mode: CompetitionMode,
    pub system: CompetitionSystem,
}

impl CompetitionStatus {
    pub const KIND: &str = "COMPETITION_STATUS";

    pub fn fields(self, source: CompetitionSource) -> [(&'static str, Value<'static>); 4] {
        [
            ("source", Value::Text(source.name())),
            ("mode", Value::Text(self.mode.name())),
            (
                "connected",
                Value::Bool(self.system != CompetitionSystem::Disconnected),
            ),
            ("system", Value::Text(self.system.name())),
        ]
    }
}

mod clock;
pub use clock::*;

impl Snapshot {
    pub fn fields(
        self,
        source: CompetitionSource,
    ) -> impl Iterator<Item = (&'static str, Value<'static>)> + Clone {
        self.status()
            .fields(source)
            .into_iter()
            .chain([
                ("selected_mode", Value::Text(self.selected().name())),
                ("enabled", Value::Bool(self.enabled())),
            ])
            .chain(self.clock.into_iter().flat_map(MatchClock::fields))
    }
}

impl MatchClock {
    pub fn fields(self) -> impl Iterator<Item = (&'static str, Value<'static>)> + Clone {
        [
            ("stage", Value::Text(self.stage.name())),
            ("elapsed_ms", Value::Unsigned(self.elapsed_ms)),
        ]
        .into_iter()
        .chain(
            self.remaining_ms
                .map(|ms| ("remaining_ms", Value::Unsigned(ms))),
        )
    }
}
