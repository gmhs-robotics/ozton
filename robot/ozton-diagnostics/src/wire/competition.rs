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
    Simulation,
}

impl CompetitionSource {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Robot => "robot",
            Self::Simulation => "simulation",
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
