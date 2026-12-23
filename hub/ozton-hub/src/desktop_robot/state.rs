//! Interactive state for the Robot setup sidebar and 3D viewport.
use crate::{desktop_shell::rail::RailItem, theme::Palette};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum RobotSection {
    #[default]
    Chassis,
    Hardware,
    Mechanics,
    AprilTags,
    Model,
}

impl RobotSection {
    pub(crate) const ALL: [Self; 5] = [
        Self::Chassis,
        Self::Hardware,
        Self::Mechanics,
        Self::AprilTags,
        Self::Model,
    ];

    pub(crate) fn from_index(idx: usize) -> Self {
        Self::ALL.get(idx).copied().unwrap_or(Self::Chassis)
    }

    pub(crate) fn index(self) -> usize {
        match self {
            Self::Chassis => 0,
            Self::Hardware => 1,
            Self::Mechanics => 2,
            Self::AprilTags => 3,
            Self::Model => 4,
        }
    }

    pub(crate) fn title(self) -> &'static str {
        match self {
            Self::Chassis => "Chassis & Origins",
            Self::Hardware => "Hardware & Ports",
            Self::Mechanics => "Mechanics & Bands",
            Self::AprilTags => "AprilTags",
            Self::Model => "CAD & Physics",
        }
    }

    pub(crate) fn rail_items(has_unwired: bool, has_tags: bool, p: Palette) -> [RailItem; 5] {
        [
            RailItem::new("ruler", "Chassis & Origins"),
            RailItem::new("chip", "Hardware & Ports").with_dot(has_unwired.then_some(p.yellow)),
            RailItem::new("link", "Mechanics & Rubber Bands"),
            RailItem::new("tag", "AprilTags (iPhone Tracking)")
                .with_dot(has_tags.then_some(p.accent)),
            RailItem::new("tune", "CAD, Replay & Physics"),
        ]
    }
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PickedCadPart {
    pub occurrence: Vec<String>,
    pub label: String,
    pub body_id: String,
    pub anchor_3d: glam::Vec3,
    pub center_drivetrain_m: [f64; 3],
    pub volume_m3: f64,
    pub min_thickness_m: f64,
    pub planar_area_m2: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum RobotSelection {
    /// Recognized CAD motor or sensor by component ID.
    CadComponent(String),
    /// Any clicked custom/structural CAD occurrence (e.g. polycarbonate sheet).
    CadPart(PickedCadPart),
    /// Surveyed / `robot.yaml` device by map key.
    SurveyedDevice(String),
    /// Selected rubber band ID.
    RubberBand(String),
    /// Selected polycarbonate component ID.
    Polycarbonate(String),
    /// Selected AprilTag index into `project.all_robot_tags()`.
    AprilTag(usize),
}

#[derive(Default)]
pub(crate) struct RobotInteraction {
    pub section: RobotSection,
    pub selection: Option<RobotSelection>,
    /// When linking a rubber band in the 3D viewport, holds the first mate connector ID.
    pub connecting_from: Option<String>,
    /// Currently hovered mate connector ID while connecting.
    pub hovered_connector: Option<String>,
    /// When false and the CAD bundle has `OZTON_*` connectors, hide non-Ozton alignment connectors.
    pub show_all_cad_connectors: bool,
    /// When true, clicking on the 3D robot surface places the selected AprilTag at the hit point.
    pub placing_tag: bool,
    /// Selected AprilTag index in the sidebar.
    pub active_tag_index: usize,
    /// Last pointer position in robot viewport local coordinates (for rubber-band preview line).
    pub pointer_in_viewport: Option<emath::Pos2>,
    /// Anchor position for the floating quick-port-assign popover on a clicked CAD motor/sensor.
    pub port_popover_open: bool,
    /// Anchor popover for assigning a clicked CAD part as Polycarbonate (or editing its gauge/finish).
    pub part_popover_open: bool,
    /// Transient inline notice shown in the viewport/sidebar (e.g. "Choose a connector on another body").
    pub notice: Option<(bool, String)>,
}

impl RobotInteraction {
    pub(crate) fn clear_modes(&mut self) {
        self.connecting_from = None;
        self.hovered_connector = None;
        self.placing_tag = false;
        self.port_popover_open = false;
        self.part_popover_open = false;
        self.notice = None;
    }

    pub(crate) fn set_section(&mut self, section: RobotSection) {
        if self.section != section {
            self.section = section;
            self.placing_tag = false;
            self.connecting_from = None;
            self.hovered_connector = None;
            self.port_popover_open = false;
            self.part_popover_open = false;
            self.notice = None;
        }
    }
}
