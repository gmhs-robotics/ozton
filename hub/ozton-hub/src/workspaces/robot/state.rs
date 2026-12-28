//! Interactive state for the Robot setup sidebar and 3D viewport.
use crate::{theme::Palette, ui::rail::RailItem};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum RobotSection {
    #[default]
    Chassis,
    Modifications,
    AprilTags,
    Model,
    Inspection,
    Parts,
    Object,
    Part,
}

impl RobotSection {
    pub(crate) const ALL: [Self; 6] = [
        Self::Chassis,
        Self::Modifications,
        Self::AprilTags,
        Self::Model,
        Self::Inspection,
        Self::Parts,
    ];

    pub(crate) fn from_index(idx: usize) -> Self {
        match idx {
            6 => Self::Object,
            7 => Self::Part,
            _ => Self::ALL.get(idx).copied().unwrap_or_default(),
        }
    }

    pub(crate) fn index(self) -> usize {
        match self {
            Self::Chassis => 0,
            Self::Modifications => 1,
            Self::AprilTags => 2,
            Self::Model => 3,
            Self::Inspection => 4,
            Self::Parts => 5,
            Self::Object => 6,
            Self::Part => 7,
        }
    }

    pub(crate) fn title(self) -> &'static str {
        match self {
            Self::Chassis => "Robot Properties",
            Self::Modifications => "Modifications",
            Self::AprilTags => "AprilTags",
            Self::Model => "CAD & Physics",
            Self::Inspection => "Inspection",
            Self::Parts => "Parts",
            Self::Object => "Object Properties",
            Self::Part => "Part Properties",
        }
    }

    pub(crate) fn rail_items(has_unwired: bool, has_tags: bool, p: Palette) -> [RailItem; 6] {
        [
            RailItem::new("ruler", "Robot Properties"),
            RailItem::new("link", "Modifications").with_dot(has_unwired.then_some(p.yellow)),
            RailItem::new("tag", "AprilTags (iPhone Tracking)")
                .with_dot(has_tags.then_some(p.accent)),
            RailItem::new("tune", "CAD, Replay & Physics"),
            RailItem::new("flag", "Inspection"),
            RailItem::new("list", "Parts"),
        ]
    }
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PickedCadPart {
    pub occurrence: Vec<String>,
    pub label: String,
    pub detected_kind: &'static str,
    pub body_id: String,
    pub center_drivetrain_m: [f64; 3],
    pub volume_m3: f64,
    pub min_thickness_m: f64,
    pub planar_area_m2: f64,
}

impl PickedCadPart {
    pub fn kind(&self, bundle: Option<&ozton_sim_core::RobotCadBundle>) -> &'static str {
        super::object::kind_with_fallback(bundle, &self.occurrence, self.detected_kind)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum RobotSelection {
    Multiple(Vec<RobotSelection>),
    Roller(Vec<RobotSelection>),
    /// Recognized CAD motor or sensor by component ID.
    CadComponent(String),
    /// Any clicked custom/structural CAD occurrence (e.g. polycarbonate sheet).
    CadPart(PickedCadPart),
    /// Selected rubber band ID.
    RubberBand(String),
    RubberBandNet(String),
    /// Selected polycarbonate component ID.
    Polycarbonate(String),
    ContactMaterial(Vec<String>),
    /// Selected AprilTag index into `project.all_robot_tags()`.
    AprilTag(usize),
}

#[derive(Default)]
pub(crate) struct RobotInteraction {
    pub section: RobotSection,
    pub selection: Option<RobotSelection>,
    pub connectors: Vec<String>,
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
    pub show_band_connectors: bool,
    pub show_origin_guides: bool,
    /// Transient inline notice shown in the viewport/sidebar (e.g. "Choose a connector on another body").
    pub notice: Option<(bool, String)>,
}

impl RobotInteraction {
    pub(crate) fn connecting_from(&self) -> Option<&str> {
        match &self.connectors[..] {
            [only] => Some(only),
            _ => None,
        }
    }

    pub(crate) fn selected(&self) -> &[RobotSelection] {
        match &self.selection {
            Some(RobotSelection::Multiple(items) | RobotSelection::Roller(items)) => items,
            _ => self.selection.as_slice(),
        }
    }

    pub(crate) fn toggle(&mut self, target: RobotSelection) -> Option<RobotSelection> {
        let mut items = match self.selection.take() {
            Some(RobotSelection::Multiple(items) | RobotSelection::Roller(items)) => items,
            Some(
                item @ (RobotSelection::CadPart(_)
                | RobotSelection::RubberBand(_)
                | RobotSelection::RubberBandNet(_)),
            ) => vec![item],
            _ => vec![],
        };
        if let Some(i) = items.iter().position(|item| match (item, &target) {
            (RobotSelection::CadPart(a), RobotSelection::CadPart(b)) => {
                a.occurrence == b.occurrence
            }
            _ => *item == target,
        }) {
            items.remove(i);
        } else {
            items.push(target);
        }
        if items.len() > 1 {
            Some(RobotSelection::Multiple(items))
        } else {
            items.pop()
        }
    }

    pub(crate) fn clear_modes(&mut self) {
        self.connectors.clear();
        self.hovered_connector = None;
        self.placing_tag = false;
        self.show_band_connectors = false;
        self.notice = None;
    }

    pub(crate) fn clear_selection(&mut self) {
        self.selection = None;
        self.connectors.clear();
        if matches!(self.section, RobotSection::Object | RobotSection::Part) {
            self.set_section(RobotSection::Chassis);
        }
    }

    pub(crate) fn set_section(&mut self, section: RobotSection) {
        if self.section != section {
            self.section = section;
            self.clear_modes();
        }
    }
}

#[test]
fn shift_picking_toggles_without_duplicating_or_nesting_selections() {
    let mut ui = RobotInteraction::default();
    let a = RobotSelection::RubberBand("A".into());
    let b = RobotSelection::RubberBand("B".into());
    let c = RobotSelection::RubberBandNet("A".into());
    for item in [a.clone(), b.clone(), c.clone(), b] {
        ui.selection = ui.toggle(item);
    }
    assert_eq!(ui.selected(), &[a.clone(), c.clone()]);
    ui.selection = ui.toggle(c);
    assert_eq!(ui.selection, Some(a.clone()));
    ui.selection = ui.toggle(a);
    assert!(ui.selection.is_none());
}
