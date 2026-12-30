//! Interactive state for the Robot setup sidebar and 3D viewport.
use crate::{theme::Palette, ui::rail::RailItem};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum RobotSection {
    #[default]
    Chassis,
    Drivetrain,
    Devices,
    AprilTags,
    Model,
    Pose,
    Inspection,
    Parts,
    Project,
    Object,
    Part,
}

impl RobotSection {
    pub(crate) const ALL: [Self; 9] = [
        Self::Chassis,
        Self::Drivetrain,
        Self::Devices,
        Self::AprilTags,
        Self::Model,
        Self::Pose,
        Self::Inspection,
        Self::Parts,
        Self::Project,
    ];

    pub(crate) fn from_index(i: usize) -> Self {
        Self::ALL
            .into_iter()
            .chain([Self::Object, Self::Part])
            .nth(i)
            .unwrap_or_default()
    }

    pub(crate) fn index(self) -> usize {
        self as usize
    }

    pub(crate) fn title(self) -> &'static str {
        match self {
            Self::Chassis => "Model",
            Self::Project => "Project settings",
            Self::Drivetrain => "Drivetrain",
            Self::Devices => "Wiring",
            Self::AprilTags => "Tracking",
            Self::Model => "Physics",
            Self::Pose => "Starting pose",
            Self::Inspection => "Inspection",
            Self::Parts => "Inventory",
            Self::Object => "Object",
            Self::Part => "Properties",
        }
    }
    pub(crate) fn rail_items(unwired: bool, tags: bool, p: Palette) -> [RailItem; 9] {
        Self::ALL.map(|section| {
            let icon = match section {
                Self::Chassis => "ruler",
                Self::Project => "folder",
                Self::Drivetrain => "circle",
                Self::Devices => "link",
                Self::AprilTags => "tag",
                Self::Model => "tune",
                Self::Pose => "corner",
                Self::Inspection => "flag",
                _ => "list",
            };
            let dot = match section {
                Self::Devices if unwired => Some(p.yellow),
                Self::AprilTags if tags => Some(p.accent),
                _ => None,
            };
            RailItem::new(icon, section.title()).with_dot(dot)
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Addition {
    Band,
    Roller,
    String,
    Guide,
    Tags,
}
impl Addition {
    pub(crate) const ALL: [Self; 5] = [
        Self::Band,
        Self::String,
        Self::Roller,
        Self::Guide,
        Self::Tags,
    ];
    pub(crate) fn title(self) -> &'static str {
        match self {
            Self::Band => "Rubber band",
            Self::Roller => "Roller",
            Self::String => "String",
            Self::Guide => "Linear guide",
            Self::Tags => "AprilTag",
        }
    }
    pub(crate) fn hint(self) -> &'static str {
        match self {
            Self::Band => "Pick two anchors on different bodies",
            Self::Roller => "Pick two sprockets on the same shaft",
            Self::Guide => "Pick lower stop, upper stop, then carriage",
            Self::String => "Select the endpoints and any spacers, then choose Draw string",
            Self::Tags => "Pick the tag center on a fixed surface",
        }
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
    pub fn kind(&self, bundle: Option<&ozton_robot_model::RobotCadBundle>) -> &'static str {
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
    pub tree: super::tree::State,
    pub hovered_string: Option<String>,
    pub selection: Option<RobotSelection>,
    pub connectors: Vec<String>,
    /// Currently hovered mate connector ID while connecting.
    pub hovered_connector: Option<String>,
    /// When false and the CAD bundle has `OZTON_*` connectors, hide non-Ozton alignment connectors.
    pub show_all_cad_connectors: bool,

    /// Selected AprilTag index in the sidebar.
    pub active_tag_index: usize,
    /// Last pointer position in robot viewport local coordinates (for rubber-band preview line).
    pub pointer_in_viewport: Option<emath::Pos2>,
    pub show_band_connectors: bool,
    pub hide_colliders: bool,
    pub collider_body: Option<String>,
    pub adding: Option<Addition>,
    pub redrawing: bool,
    pub context: super::focus::ContextStyle,
    pub(crate) drawing: Option<super::routing::Drawing>,
    pub tag_size_m: Option<f64>,
    /// Transient inline notice shown in the viewport/sidebar (e.g. "Choose a connector on another body").
    pub notice: Option<(bool, String)>,
}

impl RobotInteraction {
    pub(crate) fn connecting_from(&self) -> Option<&str> {
        if matches!(self.adding, Some(Addition::String | Addition::Guide)) {
            return None;
        }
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
        self.adding = None;
        self.redrawing = false;
        self.drawing = None;
        self.pointer_in_viewport = None;

        self.show_band_connectors = false;
        self.notice = None;
    }

    pub(crate) fn clear_selection(&mut self) {
        self.tree.detail = None;
        self.selection = None;
        self.connectors.clear();
        if matches!(self.section, RobotSection::Object | RobotSection::Part) {
            self.set_section(RobotSection::Chassis);
        }
    }

    pub(crate) fn set_section(&mut self, section: RobotSection) {
        if self.section != section {
            self.tree.detail = None;
            self.section = section;
            self.hovered_string = None;
            self.hide_colliders = false;
            self.collider_body = None;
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
