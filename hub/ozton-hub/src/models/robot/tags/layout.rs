use ozton_analysis::project::RobotTag;

use super::{Bounds, Envelope, Face, Part, Surface, BORDER};

pub(super) struct Layout {
    pub face: Face,
    pub parts: Vec<Part>,
    pub surfaces: Vec<Surface>,
}

impl Layout {
    pub fn new(face: Face) -> Self {
        Self {
            face,
            parts: Vec::new(),
            surfaces: Vec::new(),
        }
    }

    pub fn sort(&mut self) {
        self.surfaces.sort_by(|a, b| {
            b.area
                .total_cmp(&a.area)
                .then_with(|| b.height.total_cmp(&a.height))
        });
    }
}

pub(super) fn fit_layouts(
    layouts: &[Layout],
    sweeps: &[Envelope],
    size: f64,
    existing: &[RobotTag],
    ids: &[u32],
) -> Result<Vec<RobotTag>, String> {
    let side = size * BORDER;
    let mut added = Vec::with_capacity(ids.len());
    let mut occupied: Vec<_> = existing.iter().map(Envelope::print).collect();
    let mut candidates: Vec<_> = layouts
        .iter()
        .map(|layout| {
            let swept: Vec<_> = sweeps.iter().map(|s| s.project(layout.face)).collect();
            layout
                .surfaces
                .iter()
                .flat_map(move |surface| {
                    surface
                        .candidates(side, ids.len())
                        .map(move |center| (surface, center))
                })
                .filter(move |&(surface, center)| {
                    let footprint = Bounds::square(center, side / 2.);
                    surface.supports(center)
                        && !swept.iter().any(|s| s.blocks(footprint, surface.height))
                        && !layout
                            .parts
                            .iter()
                            .any(|part| part.blocks(footprint, surface.height))
                })
                .map(|(surface, center)| center.extend(surface.height))
        })
        .collect();

    // Interleave viewpoints so a large top panel cannot consume the entire request.
    loop {
        let previous = added.len();
        for (layout, candidates) in layouts.iter().zip(&mut candidates) {
            for p in candidates.by_ref() {
                let tag = layout.face.tag(p, ids[added.len()], size);
                let print = Envelope::print(&tag);
                if print.min.z <= 0. || occupied.iter().any(|other| print.intersects(*other)) {
                    continue;
                }
                occupied.push(print);
                added.push(tag);
                if added.len() == ids.len() {
                    return Ok(added);
                }
                break;
            }
        }
        if added.len() == previous {
            return Err(format!(
                "Found {} clear placements for {} AprilTags at this print size.",
                added.len(),
                ids.len()
            ));
        }
    }
}
