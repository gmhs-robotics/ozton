//! Visual spans share the installed connectors and cross sections.
use super::*;

struct Anchor {
    body: String,
    local: Vec3,
    rest: Mat4,
}
pub(super) struct Span {
    anchors: [Anchor; 2],
    size: [f32; 2],
    color: Color,
}
impl Span {
    pub(super) fn load(spec: &SimRobotSpec) -> Vec<Self> {
        let mut spans = Vec::new();
        let anchor = |id: &str| {
            let c = spec.cad.as_ref()?.connectors.iter().find(|c| c.id == id)?;
            let b = spec.bodies.iter().find(|b| b.id == c.body_id)?;
            Some(Anchor {
                body: b.id.clone(),
                local: Vec3::from(c.position_body_m.map(|x| x as f32)),
                rest: z_up_to_view()
                    * rigid_transform(
                        b.initial_pos_local_m.map(|x| x as f32),
                        b.initial_quat_xyzw.map(|x| x as f32),
                    ),
            })
        };
        let mut add = |a: &str, b: &str, size, color| {
            if let (Some(a), Some(b)) = (anchor(a), anchor(b)) {
                spans.push(Self {
                    anchors: [a, b],
                    size,
                    color,
                });
            }
        };
        for tie in spec.components.zip_ties.values() {
            add(
                &tie.anchors[0],
                &tie.anchors[1],
                [tie.width_m as f32, tie.thickness_m as f32],
                Color::new(0.06, 0.06, 0.06, 1.),
            );
        }
        for cable in spec.components.cables.values() {
            let size = [cable.rope.properties().0 as f32; 2];
            let color = Color::new(0.84, 0.87, 0.91, 1.);
            let mut prev = &cable.start;
            for guide in &cable.pulleys {
                add(prev, &guide.entry, size, color);
                prev = guide.exit.as_ref().unwrap_or(&guide.entry);
            }
            add(prev, &cable.end, size, color);
        }
        spans
    }
    pub(super) fn draw(&self, world: Mat4, view: Mat4, poses: Option<&BTreeMap<String, BodyPose>>) {
        let [frame, other] = self.anchors.each_ref().map(|a| {
            poses
                .and_then(|p| p.get(&a.body))
                .map_or(world * a.rest, |p| {
                    view * rigid_transform(p.position_m, p.rotation_xyzw)
                })
        });
        let x = self.anchors[0].local;
        let y = frame
            .inverse()
            .transform_point3(other.transform_point3(self.anchors[1].local));
        if let Some(dir) = (y - x).try_normalize() {
            draw_box(
                frame
                    * Mat4::from_rotation_translation(
                        glam::Quat::from_rotation_arc(Vec3::X, dir),
                        (x + y) * 0.5,
                    ),
                Vec3::new(x.distance(y), self.size[0], self.size[1]),
                self.color,
            );
        }
    }
}
