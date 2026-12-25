//! Display geometry is computed only when a ruling is recorded. It never
//! determines a violation. The narrow phase tests the original solid.
use std::f64::consts::TAU;

use rapier3d_f64::math::Vector;

use crate::simulation::field::{
    FieldSpec,
    judging::{Mark, Projection},
};

impl Projection {
    pub fn mark(&self, field: &FieldSpec) -> Mark {
        let mut mark = Mark::contact(self.point_m);
        let Some(zone) = field.zones.iter().find(|z| z.id == self.id.as_ref()) else {
            return mark;
        };
        mark.boundary = zone.polygon_xy_m.clone();
        if let Some(first) = mark.boundary.first().copied() {
            mark.boundary.push(first);
        }
        let Some(shape) = self.shape.as_support_map() else {
            return mark;
        };
        // Ordered support points trace a convex silhouette, including tilted
        // wheels and rotated arms. Round surfaces are tessellated for display.
        for i in 0..48 {
            let (s, c) = (TAU * (f64::from(i) + 0.5) / 48.).sin_cos();
            let p = shape.support_point(&self.pose, Vector::new(c, s, 0.));
            mark.outline.push([p.x, p.y]);
        }
        mark.outline.dedup();
        let polygon = &zone.polygon_xy_m;
        let edges = polygon.iter().zip(polygon.iter().cycle().skip(1));
        let winding = edges
            .clone()
            .map(|(a, b)| a[0] * b[1] - a[1] * b[0])
            .sum::<f64>()
            .signum();
        // Sutherland-Hodgman clipping against either polygon winding.
        for (a, b) in edges {
            let distance = |[x, y]: [f64; 2]| {
                winding * ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]))
            };
            let old = std::mem::take(&mut mark.outline);
            let Some(mut prev) = old.last().copied() else {
                break;
            };
            for next in old {
                let (u, v) = (distance(prev), distance(next));
                if (u >= 0.) != (v >= 0.) {
                    mark.outline.push(std::array::from_fn(|i| {
                        prev[i] + (next[i] - prev[i]) * u / (u - v)
                    }));
                }
                if v >= 0. {
                    mark.outline.push(next);
                }
                prev = next;
            }
        }
        mark
    }
}
