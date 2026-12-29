//! GPU geometry for the shared simulator chain route.
pub use ozton_robot_model::components::mechanical::chain::*;
mod geometry;
pub use geometry::LinkMesh;

pub trait ViewportMesh {
    fn mesh(&self) -> LinkMesh;
}
impl ViewportMesh for Route {
    fn mesh(&self) -> LinkMesh {
        LinkMesh::build(self.pins(), self.axis())
    }
}

#[cfg(test)]
mod tests;
