//! Resolve temporary GPU slots before crossing the Blender process boundary.
use ozton_scene::{
    materials::{library, Finish},
    texture::Surface,
};
use serde::Serialize;

#[derive(Serialize)]
pub(super) struct Material {
    name: &'static str,
    rgba: [f32; 4],
    metal: f32,
    rough: f32,
    transmission: f32,
    ior: f32,
    surface: Surface,
    axis: usize,
    repeat_m: f32,
    variation: (f32, f32, f32),
    unlit: bool,
}

impl Material {
    fn catalog(name: &'static str, f: Finish, axis: usize) -> Self {
        Self {
            name,
            rgba: f.srgb(),
            metal: f.metal,
            rough: f.rough,
            transmission: f.transmission,
            ior: f.ior,
            surface: f.surface,
            axis,
            repeat_m: f.surface.repeat_m(),
            variation: f.surface.variation(),
            unlit: f.unlit,
        }
    }

    pub fn stage() -> Result<Self, crate::HubError> {
        Ok(Self::catalog("stage", library()?.get("stage")?, 0))
    }

    pub fn resolve([r, g, b, a, metal, rough, packed]: [f32; 7]) -> Result<Self, crate::HubError> {
        let bits = packed as u32;
        if let Some(index) = (bits >> 5).checked_sub(1) {
            let (name, finish) = library()?
                .by_index(index.try_into().map_err(|_| "Invalid finish slot")?)
                .ok_or("Unknown scene finish")?;
            return Ok(Self::catalog(name, finish, ((bits >> 3) & 3) as usize));
        }
        // User geometry without a catalog binding retains its imported PBR factors.
        Ok(Self {
            name: "CAD",
            rgba: [r, g, b, a].map(|v| v.clamp(0., 1.)),
            metal: metal.clamp(0., 1.),
            rough: rough.clamp(0., 1.),
            transmission: 0.,
            ior: 1.5,
            surface: Surface::Smooth,
            axis: 0,
            repeat_m: 1.,
            variation: (0., 0., 0.),
            unlit: false,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn export_preserves_catalog_optics_and_grain() -> Result<(), crate::HubError> {
        for name in [
            "clear",
            "polycarbonate_frosted",
            "aluminum",
            "tile",
            "tagDark",
        ] {
            let f = library()?.get(name)?;
            for axis in 0..3 {
                let [metal, rough, packed, _] = crate::render3d::surface_params(f, axis);
                let m = Material::resolve([0., 0., 0., 1., metal, rough, packed])?;
                assert_eq!((m.name, m.axis, m.surface), (name, axis, f.surface));
                assert_eq!(
                    (m.ior, m.transmission, m.unlit),
                    (f.ior, f.transmission, f.unlit)
                );
                assert_eq!(m.rgba, f.srgb());
            }
        }
        let raw = Material::resolve([0.2, 0.3, 0.4, 0.5, 0.9, 0.32, 0.])?;
        assert_eq!(raw.rgba, [0.2, 0.3, 0.4, 0.5]);
        Ok(())
    }
}
