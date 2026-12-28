//! Field lights in metres (right, up, back), linear RGB and Blender area-light watts.
//! The first panel also drives the viewport shadow map.
use serde::Serialize;

use super::World;

#[derive(Serialize)]
pub(crate) struct Panel {
    name: &'static str,
    pub position: [f32; 3],
    size: [f32; 2],
    watts: f32,
    color: [f32; 3],
}

#[derive(Serialize)]
pub(crate) struct Rig {
    pub ambient: [f32; 3],
    pub panels: &'static [Panel],
}

const fn panel(
    name: &'static str,
    position: [f32; 3],
    size: [f32; 2],
    watts: f32,
    color: [f32; 3],
) -> Panel {
    Panel {
        name,
        position,
        size,
        watts,
        color,
    }
}

const WARM: [f32; 3] = [1., 0.94, 0.85];
const COOL: [f32; 3] = [0.73, 0.86, 1.];
const WHITE: [f32; 3] = [0.98, 0.99, 1.];

const GYM: &[Panel] = &[
    panel("Ceiling bank", [-1.4, 3.9, 1.35], [2.7, 0.67], 127., WARM),
    panel("High windows", [3.5, 1.9, -1.2], [2.4, 1.6], 90., COOL),
    panel("Far bank", [-0.5, 3.8, -2.2], [2.8, 0.58], 72., WHITE),
    panel("Court bounce", [0.8, 1.5, 3.6], [2.8, 1.4], 42., WARM),
];
const VIOLET: &[Panel] = &[
    panel(
        "Violet strip",
        [0., 0.65, -1.7],
        [3., 0.13],
        22.,
        [0.39, 0.24, 1.],
    ),
    panel(
        "Rose edge",
        [2., 1.6, -0.9],
        [0.28, 1.9],
        7.,
        [1., 0.065, 0.32],
    ),
    panel(
        "Soft fill",
        [-1.8, 3.1, 1.5],
        [2.5, 1.8],
        28.,
        [0.56, 0.61, 1.],
    ),
];
const STUDIO: &[Panel] = &[
    panel("Key", [-2.5, 5., 3.], [3.5, 3.], 325., WARM),
    panel("Fill", [4., 3.5, 0.5], [4., 4.], 175., COOL),
    panel("Rim", [1., 4.5, -4.], [3.5, 0.85], 260., WHITE),
];
const ARENA: &[Panel] = &[
    panel("North west", [-2., 4., -2.], [3., 0.75], 96., WHITE),
    panel("North east", [2., 4., -2.], [3., 0.75], 96., WHITE),
    panel("South west", [-2., 4., 2.], [3., 0.75], 96., WHITE),
    panel("South east", [2., 4., 2.], [3., 0.75], 96., WHITE),
];
const DAY: &[Panel] = &[
    panel("Daylight", [2.2, 4.3, 1.3], [1.2, 1.2], 295., WARM),
    panel("Sky", [-2., 3., -1.], [4., 4.], 100., COOL),
];
const DUSK: &[Panel] = &[
    panel(
        "Sunset",
        [-4.3, 1.9, -1.7],
        [1.2, 1.2],
        340.,
        [1., 0.45, 0.19],
    ),
    panel("Sky", [1., 3., 2.], [4., 4.], 75., [0.47, 0.55, 1.]),
];

impl World {
    pub const LIGHTS: [(Self, &'static str); 6] = [
        (Self::Gym, "Gym"),
        (Self::Studio, "Studio"),
        (Self::Arena, "Arena"),
        (Self::Daylight, "Daylight"),
        (Self::Sunset, "Sunset"),
        (Self::Violet, "Violet"),
    ];

    pub fn rig(self) -> Rig {
        let (ambient, panels) = match self {
            Self::Gym => ([0.255, 0.255, 0.26], GYM),
            Self::Studio | Self::Flat => ([0.18, 0.20, 0.24], STUDIO),
            Self::Arena => ([0.20, 0.21, 0.22], ARENA),
            Self::Daylight => ([0.18, 0.26, 0.39], DAY),
            Self::Sunset => ([0.105, 0.079, 0.14], DUSK),
            Self::Violet => ([0.033, 0.025, 0.066], VIOLET),
        };
        Rig { ambient, panels }
    }

    pub fn key_light(self) -> glam::Vec3 {
        glam::Vec3::from_array(self.rig().panels[0].position).normalize()
    }
}

impl Rig {
    /// Approximate distant rectangular emitters with equal-area GGX lobes.
    /// The two pi terms convert Lambertian emitter power to incident intensity
    /// and diffuse irradiance to radiance respectively.
    pub fn uniforms(&self) -> [[[f32; 4]; 2]; 4] {
        let mut out = [[[0.; 4]; 2]; 4];
        assert!(self.panels.len() <= out.len());
        for (dst, light) in out.iter_mut().zip(self.panels) {
            let offset = glam::Vec3::from_array(light.position);
            let distance = offset.length();
            let [width, height] = light.size;
            let radius = (width * height).sqrt() / (4. * distance);
            let energy = light.watts / (std::f32::consts::PI * distance).powi(2);
            dst[0] = (offset / distance).extend(radius).to_array();
            dst[1] = glam::Vec3::from_array(light.color)
                .extend(energy)
                .to_array();
        }
        out
    }
}
