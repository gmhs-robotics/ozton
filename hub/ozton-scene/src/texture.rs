//! Seamless material tiles. RG = tangent slope, B = roughness variation,
//! A = albedo variation. All channels are linear and centred at 0.5.
use serde::Deserialize;
#[derive(Clone, Copy, Debug, Default, Deserialize, serde::Serialize, PartialEq)]
#[serde(rename_all = "snake_case")]
#[repr(u8)]
pub enum Surface {
    #[default]
    Smooth,
    Brushed,
    Machined,
    Molded,
    Satin,
    Rubber,
    Foam,
}
pub const LAYERS: [Surface; 7] = [
    Surface::Smooth,
    Surface::Brushed,
    Surface::Machined,
    Surface::Molded,
    Surface::Satin,
    Surface::Rubber,
    Surface::Foam,
];
pub const SIZE: usize = 512;
impl Surface {
    pub fn repeat_m(self) -> f32 {
        match self {
            Self::Smooth => 1.,
            Self::Brushed => 0.054,
            Self::Machined => 0.024,
            Self::Molded => 0.046,
            Self::Satin => 0.038,
            Self::Rubber => 0.042,
            Self::Foam => 0.185,
        }
    }
    /// Peak tangent slope, linear roughness and sRGB albedo variation.
    pub fn variation(self) -> (f32, f32, f32) {
        match self {
            Self::Brushed => (0.08, 0.14, 0.09),
            Self::Machined => (0.04, 0.09, 0.05),
            Self::Molded => (0.12, 0.12, 0.10),
            Self::Rubber => (0.16, 0.12, 0.14),
            Self::Foam => (0.055, 0., 0.043),
            _ => (0.045, 0.07, 0.04),
        }
    }
    /// Generate from a fixed lattice so lower resolutions can be filtered from the same source.
    pub fn tile(self) -> Vec<u8> {
        if self == Self::Smooth {
            return vec![128; SIZE * SIZE * 4];
        }
        let mut out = Vec::with_capacity(SIZE * SIZE * 4);
        let (slope, rough, albedo) = self.variation();
        let height: Vec<_> = (0..SIZE * SIZE)
            .map(|i| {
                let (x, y) = (i % SIZE, i / SIZE);
                let grain = noise(x, y);
                match self {
                    Self::Brushed => 0.15 * grain + 0.45 * noise(0, y) + 0.40 * smooth(x, y, 64, 1),
                    Self::Machined => 0.36 * grain + 0.64 * smooth(x, y, 16, 1),
                    // Only the fine closed cells repeat. Tyre wear spans the whole field.
                    Self::Foam => 0.65 * grain + 0.35 * smooth(x, y, 2, 2),
                    _ => 0.42 * grain + 0.58 * smooth(x, y, 2, 2),
                }
            })
            .collect();
        for i in 0..height.len() {
            let (x, y) = (i % SIZE, i / SIZE);
            let at = |u: usize, v: usize| height[(v % SIZE) * SIZE + u % SIZE];
            let dx = at(x + SIZE - 1, y) - at(x + 1, y);
            let dy = at(x, y + SIZE - 1) - at(x, y + 1);
            for v in [
                dx * slope,
                dy * slope,
                height[i] * rough,
                height[i] * albedo,
            ] {
                out.push(((v + 0.5) * 255.).round() as u8);
            }
        }
        out
    }
}
fn noise(x: usize, y: usize) -> f32 {
    let mut h = (x + y * SIZE) as u32;
    h = (h ^ (h >> 16)).wrapping_mul(0x7feb352d);
    h = (h ^ (h >> 15)).wrapping_mul(0x846ca68b);
    (h ^ (h >> 16)) as f32 * (2. / u32::MAX as f32) - 1.
}
fn smooth(x: usize, y: usize, w: usize, h: usize) -> f32 {
    let (u, v) = (x / w, y / h);
    let (du, dv) = ((x % w) as f32 / w as f32, (y % h) as f32 / h as f32);
    let row = |r| noise(u, r) * (1. - du) + noise((u + 1) % (SIZE / w), r) * du;
    row(v) * (1. - dv) + row((v + 1) % (SIZE / h)) * dv
}
pub const PREVIEW_SIZE: usize = 256;

/// 2 mm texels cover a competition field including its edges.
pub const WEAR_SIZE: usize = 2048;
pub const WEAR_SPAN_M: f32 = 4.096;
