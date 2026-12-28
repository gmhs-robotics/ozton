//! Bake one deterministic history of overlapping wheel passes. No per-frame
//! simulation or dependence on replay time. Row zero is the north field edge.
use std::f32::consts::TAU;

use fastrand::Rng;

use crate::texture::{WEAR_SIZE as SIZE, WEAR_SPAN_M};

const PX: f32 = SIZE as f32 / WEAR_SPAN_M;

pub fn bake() -> Vec<u8> {
    let mut rng = Rng::with_seed(2027);
    let mut field = vec![0_f32; SIZE * SIZE];
    // Visual estimates. Long, faint passes make the base patina. Occasional
    // shorter slides leave more distinct arcs and parallel tread scratches.
    for _ in 0..18_000 {
        stroke(&mut field, &mut rng, false);
    }
    // Old passes diffuse together as the surface rubs smooth. A few fresh
    // scuffs still show individual curved edges over the broad worn areas.
    blur(&mut field, 2);
    for _ in 0..170 {
        stroke(&mut field, &mut rng, true);
    }
    blur(&mut field, 1);
    for _ in 0..490 {
        scrape(&mut field, &mut rng);
    }
    let mut pixels: Vec<u8> = field
        .into_iter()
        .map(|v| (128. + v.clamp(-93., 78.)).round() as u8)
        .collect();
    let mut offset = 0;
    let mut size = SIZE;
    while size > 1 {
        for y in (0..size).step_by(2) {
            for x in (0..size).step_by(2) {
                let i = offset + y * size + x;
                let sum = [i, i + 1, i + size, i + size + 1]
                    .map(|j| u16::from(pixels[j]))
                    .iter()
                    .sum::<u16>();
                pixels.push(((sum + 2) / 4) as u8);
            }
        }
        offset += size * size;
        size /= 2;
    }
    pixels
}

fn stroke(field: &mut [f32], rng: &mut Rng, slide: bool) {
    let mut x = rng.f32() * SIZE as f32;
    let mut y = rng.f32() * SIZE as f32;
    let (mut dy, mut dx) = (rng.f32() * TAU).sin_cos();
    let length = (if slide {
        0.07 + 0.35 * rng.f32()
    } else {
        0.12 + 0.66 * rng.f32()
    }) * PX;
    let sweep = (rng.f32() - 0.5) * if slide { 3.6 } else { 1.8 };
    let (sin, cos) = (sweep / length).sin_cos();
    let width = rng.usize(7..=17);
    // Rubber pickup darkens the surface. Abrasion exposes lighter foam.
    let pigment = if slide {
        if rng.f32() < 0.72 { 48. } else { -38. }
    } else if rng.bool() {
        6.
    } else {
        -6.
    };
    let mut tread = [0.; 17];
    for (i, t) in tread[..width].iter_mut().enumerate() {
        let u = (i as f32 + 0.5) / width as f32;
        *t = pigment * (4. * u * (1. - u)) * (0.4 + rng.f32());
    }
    // Scan across the tyre while integrating a constant-curvature centreline.
    // Wrap in the outer margin to maintain a uniform density at the walls.
    let mut load = rng.f32();
    let print = slide && rng.f32() < 0.22;
    let pitch = PX * (0.014 + 0.012 * rng.f32());
    for j in 0..length as usize {
        let v = j as f32 / length;
        load += (rng.f32() - load) * 0.17;
        let contact = if print {
            (TAU * j as f32 / pitch).sin().max(0.) * 1.7
        } else {
            1.
        };
        let pressure = (5. * v.min(1. - v)).min(1.) * load * contact;
        let mut sx = x + dy * (width as f32 - 1.) * 0.5;
        let mut sy = y - dx * (width as f32 - 1.) * 0.5;
        for &amount in &tread[..width] {
            let col = (sx as i32).rem_euclid(SIZE as i32) as usize;
            let row = (sy as i32).rem_euclid(SIZE as i32) as usize;
            field[row * SIZE + col] += pressure * amount;
            sx -= dy;
            sy += dx;
        }
        (dx, dy) = (dx * cos - dy * sin, dx * sin + dy * cos);
        x += dx;
        y += dy;
    }
}

/// Separable periodic box filter. Transpose after each pass so both axes
/// are scanned in contiguous rows.
fn blur(field: &mut [f32], radius: usize) {
    let mut temp = vec![0.; field.len()];
    for _ in 0..2 {
        for (y, row) in field.as_chunks::<SIZE>().0.iter().enumerate() {
            let mut sum =
                row[..=radius].iter().sum::<f32>() + row[SIZE - radius..].iter().sum::<f32>();
            for x in 0..SIZE {
                temp[x * SIZE + y] = sum / (2 * radius + 1) as f32;
                sum += row[(x + radius + 1) % SIZE] - row[(x + SIZE - radius) % SIZE];
            }
        }
        field.copy_from_slice(&temp);
    }
}

/// A dragged edge leaves a tapered cut and a lighter lip of exposed foam.
/// Deposit subpixel coverage to avoid broken stair-step diagonals in close-ups.
fn scrape(field: &mut [f32], rng: &mut Rng) {
    let (mut dy, mut dx) = (rng.f32() * TAU).sin_cos();
    let mut x = rng.f32() * SIZE as f32;
    let mut y = rng.f32() * SIZE as f32;
    let length = PX * (0.006 + 0.12 * rng.f32().powi(3));
    let (s, c) = ((rng.f32() - 0.5) * 0.65 / length).sin_cos();
    let strength = 24. + 72. * rng.f32().powi(3);
    for step in 0..length as usize {
        let load = strength
            * (0.4 + 0.6 * rng.f32())
            * (std::f32::consts::PI * step as f32 / length).sin();
        for (u, v, delta) in [(x, y, -load), (x - dy, y + dx, load * 0.6)] {
            let (a, b) = (u.floor(), v.floor());
            for (col, wx) in [(a, 1. - (u - a)), (a + 1., u - a)] {
                for (row, wy) in [(b, 1. - (v - b)), (b + 1., v - b)] {
                    let wrap = |f: f32| (f as i32).rem_euclid(SIZE as i32) as usize;
                    field[wrap(row) * SIZE + wrap(col)] += delta * wx * wy;
                }
            }
        }
        (dx, dy) = (dx * c - dy * s, dx * s + dy * c);
        x += dx;
        y += dy;
    }
}
