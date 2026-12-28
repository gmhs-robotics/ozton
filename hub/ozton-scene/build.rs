//! Bake the viewport texture array once. Keep procedural generation off the UI thread.
#[cfg(feature = "rendering")]
#[path = "build/catalog.rs"]
mod catalog;
#[cfg(feature = "rendering")]
#[path = "src/texture.rs"]
mod texture;
#[cfg(feature = "rendering")]
#[path = "build/wear.rs"]
mod wear;
#[cfg(feature = "rendering")]
fn main() {
    println!("cargo:rerun-if-changed=src/texture.rs");
    let mut atlas = vec![];
    for layer in texture::LAYERS {
        assert!(layer.repeat_m() > 0.0);
        let mut mip = layer.tile();
        let mut size = texture::SIZE;
        while size > 1 {
            let mut next = Vec::with_capacity(size * size);
            for y in (0..size).step_by(2) {
                for x in (0..size).step_by(2) {
                    for c in 0..4 {
                        let i = (y * size + x) * 4 + c;
                        let sum = [i, i + 4, i + 4 * size, i + 4 * size + 4]
                            .map(|j| u16::from(mip[j]))
                            .iter()
                            .sum::<u16>();
                        next.push(((sum + 2) / 4) as u8);
                    }
                }
            }
            size /= 2;
            if size <= texture::PREVIEW_SIZE {
                atlas.extend_from_slice(&next);
            }
            mip = next;
        }
    }
    let dir = std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
    catalog::compile(&dir);
    println!("cargo:rerun-if-changed=build/wear.rs");
    std::fs::write(dir.join("wear.r8"), wear::bake()).unwrap();
    std::fs::write(dir.join("surfaces.rgba"), atlas).unwrap();
}

#[cfg(not(feature = "rendering"))]
fn main() {
    println!("cargo:rerun-if-changed=build.rs");
}
