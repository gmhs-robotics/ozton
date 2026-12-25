fn main() {
    println!("cargo:rerun-if-changed=src/display/msvc_stdio.c");
    if std::env::var("CARGO_CFG_TARGET_ENV").as_deref() == Ok("msvc") {
        cc::Build::new()
            .file("src/display/msvc_stdio.c")
            .compile("ozton_sim_stdio");
    }
}
