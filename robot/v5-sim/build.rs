fn main() {
    println!("cargo:rustc-check-cfg=cfg(v5_sim_host)");
    println!("cargo:rerun-if-env-changed=OZTON_SIM_BUILD");
    if std::env::var_os("OZTON_SIM_BUILD").is_some()
        && std::env::var("CARGO_CFG_TARGET_OS").is_ok_and(|os| os != "vexos")
    {
        println!("cargo:rustc-cfg=v5_sim_host");
    }
}
