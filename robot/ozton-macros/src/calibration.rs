use ozton_robot::calibration::Calibration;
use proc_macro2::TokenStream;
use quote::quote;

pub(super) fn generate(profile: &Calibration) -> TokenStream {
    let length = |value: Option<f64>| match value {
        Some(width) => quote! {Some(#width)},
        None => quote! {None},
    };
    let width = length(profile.track_width_m);
    let diameter = length(profile.drive_diameter_m);
    let motors = profile.motors.iter().filter_map(|(port, m)| {
        let model = m.feedforward?;
        let load = model.load_v;
        let ks = model.ks_v;
        let kv = model.kv_v_s_rad;
        let ka = model.ka_v_s2_rad;
        Some(quote! { (#port,::ozton::calibration::MotorModel {
            load_v:#load, ks_v:#ks, kv_v_s_rad:#kv, ka_v_s2_rad:#ka
        }) })
    });
    let ranges = profile.ranges.iter().map(|(port, range)| {
        let sigma = range.sigma_m;
        quote! { (#port,#sigma) }
    });
    let gyros = profile
        .gyro_sigma_rad_s
        .iter()
        .map(|(port, sigma)| quote! { (#port,#sigma) });
    let levers = profile
        .wheel_lever_m
        .iter()
        .map(|(index, lever)| quote! { (#index,#lever) });
    quote! {
        ::ozton::calibration::Calibration {
            drive_diameter_m: #diameter,
            track_width_m: #width,
            motor_models: &[#(#motors),*],
            range_sigma_m: &[#(#ranges),*],
            gyro_sigma_rad_s: &[#(#gyros),*],
            wheel_lever_m: &[#(#levers),*],
        }
    }
}
