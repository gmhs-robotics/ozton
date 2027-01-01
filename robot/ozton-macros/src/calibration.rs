use ozton_robot::calibration::Calibration;
use proc_macro2::TokenStream;
use quote::quote;

pub(super) fn generate(profile: &Calibration) -> TokenStream {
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
    quote! {
        ::ozton::calibration::Calibration {
            motor_models: &[#(#motors),*],
            range_sigma_m: &[#(#ranges),*],
            gyro_sigma_rad_s: &[#(#gyros),*],
        }
    }
}
