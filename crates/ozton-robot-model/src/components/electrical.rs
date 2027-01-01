pub mod battery;
pub mod brain;
pub mod motor;
pub mod radio {
    //! Radio mass and idle electrical load.
    use crate::engineering;

    pub const VEX_RADIO_MASS_KG: f64 = engineering::radio::MASS_KG;
    pub const VEX_RADIO_CURRENT_A: f64 = engineering::radio::CURRENT_A;
}
pub mod smart_port;
