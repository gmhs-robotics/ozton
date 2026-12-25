use crate::materials::*;
#[test]
fn toggle_and_flex_use_measured_contact() {
    use crate::engineering::surfaces;
    assert_eq!(surfaces::TOGGLE, ContactMaterial::ABS);
    assert_eq!(surfaces::FLEX, ContactMaterial::SILICONE);
    let pair = friction_between(surfaces::TOGGLE, surfaces::FLEX);
    assert_eq!((pair.peak, pair.sliding), (1.5, 1.2));
}
