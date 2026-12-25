use ozton_math::qty;

use super::*;

#[test]
fn override_mirroring_maps_blue_right_to_all_four_corners() {
    let field = OverrideField::MATCH_PORTABLE;
    let east_north = field.goal(GoalId::EastNorth).center;
    let north_east = field.goal(GoalId::NorthEast).center;
    let west_south = field.goal(GoalId::WestSouth).center;
    let south_west = field.goal(GoalId::SouthWest).center;

    let t_blue_left =
        OverrideField::transform(Alliance::Blue, Side::Right, Alliance::Blue, Side::Left);
    let t_red_right =
        OverrideField::transform(Alliance::Blue, Side::Right, Alliance::Red, Side::Right);
    let t_red_left =
        OverrideField::transform(Alliance::Blue, Side::Right, Alliance::Red, Side::Left);

    assert!((t_blue_left.point(east_north) - north_east).length() < 1e-9);
    assert!((t_red_right.point(east_north) - west_south).length() < 1e-9);
    assert!((t_red_left.point(east_north) - south_west).length() < 1e-9);
}

#[test]
fn exposes_all_goals_and_stacks() {
    let field = OverrideField::MATCH_PORTABLE;
    assert_eq!(field.goals().len(), GoalId::ALL.len());
    let ne = field.stack(StackId::NorthEastInner);
    assert!((ne.x - qty!(598.1 mm).value).abs() < 1e-9);
    assert!((ne.y - qty!(598.1 mm).value).abs() < 1e-9);
}
