use vex_sdk_mock as _;

use super::*;
use crate::{
    competition::{Alliance, FieldRoutes, RouteField},
    route,
};

#[derive(Default)]
struct Application {
    outputs: Vec<&'static str>,
    driver_completes: bool,
}

impl OztonCompete for Application {
    type Error = &'static str;

    const CONTROL_PERIOD: Duration = Duration::from_millis(1);
    const ROUTES: &'static [RobotRoute<Self>] = &[
        route!("Practice", Self::practice),
        route!("Do nothing", async |_| Ok(())),
    ];

    fn stop(&mut self) -> Result<(), Self::Error> {
        self.outputs.push("stop drive");
        Ok(())
    }

    fn fault_stop(&mut self) -> Result<(), Self::Error> {
        self.outputs.push("fault stop drive");
        Ok(())
    }

    async fn driver(&mut self) -> Result<(), Self::Error> {
        self.outputs.push("drive");
        if self.driver_completes {
            Ok(())
        } else {
            Err("driver fault")
        }
    }
}

impl Application {
    async fn practice(&mut self) -> Result<(), &'static str> {
        self.outputs.push("practice");
        Err("practice fault")
    }
}

#[test]
fn application_driver_runs_once_per_activation_with_fault_cleanup() {
    vexide::runtime::block_on(async {
        // A direct enabled handoff preserves the previous mode's output until
        // the driver writes. Only the fault stops the drive.
        let mut runtime = Runtime::new(Application {
            outputs: vec!["auton"],
            ..Application::default()
        });
        for _ in 0..2 {
            session::CompetitionSession(&mut runtime).driver().await;
        }
        assert_eq!(
            runtime.robot.outputs,
            [
                "auton",
                "drive",
                "fault stop drive",
                "drive",
                "fault stop drive"
            ]
        );
    });
}

#[test]
fn successful_driver_completion_stops_outputs() {
    vexide::runtime::block_on(async {
        let mut runtime = Runtime::new(Application {
            driver_completes: true,
            ..Application::default()
        });
        session::CompetitionSession(&mut runtime).driver().await;
        assert_eq!(runtime.robot.outputs, ["drive", "stop drive"]);
    });
}

#[test]
fn route_choice_is_read_once_at_autonomous_entry() {
    use std::{cell::Cell, rc::Rc};

    type Selection = Option<RobotRoute<Application>>;
    struct Selector(Rc<Cell<usize>>, Selection);

    impl RouteSelector<Selection> for Selector {
        fn action(&self) -> Selection {
            self.0.set(self.0.get() + 1);
            self.1
        }

        fn poll(&mut self, _: bool) -> Option<Selection> {
            None
        }

        fn status(&mut self, _: &str) {}
    }

    vexide::runtime::block_on(async {
        let reads = Rc::new(Cell::new(0));
        let mut runtime = Runtime::new(Application::default()).with_ui({
            let reads = Rc::clone(&reads);
            move |choices: Vec<(String, Selection)>| {
                assert_eq!(choices.len(), 2);
                assert_eq!(choices[0].0, "Practice");
                assert_eq!(choices[0].1.map(|route| route.label), Some("Practice"));
                assert_eq!(choices[1].0, "Do nothing");
                assert!(choices[1].1.is_some());
                Selector(reads, choices[0].1)
            }
        });

        session::CompetitionSession(&mut runtime).disabled().await;
        assert_eq!(runtime.robot.outputs.first().copied(), Some("stop drive"));
        session::CompetitionSession(&mut runtime).driver().await;
        assert_eq!(reads.get(), 0);
        session::CompetitionSession(&mut runtime).autonomous().await;
        assert_eq!(reads.get(), 1);
        session::CompetitionSession(&mut runtime).autonomous().await;
        assert_eq!(reads.get(), 2);
        let selected = runtime.selector.action().unwrap();
        assert_eq!(
            selected.run(&mut runtime.robot).await,
            Err("practice fault")
        );
        assert_eq!(runtime.robot.outputs.last(), Some(&"practice"));
    });
}

impl FieldRoutes for Application {
    fn prepare_route_field(&mut self, field: RouteField) -> Result<(), Self::Error> {
        match field {
            RouteField::Match => {
                self.outputs.push("match field");
                Ok(())
            }
            RouteField::Skills => Err("field unavailable"),
        }
    }
}

#[test]
fn field_bound_route_prepares_before_handler_and_propagates_failure() {
    let mut robot = Application::default();
    let match_route = route!("Match", field = RouteField::Match, Application::practice);
    let skills_route = route!("Skills", field = RouteField::Skills, Application::practice);
    assert_eq!(match_route.field, Some(RouteField::Match));
    assert_eq!(skills_route.field, Some(RouteField::Skills));
    vexide::runtime::block_on(async {
        assert_eq!(match_route.run(&mut robot).await, Err("practice fault"));
        assert_eq!(robot.outputs, ["match field", "practice"]);
        assert_eq!(skills_route.run(&mut robot).await, Err("field unavailable"));
        assert_eq!(robot.outputs, ["match field", "practice"]);
    });
}

#[test]
fn alliance_is_optional_and_passed_to_shared_handler() {
    async fn shared(
        robot: &mut Application,
        alliance: Alliance,
        command: &'static str,
    ) -> Result<(), &'static str> {
        robot.outputs.push(match alliance {
            Alliance::Red => "red",
            Alliance::Blue => "blue",
        });
        robot.outputs.push(command);
        Ok(())
    }

    let red = route!("Red", alliance = Alliance::Red, shared, "drive");
    let blue = route!("Blue", alliance = Alliance::Blue, shared, "drive");
    let mut robot = Application::default();
    assert_eq!(red.alliance, Some(Alliance::Red));
    assert_eq!(blue.alliance, Some(Alliance::Blue));
    assert_eq!(Alliance::Red.opponent(), Alliance::Blue);
    assert_eq!(Application::ROUTES[0].alliance, None);
    vexide::runtime::block_on(async {
        assert_eq!(red.run(&mut robot).await, Ok(()));
        assert_eq!(blue.run(&mut robot).await, Ok(()));
    });
    assert_eq!(robot.outputs, ["red", "drive", "blue", "drive"]);
}

#[test]
fn contextual_routes_filter_and_forward_selected_alliance() {
    async fn context_route(
        robot: &mut Application,
        context: super::super::RouteContext,
    ) -> Result<(), &'static str> {
        robot.outputs.push(match (context.field, context.alliance) {
            (RouteField::Match, Some(Alliance::Red)) => "match red",
            (RouteField::Match, Some(Alliance::Blue)) => "match blue",
            (RouteField::Skills, None) => "skills",
            _ => "invalid context",
        });
        Ok(())
    }

    let shared = route!(
        "Shared",
        field = RouteField::Match,
        alliance = any,
        context_route
    );
    let red = route!(
        "Red",
        field = RouteField::Match,
        alliance = Alliance::Red,
        context_route
    );
    let skills = route!(
        "Skills",
        field = RouteField::Skills,
        alliance = any,
        context_route
    );
    assert!(red.selected(RouteField::Match, Alliance::Blue).is_none());
    assert!(shared.selected(RouteField::Skills, Alliance::Red).is_none());
    assert!(skills.selected(RouteField::Match, Alliance::Blue).is_none());

    let mut robot = Application::default();
    vexide::runtime::block_on(async {
        for route in [
            shared.selected(RouteField::Match, Alliance::Red),
            shared.selected(RouteField::Match, Alliance::Blue),
            skills.selected(RouteField::Skills, Alliance::Blue),
        ] {
            if let Some(route) = route {
                assert_eq!(route.run(&mut robot).await, Ok(()));
            }
        }
    });
    assert_eq!(robot.outputs, ["match red", "match blue", "skills"]);
}
