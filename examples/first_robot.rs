//! Two motors, one driver mapping and a bounded autonomous command.
use std::time::Duration;

use ozton::{prelude::*, vexide::prelude::*};

const ARCADE: Arcade = Arcade::new();

struct Robot {
    drivetrain: Drivetrain<Differential>,
    controller: Controller,
}

impl Robot {
    async fn forward(&mut self, _ctx: RunContext) -> ControlResult {
        let input = ArcadeInput {
            forward: 0.25,
            turn: 0.0,
        };
        ARCADE
            .hold(input, Duration::from_millis(500))
            .run(&mut self.drivetrain)
            .await?;
        Ok(())
    }

    async fn driver(&mut self, _ctx: RunContext) -> ControlResult {
        ARCADE
            .drive(|| {
                self.controller.state().map(|input| ArcadeInput {
                    forward: input.left_stick.y(),
                    turn: input.right_stick.x(),
                })
            })
            .run(&mut self.drivetrain)
            .await?;
        Ok(())
    }
}

#[ozton::main]
async fn main(p: Peripherals) -> InitResult<Runtime<Robot>> {
    let model = Differential::new(
        [Motor::new(p.port_1, Gearset::Green, Direction::Reverse)],
        [Motor::new(p.port_2, Gearset::Green, Direction::Forward)],
    );
    let robot = Robot {
        drivetrain: Drivetrain {
            model,
            tracking: (),
            localization: (),
        },
        controller: p.primary_controller,
    };
    let ui = Ui::builder(p.display).build();
    Ok(Runtime::new(robot)
        .with_ui(ui)
        .with_drivetrain(|r| &mut r.drivetrain)
        .driver(Robot::driver)
        .routes([Route::new("Forward", Robot::forward)]))
}
