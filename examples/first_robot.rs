//! A first V5 robot: two motors, driver control, and an inline autonomous route.
use std::time::Duration;

use ozton::{
    prelude::*,
    vexide::{prelude::*, smart::PortError},
};

struct Robot {
    drive: Differential,
    controller: Controller,
}

impl Robot {
    async fn forward(&mut self, _ctx: RunContext) -> Result<(), PortError> {
        self.drive.drive_vector(DVec2::new(0.0, 0.25), 0.0)?;
        sleep(Duration::from_millis(500)).await;
        self.drive.stop_now()
    }

    async fn driver(&mut self, _ctx: RunContext) -> Result<(), PortError> {
        loop {
            if let Ok(input) = self.controller.state() {
                self.drive
                    .drive_vector(DVec2::new(0.0, input.left_stick.y()), input.right_stick.x())?;
            } else {
                self.drive.stop_now()?;
            }
            sleep(Duration::from_millis(10)).await;
        }
    }
}

#[ozton::main]
async fn main(p: Peripherals) -> Result<Runtime<Robot, PortError>, PortError> {
    let robot = Robot {
        drive: Differential::new(
            [Motor::new(p.port_1, Gearset::Green, Direction::Reverse)],
            [Motor::new(p.port_2, Gearset::Green, Direction::Forward)],
        ),
        controller: p.primary_controller,
    };
    let ui = Ui::builder(p.display).build();
    Ok(Runtime::new(robot)
        .with_ui(ui)
        .on_stop(|r| {
            let _ = r.drive.stop_now();
        })
        .driver(Robot::driver)
        .routes([Route::new("Forward", Robot::forward)]))
}
