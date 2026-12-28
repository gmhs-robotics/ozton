//! Standalone Ozton test robot for the imported `28002A` Onshape 6-motor omniwheel drivetrain.
//!
//! Completely separate from competition robot code (`override/`). Exercises explicit Onshape
//! revolute mates, explicit gear relations, direct motor-to-revolute assignments, realistic V5
//! battery sag, and anisotropic 2.75" omniwheel roller friction across:
//! 1. Forward propulsion
//! 2. Reverse propulsion
//! 3. Left & right differential pivot turns (gliding laterally on omni rollers)
//! 4. Interactive driver control

use std::time::Duration;

use ozton::{
    prelude::*,
    vexide::{prelude::*, smart::PortError},
};

struct Drivetrain28002A {
    drive: Differential,
    tracking: Tracking<(DifferentialTracking, InertialSensorTracking)>,
    localization: Localization,
    controller: Controller,
}

impl Drivetrain28002A {
    fn stop_all(&mut self) {
        let _ = self.drive.stop_now();
    }

    async fn drivetrain_test(&mut self, _ctx: RunContext) -> Result<(), PortError> {
        // 1. Drive straight forward via explicit gear relations and omniwheel traction.
        self.drive.drive_vector(DVec2::new(0.0, 0.70), 0.0)?;
        sleep(Duration::from_millis(1200)).await;
        self.drive.stop_now()?;
        sleep(Duration::from_millis(250)).await;

        // 2. Drive straight in reverse.
        self.drive.drive_vector(DVec2::new(0.0, -0.60), 0.0)?;
        sleep(Duration::from_millis(900)).await;
        self.drive.stop_now()?;
        sleep(Duration::from_millis(250)).await;

        // 3. Pivot left (omniwheel rollers glide laterally while traction generates yaw torque).
        self.drive.drive_vector(DVec2::new(0.0, 0.0), -0.65)?;
        sleep(Duration::from_millis(850)).await;
        self.drive.stop_now()?;
        sleep(Duration::from_millis(250)).await;

        // 4. Pivot right back toward heading 0 and drive forward again.
        self.drive.drive_vector(DVec2::new(0.0, 0.0), 0.65)?;
        sleep(Duration::from_millis(850)).await;
        self.drive.stop_now()?;
        sleep(Duration::from_millis(200)).await;

        self.drive.drive_vector(DVec2::new(0.0, 0.55), 0.0)?;
        sleep(Duration::from_millis(900)).await;
        self.stop_all();
        Ok(())
    }

    async fn driver(&mut self, _ctx: RunContext) -> Result<(), PortError> {
        loop {
            if let Ok(input) = self.controller.state() {
                self.drive
                    .drive_vector(DVec2::new(0.0, input.left_stick.y()), input.right_stick.x())?;
            } else {
                self.stop_all();
            }
            sleep(Duration::from_millis(10)).await;
        }
    }
}

#[ozton::main("cad/robot.ozcad")]
async fn main(hw: Hardware) -> InitResult<Runtime<Drivetrain28002A, PortError>> {
    let left = shared_motors![hw.port_1, hw.port_2, hw.port_3];
    let right = shared_motors![hw.port_4, hw.port_5, hw.port_6];
    // CAD gear relations: 4:3 wheel turns per 11 W shaft turn. The 5.5 W
    // shafts drive the same train through an additional 3:1 speed increase.
    let ratios = [
        WheelGearing::new(4, 3),
        WheelGearing::new(4, 3),
        WheelGearing::new(4, 1),
    ];
    let encoders = DifferentialTracking::from_shared(
        &left,
        &right,
        qty!(328.012 mm),
        qty!(2.75 in),
        ratios,
        ratios,
    )?;
    let imu = InertialSensorTracking::mounted(hw.port_10);
    let tracking = Tracking::new((encoders, imu)).await?;
    let localization = LocalizationBuilder::new().build(&tracking)?;
    // Match the CAD bundle’s default start, east of the midfield goal.
    localization.set_pose(Pose::new(DVec2::new(1.2, 0.0), qty!(0 deg)))?;
    let robot = Drivetrain28002A {
        drive: Differential::from_shared(left, right),
        tracking,
        localization,
        controller: hw.controller,
    };
    let ui = Ui::builder(hw.display).build();
    Ok(Runtime::new(robot)
        .with_ui(ui)
        .with_localization(|robot| (&robot.tracking, &robot.localization))
        .on_stop(Drivetrain28002A::stop_all)
        .driver(Drivetrain28002A::driver)
        .routes([Route::new(
            "Drivetrain Test",
            Drivetrain28002A::drivetrain_test,
        )]))
}
