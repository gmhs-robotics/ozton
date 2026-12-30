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

use ozton::{prelude::*, vexide::prelude::*};

const ARCADE: Arcade = Arcade::new();
struct Drivetrain28002A {
    drivetrain: Drivetrain<
        Differential,
        Tracking<(DifferentialTracking, InertialSensorTracking)>,
        Localization,
    >,
    controller: Controller,
}
impl Drivetrain28002A {
    async fn drivetrain_test(&mut self, _ctx: RunContext) -> ControlResult {
        let dt = &mut self.drivetrain;
        for (forward, turn, millis, settle) in [
            (0.70, 0., 1200, 250),
            (-0.60, 0., 900, 250),
            (0., -0.65, 850, 250),
            (0., 0.65, 850, 200),
            (0.55, 0., 900, 0),
        ] {
            ARCADE
                .hold(ArcadeInput { forward, turn }, Duration::from_millis(millis))
                .run(dt)
                .await?;
            if settle != 0 {
                Wait::new(Duration::from_millis(settle)).run(dt).await?;
            }
        }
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

#[ozton::main("cad/robot.ozcad")]
async fn main(hw: Hardware) -> InitResult<Runtime<Drivetrain28002A>> {
    let left = shared_motors![hw.port_1, hw.port_2, hw.port_3];
    let right = shared_motors![hw.port_4, hw.port_5, hw.port_6];
    // CAD gear relations: 4:3 wheel turns per 11 W shaft turn. The 5.5 W
    // shafts drive the same train through an additional 3:1 speed increase.
    let ratios = [
        WheelGearing::new(4, 3),
        WheelGearing::new(4, 3),
        WheelGearing::new(4, 1),
    ];
    let model = Differential::from_shared(left, right).with_wheel_calibration(
        qty!(328.012 mm),
        qty!(2.75 in),
        [&ratios, &ratios],
    )?;
    let encoders = model.encoder_source()?;
    let imu = InertialSensorTracking::mounted(hw.port_10);
    let tracking = Tracking::new((encoders, imu)).await?;
    let localization = LocalizationBuilder::new().build(&tracking)?;
    // Match the CAD bundle’s default start, east of the midfield goal.
    localization.set_pose(Pose::new(DVec2::new(1.2, 0.0), qty!(0 deg)))?;
    let robot = Drivetrain28002A {
        drivetrain: Drivetrain {
            model,
            tracking,
            localization,
        },
        controller: hw.controller,
    };
    let ui = Ui::builder(hw.display).build();
    Ok(Runtime::new(robot)
        .with_ui(ui)
        .with_drivetrain(|r| &mut r.drivetrain)
        .driver(Drivetrain28002A::driver)
        .routes([Route::new(
            "Drivetrain Test",
            Drivetrain28002A::drivetrain_test,
        )]))
}
