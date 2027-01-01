# Drive the 28002A drivetrain

This project pairs a six-motor omniwheel chassis with a Rust program. The assembly and Smart Port assignments are included. You can run it without a Brain or an Onshape account.

The assembly declares three Rust fields. `hw.drivetrain` owns motors 1–3 on the left, 4–6 on the right and the mounted IMU on 10. All six wheels are selected. `hw.controller` owns the primary controller and `hw.display` owns the Brain screen. Edit these names in **Robot → Wiring** or **Robot → Drivetrain** and update the Rust references together.

1. Install the [build prerequisites](../../CONTRIBUTING.md#development-setup) and run `cargo run --locked -p ozton-hub` from the repository root.
2. Choose **Open project…** and select `examples/drivetrain-28002a/Cargo.toml`. To experiment in a separate folder, choose **New project…** and select an empty folder.
3. In **Field**, choose **Add source → Simulation**. Select **Practice → Driver** and **Start practice**. Let the first host build finish.
4. Use a gamepad or expand **On-screen primary controller**. The left stick moves forward and back. The right stick steers.
5. Choose **Stop simulation**. In the next run, select **Practice → Auton** and **Drivetrain Test**. Look for a forward drive, reverse, two opposite turns and a final forward drive.

Compare the timing in [src/main.rs](src/main.rs) with the recording. The four pauses separate commanded inputs. The wheels may still be moving during a pause.
