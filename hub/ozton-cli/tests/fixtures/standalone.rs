use std::time::Duration;

use vexide::prelude::*;

struct Robot {
    left: [Motor; 3],
    right: [Motor; 3],
    controller: Controller,
}

impl Robot {
    fn drive(&mut self, forward: f64, turn: f64) {
        let max = (forward.abs() + turn.abs()).max(1.0);
        for (side, demand) in [
            (&mut self.left, forward + turn),
            (&mut self.right, forward - turn),
        ] {
            for motor in side {
                motor.set_voltage(demand * 12.0 / max).expect("drive motor");
            }
        }
    }
}

impl Compete for Robot {
    async fn disabled(&mut self) {
        self.drive(0., 0.);
    }

    async fn autonomous(&mut self) {
        self.drive(0.45, 0.);
        sleep(Duration::from_millis(650)).await;
        self.drive(0., 0.);
    }

    async fn driver(&mut self) {
        loop {
            if let Ok(state) = self.controller.state() {
                self.drive(state.left_stick.y(), state.right_stick.x());
            } else {
                self.drive(0., 0.);
            }
            sleep(Duration::from_millis(10)).await;
        }
    }
}

#[vexide::main]
async fn main(p: Peripherals) {
    assert!(!std::env::vars_os().any(|(key, _)| key.to_string_lossy().starts_with("OZTON_SIM_")));
    #[cfg(unix)]
    test_card();
    Robot {
        left: [
            Motor::new(p.port_1, Gearset::Blue, Direction::Forward),
            Motor::new(p.port_2, Gearset::Blue, Direction::Forward),
            Motor::new_exp(p.port_3, Direction::Forward),
        ],
        right: [
            Motor::new(p.port_4, Gearset::Blue, Direction::Reverse),
            Motor::new(p.port_5, Gearset::Blue, Direction::Reverse),
            Motor::new_exp(p.port_6, Direction::Reverse),
        ],
        controller: p.primary_controller,
    }
    .compete()
    .await;
}

#[cfg(unix)]
fn test_card() {
    use vex_sdk::{
        FRESULT, vexFileClose, vexFileMountSD, vexFileOpen, vexFileOpenCreate, vexFileRead,
        vexFileSync, vexFileWrite,
    };
    // The buffers and C strings are valid for the SDK calls and each handle is closed once.
    unsafe {
        assert_eq!(vexFileMountSD(), FRESULT::FR_OK);
        let file = vexFileOpenCreate(c"sd-test.txt".as_ptr());
        assert!(!file.is_null());
        let mut bytes = *b"robot";
        assert_eq!(vexFileWrite(bytes.as_mut_ptr().cast(), 1, 5, file), 5);
        vexFileSync(file);
        vexFileClose(file);

        let file = vexFileOpen(c"0:/sd-test.txt".as_ptr(), c"r".as_ptr());
        assert!(!file.is_null());
        bytes.fill(0);
        assert_eq!(vexFileRead(bytes.as_mut_ptr().cast(), 1, 5, file), 5);
        vexFileClose(file);
        assert_eq!(&bytes, b"robot");
        assert!(vexFileOpenCreate(c"../escape.txt".as_ptr()).is_null());
    }
}
