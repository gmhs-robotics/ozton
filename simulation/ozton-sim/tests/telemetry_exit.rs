//! A host may be busy when firmware exits with a final partial serial batch.
use std::{
    env,
    io::Read,
    path::Path,
    process::{Command, Stdio},
};

use ozton_sim_core::{
    launch::Settings,
    local_socket::{UnixListener, temp_root},
    protocol::{MSG_SERIAL, encode_frame},
};
use vex_sdk_mock::{serial::vexSerialWriteChar, system::vexSystemExitRequest};

#[test]
fn firmware_exit_delivers_buffered_serial_before_eof() {
    const CHILD: &str = "OZTON_TELEMETRY_EXIT_CHILD";
    const LAST: &[u8] = b"final batch";
    if env::var_os(CHILD).is_some() {
        for &byte in LAST {
            assert_eq!(vexSerialWriteChar(1, byte), 1);
        }
        vexSystemExitRequest();
        unreachable!();
    }

    let dir = tempfile::tempdir_in(temp_root()).unwrap();
    let path = dir.path().join("exit.sock");
    let listener = UnixListener::bind(&path).unwrap();
    let mut settings = Settings::default();
    settings.set("OZTON_SIM_SOCKET", path.to_str().unwrap());
    let mut child = Command::new(env::current_exe().unwrap());
    child
        .current_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a"))
        .env(CHILD, "1")
        .stdout(Stdio::null());
    settings.configure_child(&mut child).unwrap();
    assert!(child.status().unwrap().success());

    listener.set_nonblocking(true).unwrap();
    let (mut stream, _) = listener.accept().unwrap();
    stream.set_nonblocking(false).unwrap();
    let mut received = Vec::new();
    stream.read_to_end(&mut received).unwrap();
    assert_eq!(received, encode_frame(MSG_SERIAL, LAST));
}
