//! A host may be busy when firmware exits with a final partial serial batch.
use std::{
    env,
    io::{Read, Write},
    path::Path,
    process::{Command, Stdio},
    sync::mpsc,
    thread,
    time::Duration,
};

use ozton_sim_core::{
    launch::Settings,
    local_socket::{UnixListener, temp_root},
    protocol::{
        CMD_SAMPLE_SCENE, FrameDecoder, MSG_BODIES, MSG_JOINTS, MSG_PIECES, MSG_SERIAL, MSG_TRUTH,
        TruthSnapshot, encode_frame,
    },
};
use vex_sdk_mock::{
    serial::{vexSerialWriteBuffer, vexSerialWriteChar},
    system::vexSystemExitRequest,
};

#[test]
fn firmware_exit_delivers_buffered_serial_before_eof() {
    const CHILD: &str = "OZTON_TELEMETRY_EXIT_CHILD";
    const LAST: &[u8] = b"final batch";
    let burst = vec![0xa5; 1024 * 1024];
    if env::var_os(CHILD).is_some() {
        // SAFETY: the buffer is readable for its entire length during the call.
        let sent = unsafe { vexSerialWriteBuffer(1, burst.as_ptr(), burst.len() as u32) };
        assert_eq!(sent as usize, burst.len());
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
    settings.set("OZTON_SIM_START_POSE", "0.25,-0.75,0.5");
    let mut child = Command::new(env::current_exe().unwrap());
    child
        .current_dir(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a"))
        .env(CHILD, "1")
        .stdout(Stdio::null());
    settings.configure_child(&mut child).unwrap();
    let mut child = child.spawn().unwrap();
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        let _ = tx.send(listener.accept());
    });
    let timeout = Duration::from_secs(5);
    let (mut stream, _) = rx.recv_timeout(timeout).unwrap().unwrap();
    stream.set_read_timeout(Some(timeout)).unwrap();
    // A viewport request can arrive after the firmware has stopped servicing commands.
    stream
        .write_all(&encode_frame(CMD_SAMPLE_SCENE, &[]))
        .unwrap();
    // Model a busy host while a burst larger than the socket buffer arrives.
    thread::sleep(Duration::from_millis(250));
    let mut received = Vec::new();
    stream.read_to_end(&mut received).unwrap();
    drop(stream);
    assert!(child.wait().unwrap().success());
    let mut frames = FrameDecoder::with_capacity(received.len());
    frames.push(&received);
    let (kind, data) = frames.next_frame().expect("missing starting pose");
    assert_eq!(kind, MSG_TRUTH);
    let start = TruthSnapshot::decode(data).unwrap();
    assert_eq!(start.time_us, 0);
    assert_eq!(
        (start.x_m, start.y_m, start.heading_rad),
        (0.25, -0.75, 0.5)
    );
    for kind in [MSG_BODIES, MSG_PIECES, MSG_JOINTS] {
        assert_eq!(frames.next_frame().unwrap().0, kind);
    }
    let (kind, data) = frames.next_frame().expect("lost serial burst");
    assert_eq!(kind, MSG_SERIAL);
    assert!(data == burst);
    assert_eq!(frames.next_frame(), Some((MSG_SERIAL, LAST)));
    frames.finish().unwrap();
}
