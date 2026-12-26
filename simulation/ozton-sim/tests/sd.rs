//! Exercise the firmware ABI and the same startup stream as a launched robot.
use std::{env, ffi::CStr, fs, process::Command, time::Duration};

use ozton_log::{FILE_HEADER, Source, Value, encode};
use ozton_sim_core::launch::Settings;
use vex_sdk_mock::file::*;

fn recording() -> Vec<u8> {
    let mut bytes = FILE_HEADER.to_vec();
    let mut packet = Vec::new();
    Source::Simulation.encode(&mut packet, 0).unwrap();
    bytes.extend_from_slice(&packet);
    encode(
        &mut packet,
        "EVENT",
        Some(Duration::from_millis(1)),
        [("data", Value::Bytes(&[0x00, 0xfe, 0xff]))],
    )
    .unwrap();
    bytes.extend(packet);
    bytes
}

#[test]
fn mounted_volume_preserves_recording_and_confines_firmware_paths() {
    const CHILD: &str = "OZTON_SD_FIXTURE_CHILD";
    if env::var_os(CHILD).is_some() {
        return exercise_card();
    }

    let tmp = tempfile::tempdir().unwrap();
    let volume = tmp.path().join("Robot card");
    fs::create_dir_all(volume.join("runs")).unwrap();
    let outside = tmp.path().join("outside.log");
    fs::write(&outside, b"keep").unwrap();
    #[cfg(unix)]
    {
        std::os::unix::fs::symlink(&outside, volume.join("file-link")).unwrap();
        std::os::unix::fs::symlink(tmp.path(), volume.join("directory-link")).unwrap();
    }

    let mut config = Settings::default();
    config.set("OZTON_SIM_SD_DIRECTORY", volume.to_str().unwrap());
    let mut process = Command::new(env::current_exe().unwrap());
    process.env(CHILD, "1").arg("--nocapture");
    config.configure_child(&mut process).unwrap();
    assert!(process.status().unwrap().success());
    assert_eq!(fs::read(volume.join("runs/1.log")).unwrap(), recording());
    assert_eq!(fs::read(outside).unwrap(), b"keep");
}

fn exercise_card() {
    assert_eq!(vexFileMountSD(), FRESULT::FR_OK);
    assert!(vexFileDriveStatus(0));
    assert!(!vexFileDriveStatus(1));
    let path = c"0:/runs/1.log";
    let mut bytes = recording();
    // SAFETY: all paths are terminated. Each buffer is valid for the requested
    // byte count and handles come from the SDK.
    unsafe {
        let f = vexFileOpenCreate(path.as_ptr());
        assert!(!f.is_null());
        let (header, body) = bytes.split_at_mut(FILE_HEADER.len());
        assert_eq!(
            vexFileWrite(header.as_mut_ptr().cast(), 1, header.len() as u32, f),
            header.len() as i32
        );
        vexFileClose(f);
        let f = vexFileOpenWrite(path.as_ptr());
        assert!(!f.is_null());
        assert_eq!(vexFileTell(f), header.len() as i32);
        assert_eq!(
            vexFileWrite(body.as_mut_ptr().cast(), 1, body.len() as u32, f),
            body.len() as i32
        );
        vexFileSync(f);
        vexFileClose(f);

        let mut listing = [0; 32];
        assert_eq!(
            vexFileDirectoryGet(
                c"/runs".as_ptr(),
                listing.as_mut_ptr(),
                listing.len() as u32
            ),
            FRESULT::FR_OK
        );
        assert_eq!(CStr::from_ptr(listing.as_ptr()), c"1.log\n");
        assert_eq!(vexFileStatus(c"runs".as_ptr()), 3);
        assert_eq!(vexFileStatus(path.as_ptr()), 1);
        let f = vexFileOpen(path.as_ptr(), c"rb".as_ptr());
        assert!(!f.is_null());
        assert_eq!(vexFileSize(f), bytes.len() as i32);
        let mut copy = vec![0u8; bytes.len()];
        assert_eq!(
            vexFileRead(copy.as_mut_ptr().cast(), 1, copy.len() as u32, f),
            bytes.len() as i32
        );
        assert_eq!(copy, bytes);
        vexFileClose(f);
        assert!(vexFileOpenCreate(c"../outside.log".as_ptr()).is_null());
        #[cfg(unix)]
        for name in [c"file-link", c"directory-link/outside.log"] {
            assert!(vexFileOpenCreate(name.as_ptr()).is_null());
        }
        #[cfg(windows)]
        for name in [
            c"C:/outside.log",
            c"runs/1.log:stream",
            c"..\\outside.log",
            c"\\\\host\\share\\file",
        ] {
            assert!(vexFileOpenCreate(name.as_ptr()).is_null());
        }
    }
}
