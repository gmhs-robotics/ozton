use std::{
    fs, io,
    path::{Path, PathBuf},
    sync::Mutex,
    time::Duration,
};

use ozton_analysis::log::RecordingFile;
use ozton_diagnostics::wire::{self, Value};

use super::Pose;
use crate::field_map::Identity;

pub(super) struct Recording {
    pub path: PathBuf,
    file: Mutex<RecordingFile>,
}

impl Recording {
    pub(super) fn create(dir: &Path, publisher: &str) -> io::Result<Self> {
        fs::create_dir_all(dir)?;
        let path = dir.join(crate::desktop_field::capture_name("camera"));
        let mut metadata = Vec::new();
        wire::encode(
            &mut metadata,
            "RECORDING_SOURCE",
            None,
            [
                ("source", Value::Text("camera")),
                ("publisher", Value::Text(publisher)),
                ("clock", Value::Text("unix_microseconds")),
            ],
        )?;
        let file = Mutex::new(RecordingFile::create(&path, &metadata)?);
        Ok(Self { path, file })
    }

    pub(super) fn append(&self, poses: &[Pose], map: &Identity) -> io::Result<()> {
        let mut record = Vec::new();
        let mut batch = Vec::new();
        for pose in poses {
            Self::encode_pose(pose, map, &mut record, &mut batch)?;
        }

        self.file
            .lock()
            .map_err(|_| io::Error::other("camera recording writer failed"))?
            .append_now(&batch)
    }

    fn encode_pose(
        pose: &Pose,
        map: &Identity,
        record: &mut Vec<u8>,
        batch: &mut Vec<u8>,
    ) -> io::Result<()> {
        let capture = pose.capture_time_unix_us.ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidInput, "missing camera exposure time")
        })?;
        wire::encode(
            record,
            "CAMERA_POSE",
            Some(Duration::from_micros(capture)),
            [
                ("sequence", Value::Unsigned(pose.sequence)),
                ("x_m", measurement(pose.x_m)),
                ("y_m", measurement(pose.y_m)),
                ("heading_rad", measurement(pose.heading_rad)),
                ("field_map_id", Value::Text(&map.id)),
                (
                    "field_map_revision",
                    Value::Unsigned(u64::from(map.revision)),
                ),
            ],
        )?;
        batch.extend_from_slice(record);
        if let Some(reference) = &pose.robot_reference {
            wire::encode(
                record,
                "ROBOT_POSE",
                Some(Duration::from_micros(reference.capture_unix_us)),
                [
                    ("source", Value::Text("camera")),
                    ("sequence", Value::Unsigned(pose.sequence)),
                    ("x_m", measurement(reference.x_m)),
                    ("y_m", measurement(reference.y_m)),
                    ("heading_rad", measurement(reference.heading_rad)),
                    ("field_map_id", Value::Text(&map.id)),
                    (
                        "field_map_revision",
                        Value::Unsigned(u64::from(map.revision)),
                    ),
                    ("lock_id", Value::Text(&reference.lock_id)),
                    ("tag_id", Value::Unsigned(u64::from(reference.tag_id))),
                    ("confidence", measurement(reference.confidence)),
                    (
                        "reprojection_rmse_px",
                        measurement(reference.reprojection_rmse_px),
                    ),
                ],
            )?;
            batch.extend_from_slice(record);
        }
        Ok(())
    }
}

fn measurement(value: f32) -> Value<'static> {
    Value::Number(f64::from(value))
}
