use std::{collections::BTreeMap, io, path::Path};

use ozton_log::{self as wire, mixed, Value};

use super::{encode::encode_row, InputInfo, MixedInput};
use crate::{
    log::{RecordingFile, Row},
    AnalysisError,
};

/// Single-writer capture. Supply each producer's rows once, in arrival order.
/// Flush publishes a readable prefix. Finish syncs the last batch to disk.
pub struct MixedWriter {
    file: RecordingFile,
    associations: super::Associations,
    inputs: Vec<InputInfo>,
    next_stream: u64,
    frame: Vec<u8>,
}

impl MixedWriter {
    pub fn create(path: &Path) -> io::Result<Self> {
        let mut frame = Vec::new();
        wire::encode(
            &mut frame,
            mixed::SESSION,
            None,
            [("version", Value::Unsigned(mixed::VERSION))],
        )?;
        Ok(Self {
            associations: Default::default(),
            file: RecordingFile::create(path, &frame)?,
            inputs: Vec::new(),
            next_stream: 1,
            frame,
        })
    }

    pub fn attach(&mut self, info: &InputInfo) -> Result<usize, AnalysisError> {
        info.validate()?;
        if self
            .inputs
            .iter()
            .any(|i| i.id == info.id && i.epoch == info.epoch)
        {
            return Err("Duplicate recording input and connection epoch".into());
        }
        let index = self.inputs.len();
        let bytes = serde_json::to_vec(info)?;
        wire::encode(
            &mut self.frame,
            mixed::INPUT,
            None,
            [
                ("index", Value::Unsigned(index as u64)),
                ("context", Value::Bytes(&bytes)),
            ],
        )?;
        self.file.append(&self.frame)?;
        self.inputs.push(InputInfo {
            streams: BTreeMap::new(),
            ..info.clone()
        });
        Ok(index)
    }

    /// Record a late anchor, re-lock, pause or speed change without editing any packets.
    pub fn align(
        &mut self,
        index: usize,
        segment: crate::synchronized::ClockSegment,
    ) -> Result<(), AnalysisError> {
        let input = self
            .inputs
            .get_mut(index)
            .ok_or("Unregistered recording input")?;
        let aligned = input.aligned(segment)?;
        let bytes = serde_json::to_vec(&segment)?;
        wire::encode(
            &mut self.frame,
            mixed::ALIGNMENT,
            None,
            [
                ("index", Value::Unsigned(index as u64)),
                ("segment", Value::Bytes(&bytes)),
            ],
        )?;
        self.file.append(&self.frame)?;
        *input = aligned;
        Ok(())
    }

    pub fn append(&mut self, index: usize, row: &Row) -> Result<(), AnalysisError> {
        let input = self
            .inputs
            .get_mut(index)
            .ok_or("Unregistered recording input")?;
        self.associations.observe(&input.entity, row)?;
        let stream = if let Some(&stream) = input.streams.get(&row.stream_id) {
            stream
        } else {
            let stream = self.next_stream;
            wire::encode(
                &mut self.frame,
                mixed::STREAM,
                None,
                [
                    ("index", Value::Unsigned(index as u64)),
                    ("local", Value::Unsigned(row.stream_id)),
                    ("stream", Value::Unsigned(stream)),
                ],
            )?;
            self.file.append(&self.frame)?;
            self.next_stream += 1;
            input.streams.insert(row.stream_id, stream);
            stream
        };
        encode_row(&mut self.frame, stream, row)?;
        self.file.append(&self.frame)?;
        Ok(())
    }

    /// Include all initial declarations and retained rows before appending new arrivals.
    pub fn append_input(&mut self, input: &MixedInput<'_>) -> Result<usize, AnalysisError> {
        let index = self.attach(&input.info)?;
        let mut rows: Vec<_> = input.session.rows.iter().collect();
        rows.sort_by_key(|row| row.line);
        for row in rows {
            self.append(index, row)?;
        }
        Ok(index)
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.file.flush()
    }

    pub fn finish(mut self) -> io::Result<()> {
        if self.inputs.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "No inputs to record",
            ));
        }
        self.file.sync()
    }
}

/// Publish atomically after every selected input has been captured successfully.
/// Existing files (including source recordings) are never overwritten.
pub fn save_mixed(path: &Path, inputs: &[MixedInput<'_>]) -> Result<(), AnalysisError> {
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let staging = tempfile::tempdir_in(parent)?;
    let tmp = staging.path().join("recording");
    let mut writer = MixedWriter::create(&tmp)?;
    for input in inputs {
        writer.append_input(input)?;
    }
    writer.finish()?;
    tempfile::TempPath::try_from_path(tmp)?
        .persist_noclobber(path)
        .map_err(|e| e.error)?;
    Ok(())
}
