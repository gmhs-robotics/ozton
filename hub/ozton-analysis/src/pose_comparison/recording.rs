use std::{
    io::{self, BufWriter, Write},
    path::Path,
    time::Duration,
};

use ozton_log::{self as wire, Value};
use tempfile::NamedTempFile;

use super::{
    Alignment, Sample, Stream,
    fusion::{FusedPose, Fusion, METHOD},
};

pub(super) struct FusionRecording {
    file: BufWriter<NamedTempFile>,
    frame: Vec<u8>,
    field_map_id: Option<String>,
    field_map_revision: Option<u64>,
    previous: Option<(usize, usize, usize)>,
    segment: u64,
}

impl FusionRecording {
    pub(super) fn create(
        path: &Path,
        left: &Stream<'_>,
        right: &Stream<'_>,
        alignment: Alignment,
        max_gap_s: f64,
        fusion: &Fusion,
    ) -> io::Result<Self> {
        let parent = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        let mut file = BufWriter::new(NamedTempFile::new_in(parent)?);
        file.write_all(wire::FILE_HEADER)?;
        let mut frame = Vec::new();
        let [x, y, heading] = fusion.variance;
        let options = fusion.options();
        let mut fields = vec![
            ("method", Value::Text(METHOD)),
            ("left_weight", Value::Number(options.left_weight)),
            ("max_interpolation_gap_s", Value::Number(max_gap_s)),
            ("x_variance_m2", Value::Number(x)),
            ("y_variance_m2", Value::Number(y)),
            ("heading_variance_rad2", Value::Number(heading)),
        ];
        for key in ["clock", "clock_id"] {
            if let Some(value) = left.metadata.clock[key].as_str() {
                fields.push((key, Value::Text(value)));
            }
        }
        let map = |key: &str| {
            left.metadata
                .identity
                .get(key)
                .or_else(|| right.metadata.identity.get(key))
        };
        let field_map_id = map("field_map_id").and_then(serde_json::Value::as_str);
        let field_map_revision = map("field_map_revision").and_then(serde_json::Value::as_u64);
        fields.extend(field_map(field_map_id, field_map_revision));
        wire::encode(&mut frame, "STREAM_CONTEXT", None, fields)?;
        file.write_all(&frame)?;

        for (index, (side, stream, [x, y, heading])) in [
            ("left", left, options.left_variance),
            ("right", right, options.right_variance),
        ]
        .into_iter()
        .enumerate()
        {
            let input = &stream.recording;
            let mut fields = vec![
                ("side", Value::Text(side)),
                ("path", Value::Text(input.path)),
                ("session_index", Value::Unsigned(input.session_index as u64)),
                ("input_stream_id", Value::Unsigned(stream.stream_id)),
                ("input_source", Value::Text(input.source)),
                ("x_variance_m2", Value::Number(x)),
                ("y_variance_m2", Value::Number(y)),
                ("heading_variance_rad2", Value::Number(heading)),
            ];
            if let Some(Some(category)) = input.session.stream_sources.get(&stream.stream_id) {
                fields.push(("input_category", Value::Text(category.label())));
            }
            match alignment {
                Alignment::ElapsedOrigins { left_s, right_s } => {
                    fields.push(("origin_s", Value::Number([left_s, right_s][index])));
                }
                Alignment::TwoEvents { left_s, right_s } => {
                    let [first, second] = [left_s, right_s][index];
                    fields.push(("origin_s", Value::Number(first)));
                    fields.push(("second_event_s", Value::Number(second)));
                }
                Alignment::Synchronized { left, right } => {
                    let map = [left, right][index];
                    for (anchor, elapsed_key, session_key, uncertainty_key) in [
                        (
                            Some(map.first),
                            "elapsed_us",
                            "session_us",
                            "uncertainty_us",
                        ),
                        (
                            map.second,
                            "second_elapsed_us",
                            "second_session_us",
                            "second_uncertainty_us",
                        ),
                    ] {
                        if let Some(anchor) = anchor {
                            fields.push((elapsed_key, Value::Signed(anchor.elapsed_us)));
                            fields.push((session_key, Value::Signed(anchor.session_us)));
                            if let Some(error) = anchor.uncertainty_us {
                                fields.push((uncertainty_key, Value::Unsigned(error)));
                            }
                        }
                    }
                }
                Alignment::SharedClock => {}
            }
            wire::encode(&mut frame, "FUSION_INPUT", None, fields)?;
            file.write_all(&frame)?;
        }

        Ok(Self {
            file,
            frame,
            field_map_id: field_map_id.map(str::to_owned),
            field_map_revision,
            previous: None,
            segment: 0,
        })
    }

    pub(super) fn append(
        &mut self,
        index: usize,
        left: Sample,
        right: Sample,
        pose: FusedPose,
    ) -> io::Result<()> {
        // Preserve left-clock timestamps and break the trajectory at skipped samples or
        // changes in either input's localization registration or camera lock.
        if self
            .previous
            .is_some_and(|(previous, left_segment, right_segment)| {
                previous + 1 != index
                    || left_segment != left.segment
                    || right_segment != right.segment
            })
        {
            self.segment += 1;
        }
        self.previous = Some((index, left.segment, right.segment));
        let mut record = wire::RobotPose::new(
            wire::PoseMethod::Fused,
            [pose.x_m, pose.y_m, pose.heading_rad],
        );
        let [x, y, heading] = pose.variance.map(f64::sqrt);
        record.uncertainty = wire::PoseUncertainty {
            x_std_m: Some(x),
            y_std_m: Some(y),
            heading_std_rad: Some(heading),
        };
        record.encode(
            &mut self.frame,
            Duration::from_micros(left.time_us as u64),
            [("segment", Value::Unsigned(self.segment))]
                .into_iter()
                .chain(field_map(
                    self.field_map_id.as_deref(),
                    self.field_map_revision,
                )),
        )?;
        self.file.write_all(&self.frame)
    }

    pub(super) fn finish(self, path: &Path) -> io::Result<()> {
        if self.previous.is_none() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "No usable fused poses to record",
            ));
        }
        let file = self.file.into_inner().map_err(|error| error.into_error())?;
        file.as_file().sync_all()?;
        file.persist_noclobber(path).map_err(|error| error.error)?;
        Ok(())
    }
}

fn field_map<'a>(
    id: Option<&'a str>,
    revision: Option<u64>,
) -> impl Iterator<Item = (&'a str, Value<'a>)> + Clone {
    [
        id.map(|id| ("field_map_id", Value::Text(id))),
        revision.map(|revision| ("field_map_revision", Value::Unsigned(revision))),
    ]
    .into_iter()
    .flatten()
}
