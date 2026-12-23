use std::time::Duration;

use ozton_log::{self as wire, flat};
use serde_json::Value;

pub(in crate::companion) fn ozlog_batch(poses: &[Value]) -> Vec<u8> {
    let mut output = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    wire::Source::ExternalObservation
        .encode(&mut frame, 0)
        .unwrap();
    output.extend_from_slice(&frame);
    for pose in poses {
        let exposure = pose["capture_time_unix_us"]
            .as_u64()
            .map(Duration::from_micros);
        let sequence = pose["sequence"].as_u64().unwrap();
        let map = &pose["field_map"];
        wire::encode_record(&mut frame, 0, exposure, |builder| {
            let field_map = field_map(builder, map);
            let projection = projection(builder, &pose["projection"]);
            let viewpoint = self::projection(builder, &pose["viewpoint"]);
            let camera = flat::CameraPose::create(
                builder,
                &flat::CameraPoseArgs {
                    sequence,
                    position: Some(&position(pose)),
                    field_map: Some(field_map),
                    projection,
                    viewpoint,
                },
            );
            Ok((flat::Payload::CameraPose, camera.as_union_value()))
        })
        .unwrap();
        output.extend_from_slice(&frame);
        if let Some(reference) = pose.get("robot_reference").filter(|value| !value.is_null()) {
            let exposure = reference["capture_unix_us"]
                .as_u64()
                .map(Duration::from_micros);
            wire::encode_record(&mut frame, 0, exposure, |builder| {
                let field_map = field_map(builder, map);
                let lock_id = builder.create_string(reference["lock_id"].as_str().unwrap());
                let observation = flat::Observation::create(
                    builder,
                    &flat::ObservationArgs {
                        sequence,
                        field_map: Some(field_map),
                        lock_id: Some(lock_id),
                        tag_id: reference["tag_id"].as_u64().unwrap(),
                        confidence: reference["confidence"].as_f64().unwrap(),
                        reprojection_rmse_px: reference["reprojection_rmse_px"].as_f64().unwrap(),
                    },
                );
                let robot = flat::RobotPose::create(
                    builder,
                    &flat::RobotPoseArgs {
                        method: flat::PoseMethod::Observed,
                        position: Some(&position(reference)),
                        x_std_m: reference["x_std_m"].as_f64(),
                        y_std_m: reference["y_std_m"].as_f64(),
                        heading_std_rad: reference["heading_std_rad"].as_f64(),
                        observation: Some(observation),
                        fields: None,
                    },
                );
                Ok((flat::Payload::RobotPose, robot.as_union_value()))
            })
            .unwrap();
            output.extend_from_slice(&frame);
        }
    }
    output
}

fn position(sample: &Value) -> flat::PlanarPose {
    let [x, y, heading] = ["x_m", "y_m", "heading_rad"].map(|key| sample[key].as_f64().unwrap());
    flat::PlanarPose::new(x, y, heading)
}

use wire::flatbuffers::{FlatBufferBuilder, WIPOffset};

fn field_map(
    builder: &mut FlatBufferBuilder<'static>,
    map: &Value,
) -> WIPOffset<flat::FieldMap<'static>> {
    let id = builder.create_string(map["id"].as_str().unwrap_or_default());
    flat::FieldMap::create(
        builder,
        &flat::FieldMapArgs {
            id: Some(id),
            revision: map["revision"].as_u64().unwrap_or_default(),
        },
    )
}

fn projection(
    builder: &mut FlatBufferBuilder<'static>,
    value: &Value,
) -> Option<WIPOffset<flat::CameraProjection<'static>>> {
    if value.is_null() {
        return None;
    }
    let vector = |key| {
        let array = value[key].as_array().unwrap();
        flat::Vector3::new(
            array[0].as_f64().unwrap(),
            array[1].as_f64().unwrap(),
            array[2].as_f64().unwrap(),
        )
    };
    let map = (!value["field_map"].is_null()).then(|| field_map(builder, &value["field_map"]));
    Some(flat::CameraProjection::create(
        builder,
        &flat::CameraProjectionArgs {
            frame_sequence: value["frame_sequence"].as_u64(),
            height_m: value["height_m"].as_f64().unwrap(),
            forward: Some(&vector("forward")),
            up: Some(&vector("up")),
            fx: value["fx"].as_f64().unwrap(),
            fy: value["fy"].as_f64().unwrap(),
            cx: value["cx"].as_f64().unwrap(),
            cy: value["cy"].as_f64().unwrap(),
            field_map: map,
            image_aspect_ratio: value["image_aspect_ratio"].as_f64(),
        },
    ))
}
