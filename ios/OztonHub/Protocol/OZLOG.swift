import FlatBuffers
import Foundation

/// Native OZLOG v5 recording bytes. HTTPS carries them unchanged.
enum OZLOG {
    static let contentType = "application/vnd.ozton.ozlog"
    static let header = Data([0x4f, 0x5a, 0x4c, 0x4f, 0x47, 5, 0xfb])
    private static let maximumPayloadBytes = 8_192

    static func encode(_ batch: PoseBatch) throws -> Data {
        var output = header
        var builder = FlatBufferBuilder(initialSize: 512)
        let source = OzLog_StreamSource.createStreamSource(&builder, category: .externalobservation)
        try append(&builder, .streamsource, source, time: nil, to: &output)

        for pose in batch.poses {
            guard let exposure = pose.captureTimeUnixUs, exposure > 0, let map = pose.fieldMap
            else { throw CompanionError.invalidPoseBatch }

            let fieldMap = try encode(map, into: &builder)
            let projection = try encode(pose.projection, into: &builder)
            let viewpoint = try encode(pose.viewpoint, into: &builder)
            let camera = OzLog_CameraPose.createCameraPose(
                &builder, sequence: pose.sequence,
                position: OzLog_PlanarPose(xM: pose.xM, yM: pose.yM, headingRad: pose.headingRad),
                fieldMapOffset: fieldMap, projectionOffset: projection, viewpointOffset: viewpoint
            )
            try append(&builder, .camerapose, camera, time: UInt64(exposure), to: &output)

            if let reference = pose.robotReference {
                guard reference.captureUnixUs == exposure, let tagID = UInt64(exactly: reference.tagID),
                      reference.lockID.utf8.count <= maximumPayloadBytes
                else { throw CompanionError.invalidPoseBatch }
                let observationMap = try encode(map, into: &builder)
                let lockID = builder.create(string: reference.lockID)
                let observation = OzLog_Observation.createObservation(
                    &builder, sequence: pose.sequence, fieldMapOffset: observationMap, lockIdOffset: lockID,
                    tagId: tagID, confidence: reference.confidence, reprojectionRmsePx: reference.reprojectionRMSEPx
                )
                let robot = OzLog_RobotPose.createRobotPose(
                    &builder, method: .observed,
                    position: OzLog_PlanarPose(xM: reference.xM, yM: reference.yM, headingRad: reference.headingRad),
                    xStdM: reference.xStdM, yStdM: reference.yStdM, headingStdRad: reference.headingStdRad,
                    observationOffset: observation
                )
                try append(&builder, .robotpose, robot, time: UInt64(exposure), to: &output)
            }
        }
        return output
    }

    private static func encode(_ map: FieldMapIdentity, into builder: inout FlatBufferBuilder) throws -> Offset {
        guard let revision = UInt64(exactly: map.revision), map.id.utf8.count <= maximumPayloadBytes
        else { throw CompanionError.invalidPoseBatch }
        let id = builder.create(string: map.id)
        return OzLog_FieldMap.createFieldMap(&builder, idOffset: id, revision: revision)
    }

    private static func encode(_ projection: PoseProjection?, into builder: inout FlatBufferBuilder) throws -> Offset {
        guard let projection else { return Offset() }
        guard projection.forward.count == 3, projection.up.count == 3
        else { throw CompanionError.invalidPoseBatch }
        let forward = projection.forward
        let up = projection.up
        let map = try projection.fieldMap.map { try encode($0, into: &builder) } ?? Offset()
        return OzLog_CameraProjection.createCameraProjection(
            &builder, frameSequence: projection.frameSequence, heightM: projection.heightM,
            forward: OzLog_Vector3(x: forward[0], y: forward[1], z: forward[2]),
            up: OzLog_Vector3(x: up[0], y: up[1], z: up[2]),
            fx: projection.fx, fy: projection.fy, cx: projection.cx, cy: projection.cy,
            fieldMapOffset: map, imageAspectRatio: projection.imageAspectRatio
        )
    }

    private static func append(
        _ builder: inout FlatBufferBuilder, _ type: OzLog_Payload, _ payload: Offset,
        time: UInt64?, to output: inout Data
    ) throws {
        let record = OzLog_Record.createRecord(&builder, timestampUs: time, payloadType: type, payloadOffset: payload)
        OzLog_Record.finish(&builder, end: record)
        guard builder.size <= maximumPayloadBytes else { throw CompanionError.invalidPoseBatch }
        let length = Int(builder.size)
        let size = [UInt8(length & 255), UInt8(length >> 8)]
        let bytes = builder.data
        output.append(contentsOf: [0xd3, 0xfb])
        output.append(contentsOf: size)
        output.append(bytes)
        let crc = checksum(output.suffix(length + 2))
        output.append(contentsOf: [UInt8(crc & 255), UInt8(crc >> 8)])
        builder.clear(keepingCapacity: true)
    }

    private static func checksum(_ bytes: Data) -> UInt16 {
        var crc: UInt16 = 0xffff
        func update(_ byte: UInt8) {
            let mixed = (crc >> 8) ^ UInt16(byte)
            let folded = mixed ^ (mixed >> 4)
            crc = (crc << 8) ^ (folded << 12) ^ (folded << 5) ^ folded
        }
        bytes.forEach(update)
        return crc
    }

    /// Each transport packet carries complete native records without a file header.
    /// Corruption rejects the whole snapshot rather than leaving a partial pose set.
    static func records(_ data: Data, visit: (OzLog_Record) throws -> Void) throws {
        var start = data.startIndex
        while start < data.endIndex {
            try Task.checkCancellation()
            guard data.endIndex - start >= 6, data[start] == 0xd3, data[start + 1] == 0xfb
            else { throw CompanionError.invalidResponse }
            let length = Int(data[start + 2]) | (Int(data[start + 3]) << 8)
            let end = start + 4 + length
            guard (8...maximumPayloadBytes).contains(length), end + 2 <= data.endIndex,
                  checksum(data[(start + 2)..<end]) == (UInt16(data[end]) | (UInt16(data[end + 1]) << 8))
            else { throw CompanionError.invalidResponse }
            var buffer = ByteBuffer(data: Data(data[(start + 4)..<end]))
            let record: OzLog_Record = try getCheckedRoot(byteBuffer: &buffer, fileId: OzLog_Record.id)
            try visit(record)
            start = end + 2
        }
    }
}
