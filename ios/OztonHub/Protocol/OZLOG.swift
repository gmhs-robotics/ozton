import Foundation

/// Native OZLOG v5 encoding for camera observations. HTTPS carries these bytes unchanged.
enum OZLOG {
    static let contentType = "application/vnd.ozton.ozlog"
    static let header = Data([0x4f, 0x5a, 0x4c, 0x4f, 0x47, 5])

    static func encode(_ batch: PoseBatch) throws -> Data {
        var output = header
        var source = Frame(name: "STREAM_SOURCE", time: nil)
        source.text("category", "external_observation")
        try source.append(to: &output)
        let encoder = JSONEncoder()
        encoder.outputFormatting = .sortedKeys
        for pose in batch.poses {
            guard let exposure = pose.captureTimeUnixUs, exposure > 0,
                  let map = pose.fieldMap, let revision = UInt64(exactly: map.revision)
            else { throw CompanionError.invalidPoseBatch }

            var camera = Frame(name: "CAMERA_POSE", time: UInt64(exposure))
            camera.unsigned("sequence", pose.sequence)
            camera.position(pose.xM, pose.yM, pose.headingRad)
            camera.text("field_map_id", map.id)
            camera.unsigned("field_map_revision", revision)
            // Intrinsics and projection are companion-specific camera metadata.
            if let projection = pose.projection {
                camera.text("projection", String(decoding: try encoder.encode(projection), as: UTF8.self))
            }
            if let viewpoint = pose.viewpoint {
                camera.text("viewpoint", String(decoding: try encoder.encode(viewpoint), as: UTF8.self))
            }
            try camera.append(to: &output)

            if let reference = pose.robotReference {
                guard reference.captureUnixUs == exposure, let tagID = UInt64(exactly: reference.tagID)
                else { throw CompanionError.invalidPoseBatch }
                var robot = Frame(name: "ROBOT_POSE", time: UInt64(exposure))
                robot.text("method", "observed")
                robot.position(reference.xM, reference.yM, reference.headingRad)
                robot.unsigned("sequence", pose.sequence)
                robot.text("field_map_id", map.id)
                robot.unsigned("field_map_revision", revision)
                robot.text("lock_id", reference.lockID)
                robot.unsigned("tag_id", tagID)
                robot.number("confidence", reference.confidence)
                robot.number("reprojection_rmse_px", reference.reprojectionRMSEPx)
                if let value = reference.xStdM { robot.number("x_std_m", value) }
                if let value = reference.yStdM { robot.number("y_std_m", value) }
                if let value = reference.headingStdRad { robot.number("heading_std_rad", value) }
                try robot.append(to: &output)
            }
        }
        return output
    }

    private struct Frame {
        var payload = Data()

        init(name: String, time: UInt64?) {
            varint(0) // Default stream.
            varint(time.map { $0 + 1 } ?? 0)
            varint(0)
            label(name)
        }

        mutating func position(_ x: Double, _ y: Double, _ heading: Double) {
            number("x_m", x)
            number("y_m", y)
            number("heading_rad", heading)
        }

        mutating func text(_ key: String, _ value: String) {
            field(key, tag: 0)
            varint(UInt64(value.utf8.count))
            payload.append(contentsOf: value.utf8)
        }

        mutating func unsigned(_ key: String, _ value: UInt64) {
            field(key, tag: 3)
            varint(value)
        }

        mutating func number(_ key: String, _ value: Double) {
            field(key, tag: 6)
            var bits = Float(value).bitPattern.littleEndian
            withUnsafeBytes(of: &bits) { payload.append(contentsOf: $0) }
        }

        private mutating func field(_ key: String, tag: UInt64) {
            // Inline field names are part of OZLOG and need no Swift symbol table.
            varint(tag)
            label(key)
        }

        private mutating func varint(_ value: UInt64) {
            var remaining = value
            while remaining >= 128 {
                payload.append(UInt8(remaining & 127) | 128)
                remaining >>= 7
            }
            payload.append(UInt8(remaining))
        }

        private mutating func label(_ name: String) {
            payload.append(UInt8(name.utf8.count))
            payload.append(contentsOf: name.utf8)
        }

        func append(to output: inout Data) throws {
            guard payload.count <= 4096 else { throw CompanionError.invalidPoseBatch }
            output.append(contentsOf: [0xd3, 5])
            let size = [UInt8(payload.count & 255), UInt8(payload.count >> 8)]
            output.append(contentsOf: size)
            output.append(payload)
            var crc: UInt16 = 0xffff
            func update(_ byte: UInt8) {
                let mixed = (crc >> 8) ^ UInt16(byte)
                let folded = mixed ^ (mixed >> 4)
                crc = (crc << 8) ^ (folded << 12) ^ (folded << 5) ^ folded
            }
            size.forEach(update)
            payload.forEach(update)
            output.append(contentsOf: [UInt8(crc & 255), UInt8(crc >> 8)])
        }
    }
}
