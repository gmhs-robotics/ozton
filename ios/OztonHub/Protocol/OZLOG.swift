import Foundation

enum OZLOG {
    static let version = 6
    static let contentType = "application/vnd.ozton.ozlog"
    static let header = Data([0x4f, 0x5a, 0x4c, 0x4f, 0x47, UInt8(version), 0xfb])
    private static let maximumPayloadBytes = 8_192

    enum Value: Equatable {
        case bool(Bool), unsigned(UInt64), signed(Int64), number(Double), text(String), bytes(Data)
    }

    struct Record {
        let stream: UInt64
        let time: UInt64?
        let kind: String
        let fields: [String: Value]
    }

    static func encode(_ batch: PoseBatch) throws -> Data {
        var output = header
        try append("STREAM_SOURCE", time: nil, fields: [("category", .text("external_observation"))], to: &output)
        for pose in batch.poses {
            guard let exposure = pose.captureTimeUnixUs, exposure > 0, let map = pose.fieldMap
            else { throw CompanionError.invalidPoseBatch }

            let time = UInt64(exposure)
            let identity = try identity(map)
            let sequence: [(String, Value)] = [("sequence", .unsigned(pose.sequence))]
            let camera = position(pose.xM, pose.yM, pose.headingRad) + sequence + identity
            let projectionFields = try projection(pose.projection, prefix: "projection.")
            let viewpointFields = try projection(pose.viewpoint, prefix: "viewpoint.")
            try append("CAMERA_POSE", time: time, fields: camera + projectionFields + viewpointFields, to: &output)

            if let reference = pose.robotReference {
                guard reference.captureUnixUs == exposure else { throw CompanionError.invalidPoseBatch }
                var fields = position(reference.xM, reference.yM, reference.headingRad) + sequence + identity
                fields += [
                    ("method", .text("observed")),
                    ("lock_id", .text(reference.lockID)),
                    ("tag_id", .unsigned(UInt64(reference.tagID))),
                    ("confidence", .number(reference.confidence)),
                    ("reprojection_rmse_px", .number(reference.reprojectionRMSEPx))
                ]
                for (name, value) in [
                    ("x_std_m", reference.xStdM), ("y_std_m", reference.yStdM),
                    ("heading_std_rad", reference.headingStdRad)
                ] {
                    if let value { fields.append((name, .number(value))) }
                }
                try append("ROBOT_POSE", time: time, fields: fields, to: &output)
            }
        }
        return output
    }

    private static func position(_ x: Double, _ y: Double, _ heading: Double) -> [(String, Value)] {
        [("x_m", .number(x)), ("y_m", .number(y)), ("heading_rad", .number(heading))]
    }

    private static func identity(_ map: FieldMapIdentity) throws -> [(String, Value)] {
        guard let revision = UInt64(exactly: map.revision) else { throw CompanionError.invalidPoseBatch }
        return [("field_map_id", .text(map.id)), ("field_map_revision", .unsigned(revision))]
    }

    private static func projection(_ projection: PoseProjection?, prefix: String) throws -> [(String, Value)] {
        guard let projection else { return [] }
        guard projection.forward.count == 3, projection.up.count == 3 else { throw CompanionError.invalidPoseBatch }
        var fields: [(String, Value)] = [
            ("height_m", .number(projection.heightM)),
            ("forward_x", .number(projection.forward[0])), ("forward_y", .number(projection.forward[1])),
            ("forward_z", .number(projection.forward[2])),
            ("up_x", .number(projection.up[0])), ("up_y", .number(projection.up[1])),
            ("up_z", .number(projection.up[2])),
            ("fx", .number(projection.fx)), ("fy", .number(projection.fy)),
            ("cx", .number(projection.cx)), ("cy", .number(projection.cy))
        ]
        if let sequence = projection.frameSequence { fields.append(("sequence", .unsigned(sequence))) }
        if let aspect = projection.imageAspectRatio { fields.append(("aspect", .number(aspect))) }
        if let map = projection.fieldMap { fields += try identity(map) }
        return fields.map { (prefix + $0.0, $0.1) }
    }

    private static func append(
        _ kind: String, time: UInt64?, fields: [(String, Value)], to output: inout Data
    ) throws {
        var payload = Data([0, time == nil ? 0 : 1])
        if let time { integer(time, to: &payload) }
        try label(kind, to: &payload)
        for (name, value) in fields {
            try label(name, to: &payload)
            switch value {
            case let .bool(value):
                payload.append(value ? 1 : 0)
            case let .unsigned(value):
                payload.append(2)
                integer(value, to: &payload)
            case let .signed(value):
                payload.append(3)
                integer(UInt64(bitPattern: (value << 1) ^ (value >> 63)), to: &payload)
            case let .number(value):
                let narrow = Float(value)
                if Double(narrow).bitPattern == value.bitPattern {
                    payload.append(4)
                    fixed(narrow.bitPattern, to: &payload)
                } else {
                    payload.append(5)
                    fixed(value.bitPattern, to: &payload)
                }
            case let .text(value):
                try blob(Data(value.utf8), tag: 6, to: &payload)
            case let .bytes(value):
                try blob(value, tag: 7, to: &payload)
            }
            guard payload.count <= maximumPayloadBytes else { throw CompanionError.invalidPoseBatch }
        }
        let length = UInt16(payload.count)
        let checksumStart = output.count + 2
        output.append(contentsOf: [0xd3, 0xfc])
        fixed(length, to: &output)
        output.append(payload)
        let crc = checksum(output[checksumStart..<output.count])
        fixed(crc, to: &output)
    }

    private static func label(_ value: String, to output: inout Data) throws {
        guard let length = UInt8(exactly: value.utf8.count), length != 0 else {
            throw CompanionError.invalidPoseBatch
        }
        output.append(length)
        output.append(contentsOf: value.utf8)
    }

    private static func blob(_ value: Data, tag: UInt8, to output: inout Data) throws {
        guard value.count <= maximumPayloadBytes else { throw CompanionError.invalidPoseBatch }
        output.append(tag)
        integer(UInt64(value.count), to: &output)
        output.append(value)
    }

    private static func integer(_ value: UInt64, to output: inout Data) {
        var remaining = value
        while remaining >= 128 {
            output.append(UInt8(truncatingIfNeeded: remaining) | 128)
            remaining >>= 7
        }
        output.append(UInt8(remaining))
    }

    private static func fixed<T: FixedWidthInteger>(_ value: T, to output: inout Data) {
        var littleEndian = value.littleEndian
        withUnsafeBytes(of: &littleEndian) { output.append(contentsOf: $0) }
    }

    private static func checksum(_ bytes: Data) -> UInt16 {
        var crc: UInt16 = 0xffff
        for byte in bytes {
            let mixed = (crc >> 8) ^ UInt16(byte)
            let folded = mixed ^ (mixed >> 4)
            crc = (crc << 8) ^ (folded << 12) ^ (folded << 5) ^ folded
        }
        return crc
    }

    /// The live renderer accepts complete snapshots with a valid checksum on every record.
    static func records(_ data: Data, visit: (Record) throws -> Void) throws {
        var start = data.startIndex
        while start < data.endIndex {
            try Task.checkCancellation()
            guard data.endIndex - start >= 6, data[start] == 0xd3, data[start + 1] == 0xfc
            else { throw CompanionError.invalidResponse }
            let length = Int(data[start + 2]) | (Int(data[start + 3]) << 8)
            let end = start + 4 + length
            guard (4...maximumPayloadBytes).contains(length), end + 2 <= data.endIndex,
                  checksum(data[(start + 2)..<end]) == (UInt16(data[end]) | (UInt16(data[end + 1]) << 8))
            else { throw CompanionError.invalidResponse }
            var input = Input(bytes: data[(start + 4)..<end])
            let stream = try input.integer()
            let flags = try input.byte()
            guard flags <= 1 else { throw CompanionError.invalidResponse }
            let time = flags == 1 ? try input.integer() : nil
            let kind = try input.label()
            var fields = [String: Value]()
            while !input.bytes.isEmpty {
                let name = try input.label()
                let value = try input.value()
                guard fields.updateValue(value, forKey: name) == nil else { throw CompanionError.invalidResponse }
            }
            try visit(Record(stream: stream, time: time, kind: kind, fields: fields))
            start = end + 2
        }
    }

    private struct Input {
        var bytes: Data

        mutating func take(_ count: Int) throws -> Data {
            guard count <= bytes.count else { throw CompanionError.invalidResponse }
            let value = bytes.prefix(count)
            bytes = bytes.dropFirst(count)
            return value
        }

        mutating func byte() throws -> UInt8 {
            guard let value = try take(1).first else { throw CompanionError.invalidResponse }
            return value
        }

        mutating func integer() throws -> UInt64 {
            var value: UInt64 = 0
            for shift in stride(from: 0, to: 64, by: 7) {
                let byte = try byte()
                guard shift < 63 || byte <= 1 else { throw CompanionError.invalidResponse }
                value |= UInt64(byte & 127) << shift
                if byte < 128 {
                    guard shift == 0 || byte != 0 else { throw CompanionError.invalidResponse }
                    return value
                }
            }
            throw CompanionError.invalidResponse
        }

        mutating func label() throws -> String {
            let count = Int(try byte())
            guard count > 0, let label = String(data: try take(count), encoding: .utf8)
            else { throw CompanionError.invalidResponse }
            return label
        }

        mutating func blob() throws -> Data {
            guard let count = Int(exactly: try integer()) else { throw CompanionError.invalidResponse }
            return try take(count)
        }

        mutating func fixed<T: FixedWidthInteger>(_ type: T.Type) throws -> T {
            let value = try take(MemoryLayout<T>.size)
            return T(littleEndian: value.withUnsafeBytes { $0.loadUnaligned(as: type) })
        }

        mutating func value() throws -> Value {
            switch try byte() {
            case 0: return .bool(false)
            case 1: return .bool(true)
            case 2: return .unsigned(try integer())
            case 3:
                let value = try integer()
                return .signed(Int64(value >> 1) ^ -Int64(value & 1))
            case 4: return .number(Double(Float(bitPattern: try fixed(UInt32.self))))
            case 5: return .number(Double(bitPattern: try fixed(UInt64.self)))
            case 6:
                guard let text = String(data: try blob(), encoding: .utf8) else { throw CompanionError.invalidResponse }
                return .text(text)
            case 7: return .bytes(try blob())
            default: throw CompanionError.invalidResponse
            }
        }
    }
}
