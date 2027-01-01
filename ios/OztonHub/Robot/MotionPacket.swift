import Foundation
import simd

struct MotionInfo: Decodable, Sendable {
    let stream: String
    let sequence: UInt64
    let frame: FieldSnapshot
    let geometry: Bool
    let geometryBytes: Int?
    let ozlog: Int?
    let mesh: String?
    let compact: Bool?
    let center: SIMD3<Float>
    let radius: Float
    let fieldRadius: Float
}

struct MotionPose: Sendable {
    let position: SIMD3<Float>
    let orientation: simd_quatf

    func matrix(from previous: Self, fraction: Float) -> simd_float4x4 {
        var result = simd_float4x4(simd_slerp(previous.orientation, orientation, fraction))
        result.columns.3 = SIMD4(previous.position + (position - previous.position) * fraction, 1)
        return result
    }
}

struct MotionBatch: Sendable {
    let vertices: Int
    let indices: Int
    let instances: Int
    let indexCount: Int
    let instanceCount: Int
    let translucent: Bool
}

struct MotionPacket: Sendable {
    let info: MotionInfo
    let poses: [MotionPose]
    let batches: [MotionBatch]

    // All offsets are relative to the start of the binary body, also used as the
    // Metal buffer. Check every indirect reference before handing it to the GPU.
    static func decode(_ packet: CompanionPacket) async throws -> Self {
        let info = try JSONDecoder().decode(MotionInfo.self, from: packet.metadata)
        guard info.radius > 0, info.fieldRadius > 0 else { throw CompanionError.invalidResponse }
        let compact = info.compact == true
        guard !compact || !info.geometry else { throw CompanionError.invalidResponse }
        let native: [MotionPose]?
        let assetEnd: Int
        if let revision = packet.renderRevision {
            guard info.ozlog == OZLOG.version, let size = info.geometryBytes, (0..<packet.image.count).contains(size),
                  info.geometry == (size > 0) else { throw CompanionError.invalidResponse }
            let data = try MotionRecords.decode(packet.image.dropFirst(size), info: info, revision: revision)
            native = try data.withUnsafeBytes { bytes in
                var input = Reader(bytes: bytes)
                return try input.poses(count: bytes.count / (compact ? 14 : 28), compact: compact)
            }
            assetEnd = size
        } else {
            guard info.ozlog == nil, info.geometryBytes == nil else { throw CompanionError.invalidResponse }
            native = nil
            assetEnd = packet.image.count
        }
        return try packet.image.prefix(assetEnd).withUnsafeBytes { bytes in
            var input = Reader(bytes: bytes)
            let poses: [MotionPose]
            if let native {
                poses = native
            } else {
                let count = try input.word()
                guard (2...8192).contains(count) else { throw CompanionError.invalidResponse }
                poses = try input.poses(count: count, compact: compact)
            }
            var batches = [MotionBatch]()
            if info.geometry {
                let batchCount = try input.word()
                guard (1...16384).contains(batchCount) else { throw CompanionError.invalidResponse }
                for _ in 0..<batchCount {
                    try Task.checkCancellation()
                    batches.append(try input.batch(poses: poses.count))
                }
            }
            guard input.offset == bytes.count else { throw CompanionError.invalidResponse }
            return MotionPacket(info: info, poses: poses, batches: batches)
        }
    }

    private struct Reader {
        let bytes: UnsafeRawBufferPointer
        var offset = 0

        mutating func poses(count: Int, compact: Bool) throws -> [MotionPose] {
            var poses = [MotionPose]()
            poses.reserveCapacity(count)
            for _ in 0..<count {
                let p: SIMD3<Float>
                let q: SIMD4<Float>
                if compact {
                    p = try SIMD3(short(), short(), short()) / 8192
                    q = try SIMD4(short(), short(), short(), short()) / 32767
                } else {
                    p = try SIMD3(scalar(), scalar(), scalar())
                    q = try SIMD4(scalar(), scalar(), scalar(), scalar())
                }
                guard (0.99...1.01).contains(simd_length_squared(q)) else { throw CompanionError.invalidResponse }
                poses.append(MotionPose(position: p, orientation: simd_quatf(vector: simd_normalize(q))))
            }
            return poses
        }

        mutating func word() throws -> Int {
            guard offset + 4 <= bytes.count else { throw CompanionError.invalidResponse }
            defer { offset += 4 }
            return Int(bytes.loadUnaligned(fromByteOffset: offset, as: UInt32.self).littleEndian)
        }

        mutating func short() throws -> Float {
            guard offset + 2 <= bytes.count else { throw CompanionError.invalidResponse }
            defer { offset += 2 }
            return Float(bytes.loadUnaligned(fromByteOffset: offset, as: Int16.self).littleEndian)
        }

        mutating func scalar() throws -> Float {
            let value = Float(bitPattern: UInt32(try word()))
            guard value.isFinite else { throw CompanionError.invalidResponse }
            return value
        }

        mutating func batch(poses: Int) throws -> MotionBatch {
            let vertices = try word(), indices = try word(), instances = try word(), alpha = try word()
            guard vertices > 0, indices > 0, indices.isMultiple(of: 3), instances > 0, alpha <= 1,
                  offset + vertices * 16 + indices * 4 + instances * 68 <= bytes.count else {
                throw CompanionError.invalidResponse
            }
            let start = offset
            for _ in 0..<vertices {
                for _ in 0..<3 { _ = try scalar() }
                offset += 4
            }
            let elements = offset
            for _ in 0..<indices {
                guard try word() < vertices else { throw CompanionError.invalidResponse }
            }
            let transforms = offset
            for _ in 0..<instances {
                guard try word() < poses else { throw CompanionError.invalidResponse }
                for _ in 0..<16 { _ = try scalar() }
            }
            return MotionBatch(vertices: start, indices: elements, instances: transforms,
                               indexCount: indices, instanceCount: instances, translucent: alpha == 1)
        }
    }
}
