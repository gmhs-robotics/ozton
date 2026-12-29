import Foundation
import simd

/// A rest assembly in Hub view coordinates (right, up, -forward), in metres.
struct RobotMesh: Sendable, Identifiable {
    struct Part: Sendable {
        let vertices: Data
        let indices: Data
        let transforms: [simd_float4x4]
    }

    static let byteLimit = 32 * 1024 * 1024
    let id = UUID()
    let parts: [Part]

    static func example() async throws -> Self {
        guard let url = Bundle.main.url(forResource: "Drivetrain", withExtension: "ozmesh") else {
            throw CocoaError(.fileNoSuchFile)
        }
        return try await read(url)
    }

    static func read(_ url: URL) async throws -> Self {
        let size = try url.resourceValues(forKeys: [.fileSizeKey]).fileSize
        guard let size, size <= byteLimit else { throw CocoaError(.fileReadTooLarge) }
        return try Self(data: Data(contentsOf: url, options: .mappedIfSafe))
    }

    init(data: Data) throws {
        let invalid = CocoaError(.fileReadCorruptFile)
        guard data.count <= Self.byteLimit, data.starts(with: "OZM1".utf8) else { throw invalid }
        var parts: [Part] = []
        var copies = 0
        try data.withUnsafeBytes { (bytes: UnsafeRawBufferPointer) in
            var cursor = 4
            func word(_ at: Int) -> Int {
                Int(UInt32(littleEndian: bytes.loadUnaligned(fromByteOffset: at, as: UInt32.self)))
            }
            func float(_ at: Int) -> Float {
                Float(bitPattern: UInt32(word(at)))
            }
            while cursor < data.count {
                try Task.checkCancellation()
                guard data.count - cursor >= 12 else { throw invalid }
                let vertices = word(cursor), indices = word(cursor + 4), count = word(cursor + 8)
                cursor += 12
                copies += count
                let start = cursor + vertices * 28
                let end = start + indices * 4
                guard vertices > 0, indices > 0, indices.isMultiple(of: 3),
                      count > 0, copies <= 16384, end + count * 64 <= data.count else { throw invalid }
                // SceneKit treats integer color components as raw values. Expand the
                // packed RGBA bytes to unit floats before constructing geometry.
                var attributes = [Float]()
                attributes.reserveCapacity(vertices * 10)
                for offset in stride(from: cursor, to: start, by: 28) {
                    for component in 0..<6 {
                        let value = float(offset + component * 4)
                        guard value.isFinite else { throw invalid }
                        attributes.append(value)
                    }
                    for channel in 24..<28 {
                        attributes.append(Float(bytes[offset + channel]) / 255)
                    }
                }
                for offset in stride(from: start, to: end, by: 4) where word(offset) >= vertices {
                    throw invalid
                }
                let transforms = try (0..<count).map { index -> simd_float4x4 in
                    let matrix = bytes.loadUnaligned(fromByteOffset: end + index * 64, as: simd_float4x4.self)
                    guard matrix.determinant.isFinite, matrix.determinant != 0,
                          matrix.columns.3.w == 1 else { throw invalid }
                    return matrix
                }
                parts.append(Part(vertices: attributes.withUnsafeBytes { Data($0) },
                                  indices: data.subdata(in: start..<end), transforms: transforms))
                cursor = end + count * 64
            }
        }
        guard !parts.isEmpty else { throw invalid }
        self.parts = parts
    }
}
