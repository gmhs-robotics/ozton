import Foundation
import simd

/// Geometry packaged directly from the Hub's versioned field map.
struct FieldLandmarkMap: Decodable, Sendable {
    struct Strip: Decodable, Sendable {
        let id: UInt32
        let phase: Int
        let startTopCornerM: [Float]
        let columnTangent: [Float]
        let inwardNormal: [Float]
    }

    struct GPS: Decodable, Sendable {
        let innerWallM: Float
        let stripTopM: Float
        let rowHeightM: Float
        let columnsPerStrip: Int
        let lfsrSeed: UInt8
        let lfsrTapMask: UInt8
        let strips: [Strip]

        var pattern: [UInt8] {
            var state = lfsrSeed
            return (0..<255).flatMap { _ -> [UInt8] in
                let bit = state & 1
                state = (state >> 1) | (UInt8((state & lfsrTapMask).nonzeroBitCount & 1) << 7)
                return [bit, 1 - bit]
            }
        }

        var columnWidth: Float { 2 * innerWallM / Float(columnsPerStrip) }

        /// Minimum distance between any two registered words at this length.
        /// Two words cannot explain the same observation within this distance
        /// when each wrong bit costs two and each unreadable bit costs one.
        func minimumCodeDistance(length: Int, pattern: [UInt8]) -> UInt32 {
            let mask = UInt32.max >> (UInt32.bitWidth - length)
            var words: [UInt32] = []
            for strip in strips {
                var word: UInt32 = 0
                for column in 0..<columnsPerStrip {
                    word = ((word << 1) | UInt32(pattern[(strip.phase + column) % pattern.count])) & mask
                    if column + 1 >= length { words.append(word) }
                }
            }
            var minimum = length
            for index in words.indices {
                for other in words[..<index] {
                    minimum = min(minimum, (words[index] ^ other).nonzeroBitCount)
                }
            }
            return UInt32(minimum)
        }
    }

    struct Tag: Decodable, Sendable {
        let id: UInt32
        let code: String
        let cornersM: [[Float]]
    }

    struct AprilTag: Decodable, Sendable {
        let family: String
        let robotIdRange: [UInt32]
        let widthAtBorder: Int
        let totalWidth: Int
        let bitCells: [[UInt32]]
        let tags: [Tag]
    }

    let schemaVersion: Int
    let id: String
    let revision: Int
    let gps: GPS
    let apriltag: AprilTag

    static func load(bundle: Bundle = .main) throws -> Self {
        guard let url = bundle.url(forResource: "v1", withExtension: "json") else {
            throw LoadError.resourceMissing
        }
        let decoder = JSONDecoder()
        decoder.keyDecodingStrategy = .convertFromSnakeCase
        let map = try decoder.decode(Self.self, from: Data(contentsOf: url))
        guard map.isSupported else { throw LoadError.invalidMap }
        return map
    }

    private var isSupported: Bool {
        guard schemaVersion == 1, !id.isEmpty, revision > 0,
              gps.innerWallM.isFinite, gps.innerWallM > 0,
              gps.stripTopM.isFinite, gps.rowHeightM.isFinite, gps.rowHeightM > 0,
              gps.columnsPerStrip == 127, gps.lfsrSeed != 0, gps.lfsrTapMask != 0,
              gps.strips.count == 4, Set(gps.strips.map(\.id)).count == 4,
              gps.strips.allSatisfy({ $0.id > 0 && $0.phase >= 0 && $0.phase < 510
                  && Self.isPoint($0.startTopCornerM)
                  && Self.isUnitHorizontal($0.columnTangent)
                  && Self.isUnitHorizontal($0.inwardNormal) }),
              apriltag.family == "tag36h11", apriltag.widthAtBorder == 8, apriltag.totalWidth == 10,
              apriltag.robotIdRange.count == 2, apriltag.robotIdRange[0] <= apriltag.robotIdRange[1],
              apriltag.bitCells.count == 36, Set(apriltag.bitCells).count == 36,
              apriltag.bitCells.allSatisfy({ $0.count == 2 && $0.allSatisfy { (1...6).contains($0) } }),
              apriltag.tags.isEmpty
        else { return false }
        return true
    }

    private static func isPoint(_ point: [Float]) -> Bool {
        point.count == 3 && point.allSatisfy(\.isFinite)
    }

    private static func isUnitHorizontal(_ point: [Float]) -> Bool {
        isPoint(point) && abs(point[2]) < 1e-5 && abs(point[0] * point[0] + point[1] * point[1] - 1) < 1e-5
    }

    enum LoadError: LocalizedError {
        case resourceMissing
        case invalidMap

        var errorDescription: String? {
            switch self {
            case .resourceMissing: "Field map is missing."
            case .invalidMap: "Field map geometry or format is unsupported."
            }
        }
    }
}
