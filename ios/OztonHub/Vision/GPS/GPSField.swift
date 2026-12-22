import Foundation
import simd

/// Typed Swift constants for the portable VEX GPS field perimeter and stock
/// black-and-white Manchester LFSR strip hardware geometry.
/// Replaces the bundled JSON landmark map; AprilTag family data lives separately
/// in `RobotTagFamily`.
struct GPSField: Sendable {
    struct Strip: Identifiable, Sendable {
        let id: UInt32
        let phase: Int
        let startTopCornerM: SIMD3<Float>
        let columnTangent: SIMD3<Float>
        let inwardNormal: SIMD3<Float>
    }

    let schemaVersion: Int
    let id: String
    let revision: Int
    let innerWallM: Float
    let stripTopM: Float
    let rowHeightM: Float
    let columnsPerStrip: Int
    let lfsrSeed: UInt8
    let lfsrTapMask: UInt8
    let strips: [Strip]

    var identity: FieldMapIdentity {
        FieldMapIdentity(id: id, revision: revision)
    }

    var columnWidth: Float {
        2 * innerWallM / Float(columnsPerStrip)
    }

    /// 510-column top-row Manchester pattern (`1` = dark top / light bottom).
    var pattern: [UInt8] {
        var state = lfsrSeed
        var result: [UInt8] = []
        result.reserveCapacity(510)
        for _ in 0..<255 {
            let bit = state & 1
            state = (state >> 1) | (UInt8((state & lfsrTapMask).nonzeroBitCount & 1) << 7)
            result.append(bit)
            result.append(1 - bit)
        }
        return result
    }

    /// Minimum Hamming distance between any two registered words at `length`.
    /// Two words cannot explain the same observation within this distance when each
    /// wrong bit costs two and each unreadable bit costs one.
    func minimumCodeDistance(length: Int, pattern: [UInt8]) -> UInt32 {
        let mask = UInt32.max >> (UInt32.bitWidth - length)
        var words: [UInt32] = []
        words.reserveCapacity(strips.count * max(0, columnsPerStrip - length + 1))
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

    /// Stock portable VEX GPS field perimeter (`ozton-vex-gps` revision 1).
    /// Measurements match Ozton's field coordinate frame (`+x` right, `+y` forward, `+z` up, meters).
    static let portable = GPSField(
        schemaVersion: 1,
        id: "ozton-vex-gps",
        revision: 1,
        innerWallM: 1.78295,
        stripTopM: 0.290,
        rowHeightM: 0.029,
        columnsPerStrip: 127,
        lfsrSeed: 22,
        lfsrTapMask: 195,
        strips: [
            Strip(
                id: 1,
                phase: 80,
                startTopCornerM: SIMD3(1.78260, 1.78295, 0.290),
                columnTangent: SIMD3(0, -1, 0),
                inwardNormal: SIMD3(-1, 0, 0)
            ),
            Strip(
                id: 2,
                phase: 207,
                startTopCornerM: SIMD3(1.78295, -1.78260, 0.290),
                columnTangent: SIMD3(-1, 0, 0),
                inwardNormal: SIMD3(0, 1, 0)
            ),
            Strip(
                id: 3,
                phase: 334,
                startTopCornerM: SIMD3(-1.78260, -1.78295, 0.290),
                columnTangent: SIMD3(0, 1, 0),
                inwardNormal: SIMD3(1, 0, 0)
            ),
            Strip(
                id: 4,
                phase: 461,
                startTopCornerM: SIMD3(-1.78295, 1.78260, 0.290),
                columnTangent: SIMD3(1, 0, 0),
                inwardNormal: SIMD3(0, -1, 0)
            ),
        ]
    )
}
