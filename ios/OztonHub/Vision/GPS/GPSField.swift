import Foundation
import simd

/// GPS strip geometry and decoding. The portable map is generated in FieldMap.generated.swift.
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
}
