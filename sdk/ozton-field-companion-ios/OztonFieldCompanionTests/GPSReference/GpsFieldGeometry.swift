@testable import OztonFieldCompanion
import Foundation
import simd

/// Exact VEX GPS field strip geometry and Manchester LFSR pattern from
/// `sdk/ozton-hub/src/models/markers.rs`, expressed in Ozton field coordinates
/// (`+x` right, `+y` forward, `+z` up, meters, radians).
enum GpsFieldGeometry {
    static let innerWallM: Double = 1.78295
    static let inkOffsetM: Double = 0.00035
    static let wallPlaneM: Double = innerWallM - inkOffsetM
    static let columnsPerStrip: Int = 127
    static let stripTopZM: Double = 0.290
    static let rowHeightM: Double = 0.029
    static let stripMidZM: Double = stripTopZM - rowHeightM
    static let stripBottomZM: Double = stripTopZM - 2.0 * rowHeightM
    static let columnWidthM: Double = (2.0 * innerWallM) / Double(columnsPerStrip)
    static let codeLength: Int = 510

    /// Full 510-column top-row code (`true` = dark top / light bottom, `false` = light top / dark bottom).
    static let code: [Bool] = generateCode()

    /// Vertical edge row index on a strip.
    enum RowEdge: Int, CaseIterable, Sendable {
        case top = 0
        case mid = 1
        case bottom = 2

        var zM: Double {
            switch self {
            case .top: GpsFieldGeometry.stripTopZM
            case .mid: GpsFieldGeometry.stripMidZM
            case .bottom: GpsFieldGeometry.stripBottomZM
            }
        }
    }

    /// Physical definition of one of the four perimeter strips in Ozton field coordinates.
    struct StripDefinition: Identifiable, Sendable {
        /// VEX strip number (1...4).
        let id: Int
        /// Starting index into the 510-column Manchester code.
        let phase: Int
        /// Inward-pointing unit normal in Ozton (x_m, y_m, z_m).
        let inwardNormal: SIMD3<Double>
        /// Unit tangent pointing along increasing column index (left-to-right when viewed from inside the field).
        let columnTangent: SIMD3<Double>
        /// Field coordinate of the top-left corner of column 0.
        let startTopCorner: SIMD3<Double>

        /// Returns the 3D Ozton field coordinate at fractional column coordinate `columnPosition`
        /// (0 = left edge of column 0, 127 = right edge of column 126) and height `zM`.
        func fieldPoint(columnPosition: Double, zM: Double = GpsFieldGeometry.stripMidZM) -> SIMD3<Double> {
            let base = startTopCorner + columnTangent * (columnPosition * GpsFieldGeometry.columnWidthM)
            return SIMD3<Double>(base.x, base.y, zM)
        }

        /// Returns the expected top-row polarity (`true` = dark top / light bottom) for column `column`.
        func isDarkTop(column: Int) -> Bool {
            let idx = (phase + column) % GpsFieldGeometry.codeLength
            return GpsFieldGeometry.code[idx]
        }

        /// Returns the exact 127-column bit sequence on this strip.
        var bits: [Bool] {
            (0..<GpsFieldGeometry.columnsPerStrip).map { isDarkTop(column: $0) }
        }
    }

    /// The four registered strips matching `markers.rs` converted from macroquad `(X, Y, Z)`
    /// to Ozton `(right = X, forward = -Z, up = Y)`.
    static let strips: [StripDefinition] = {
        let w = innerWallM
        let p = wallPlaneM
        let top = stripTopZM
        return [
            // Strip #1: macroquad inward (-1, 0, 0), phase 80 -> Ozton +X wall, facing -X.
            StripDefinition(
                id: 1,
                phase: 80,
                inwardNormal: SIMD3(-1, 0, 0),
                columnTangent: SIMD3(0, -1, 0),
                startTopCorner: SIMD3(p, w, top)
            ),
            // Strip #2: macroquad inward (0, 0, -1), phase 207 -> Ozton -Y wall, facing +Y.
            StripDefinition(
                id: 2,
                phase: 207,
                inwardNormal: SIMD3(0, 1, 0),
                columnTangent: SIMD3(-1, 0, 0),
                startTopCorner: SIMD3(w, -p, top)
            ),
            // Strip #3: macroquad inward (+1, 0, 0), phase 334 -> Ozton -X wall, facing +X.
            StripDefinition(
                id: 3,
                phase: 334,
                inwardNormal: SIMD3(1, 0, 0),
                columnTangent: SIMD3(0, 1, 0),
                startTopCorner: SIMD3(-p, -w, top)
            ),
            // Strip #4: macroquad inward (0, 0, +1), phase 461 -> Ozton +Y wall, facing -Y.
            StripDefinition(
                id: 4,
                phase: 461,
                inwardNormal: SIMD3(0, -1, 0),
                columnTangent: SIMD3(1, 0, 0),
                startTopCorner: SIMD3(-w, p, top)
            ),
        ]
    }()

    static func strip(id: Int) -> StripDefinition? {
        strips.first { $0.id == id }
    }

    /// Generates the 510-column Manchester-encoded 255-bit LFSR sequence from `markers.rs`.
    /// Seed `0x16`, feedback taps 0, 1, 6, 7 (`0xC3`).
    static func generateCode() -> [Bool] {
        var state: UInt8 = 0x16
        var columns = [Bool]()
        columns.reserveCapacity(codeLength)
        for _ in 0..<(codeLength / 2) {
            let bit = (state & 1) != 0
            columns.append(bit)
            columns.append(!bit)
            let next = UInt8((state & 0xC3).nonzeroBitCount & 1)
            state = (state >> 1) | (next << 7)
        }
        return columns
    }

    /// Result of matching an extracted bit sequence against the four registered strips.
    struct MatchResult: Equatable, Sendable {
        let stripID: Int
        let startColumn: Int
        let length: Int
        let matchedBits: Int
        let secondBestMatchedBits: Int

        var startPhase: Int {
            guard let strip = GpsFieldGeometry.strip(id: stripID) else { return startColumn }
            return (strip.phase + startColumn) % GpsFieldGeometry.codeLength
        }

        var agreementRatio: Double {
            guard length > 0 else { return 0 }
            return Double(matchedBits) / Double(length)
        }

        var marginBits: Int {
            matchedBits - secondBestMatchedBits
        }
    }

    enum MatchOutcome: Equatable, Sendable {
        case matched(MatchResult)
        case ambiguous(best: MatchResult)
        case rejected(reason: String)
    }

    /// Matches a left-to-right bit sequence against the four 127-column registered strips
    /// without wrapping silently across walls. Rejects short, noisy, or ambiguous matches.
    static func matchBits(
        _ observed: [Bool],
        minimumLength: Int = 14,
        minimumAgreement: Double = 0.88,
        minimumMarginBits: Int = 3
    ) -> MatchOutcome {
        let length = observed.count
        guard length >= minimumLength else {
            return .rejected(reason: "Observed strip run too short (\(length) bits; need >= \(minimumLength)).")
        }
        guard length <= columnsPerStrip else {
            return .rejected(reason: "Observed strip run exceeds a single wall (\(length) > \(columnsPerStrip)).")
        }

        var best: (stripID: Int, startColumn: Int, matched: Int)?
        var secondBestMatched = 0

        for strip in strips {
            let maxStart = columnsPerStrip - length
            let expected = strip.bits
            for start in 0...maxStart {
                var hits = 0
                for offset in 0..<length where expected[start + offset] == observed[offset] {
                    hits += 1
                }
                if let currentBest = best {
                    if hits > currentBest.matched {
                        secondBestMatched = currentBest.matched
                        best = (strip.id, start, hits)
                    } else if hits > secondBestMatched {
                        secondBestMatched = hits
                    }
                } else {
                    best = (strip.id, start, hits)
                }
            }
        }

        guard let best else {
            return .rejected(reason: "No registered strip candidate matched.")
        }

        let result = MatchResult(
            stripID: best.stripID,
            startColumn: best.startColumn,
            length: length,
            matchedBits: best.matched,
            secondBestMatchedBits: secondBestMatched
        )

        guard result.agreementRatio >= minimumAgreement else {
            return .rejected(
                reason: String(
                    format: "Best strip match agreement too low (%.0f%% on #%d col %d).",
                    result.agreementRatio * 100,
                    result.stripID,
                    result.startColumn
                )
            )
        }

        guard result.marginBits >= minimumMarginBits else {
            return .ambiguous(best: result)
        }

        return .matched(result)
    }

    /// Computes Ozton field heading (`atan2(-right, forward)`) from a world-space viewing direction.
    /// Returns `nil` if the viewing vector is nearly vertical.
    static func headingRad(fromForwardVector forward: SIMD3<Double>) -> Double? {
        let horizontalNorm = hypot(forward.x, forward.y)
        guard horizontalNorm > 0.05 else {
            return nil
        }
        return atan2(-forward.x, forward.y)
    }
}
