@testable import OztonFieldCompanion
import CoreGraphics
import Foundation
import simd

/// Region-of-interest line segment along a candidate VEX GPS strip middle seam.
struct StripSegmentROI: Equatable, Sendable {
    let start: CGPoint
    let end: CGPoint
    let estimatedHalfHeightPx: Double?

    init(start: CGPoint, end: CGPoint, estimatedHalfHeightPx: Double? = nil) {
        if start.x <= end.x {
            self.start = start
            self.end = end
        } else {
            self.start = end
            self.end = start
        }
        self.estimatedHalfHeightPx = estimatedHalfHeightPx
    }

    var lengthPx: Double {
        hypot(Double(end.x - start.x), Double(end.y - start.y))
    }

    func y(at x: Double) -> Double {
        let dx = Double(end.x - start.x)
        guard abs(dx) > 1e-6 else { return Double(start.y) }
        let t = (x - Double(start.x)) / dx
        return Double(start.y) + t * Double(end.y - start.y)
    }
}

/// A verified 2D-image to 3D-field correspondence on a VEX GPS strip boundary.
struct StripCorrespondence: Equatable, Sendable {
    let imagePoint: CGPoint
    let fieldPoint: SIMD3<Double>
    let stripID: Int
    let columnPosition: Double
    let rowEdge: GpsFieldGeometry.RowEdge
}

/// Decoded and verified observation of a contiguous segment on one registered GPS strip.
struct DecodedStripObservation: Equatable, Sendable {
    let match: GpsFieldGeometry.MatchResult
    let seamStart: CGPoint
    let seamEnd: CGPoint
    let estimatedRowHeightPx: Double
    let meanContrast: Double
    let meanPitchPx: Double
    let correspondences: [StripCorrespondence]
    let topEdgeLine: StripLine
    let midEdgeLine: StripLine
    let bottomEdgeLine: StripLine

    var endColumnExclusive: Int {
        match.startColumn + match.length
    }
}

/// Simple `y = slope * x + intercept` line fitted along a strip edge.
struct StripLine: Equatable, Sendable {
    let slope: Double
    let intercept: Double

    func y(at x: Double) -> Double {
        slope * x + intercept
    }
}

enum StripDecodeOutcome: Equatable, Sendable {
    case decoded(DecodedStripObservation)
    case ambiguous(match: GpsFieldGeometry.MatchResult, roi: StripSegmentROI)
    case rejected(reason: String)
}

/// Decodes a single perspective-foreshortened VEX GPS strip segment using
/// complementary-row luminance difference and local-pitch Manchester run decoding.
enum GpsStripDecoder {
    private struct Run {
        let polarity: Bool
        let startX: Double
        let endX: Double
        let peakContrast: Double
        var width: Double { endX - startX }
    }

    static func decode(
        image: GrayscaleImage,
        roi: StripSegmentROI,
        minimumBits: Int = 14,
        minimumAgreement: Double = 0.88,
        minimumMarginBits: Int = 3
    ) -> StripDecodeOutcome {
        let xStart = max(1, Int(Double(roi.start.x).rounded()))
        let xEnd = min(image.width - 2, Int(Double(roi.end.x).rounded()))
        guard xEnd - xStart >= 24 else {
            return .rejected(reason: "Strip ROI is too narrow (\(xEnd - xStart) px).")
        }

        let (midLine, halfHeight) = refineSeamLine(
            image: image,
            roi: roi,
            xStart: xStart,
            xEnd: xEnd
        )

        let diffs = sampleSignedDifferences(
            image: image,
            line: midLine,
            halfHeight: halfHeight,
            xStart: xStart,
            xEnd: xEnd
        )
        let smoothed = smooth3Tap(diffs)

        let absSorted = smoothed.map { abs($0) }.sorted()
        let p90 = percentile(absSorted, fraction: 0.90)
        guard p90 >= 14.0 else {
            return .rejected(reason: String(format: "Strip contrast too low (%.1f).", p90))
        }
        let threshold = max(10.0, 0.24 * p90)

        let runs = extractRuns(
            smoothed: smoothed,
            xStart: xStart,
            contrastThreshold: threshold
        )
        // Need at least several interior transitions after skipping clipped ends.
        guard runs.count >= minimumBits / 2 + 2 else {
            return .rejected(reason: "Too few complementary transitions along ROI (\(runs.count)).")
        }

        let runSegments = splitAtGapsAndDecode(
            runs: runs,
            minimumBits: minimumBits,
            minimumAgreement: minimumAgreement,
            minimumMarginBits: minimumMarginBits
        )

        var bestDecoded: (
            match: GpsFieldGeometry.MatchResult,
            bits: [Bool],
            boundaries: [(x: Double, colOffset: Int)],
            meanPitch: Double,
            meanContrast: Double
        )?
        var bestAmbiguous: GpsFieldGeometry.MatchResult?
        var lastRejection = "No contiguous Manchester sequence matched a registered strip."

        for candidate in runSegments {
            let outcome = GpsFieldGeometry.matchBits(
                candidate.bits,
                minimumLength: minimumBits,
                minimumAgreement: minimumAgreement,
                minimumMarginBits: minimumMarginBits
            )
            switch outcome {
            case .matched(let match):
                let score = match.matchedBits * 2 + match.marginBits
                let bestScore = bestDecoded.map { $0.match.matchedBits * 2 + $0.match.marginBits } ?? -1
                if score > bestScore {
                    bestDecoded = (
                        match: match,
                        bits: candidate.bits,
                        boundaries: candidate.boundaries,
                        meanPitch: candidate.meanPitch,
                        meanContrast: candidate.meanContrast
                    )
                }
            case .ambiguous(let match):
                if let current = bestAmbiguous {
                    if match.matchedBits > current.matchedBits {
                        bestAmbiguous = match
                    }
                } else {
                    bestAmbiguous = match
                }
            case .rejected(let reason):
                lastRejection = reason
            }
        }

        if let best = bestDecoded, let strip = GpsFieldGeometry.strip(id: best.match.stripID) {
            let boundaryXs = best.boundaries.map(\.x)
            let spanStartX = boundaryXs.min() ?? Double(xStart)
            let spanEndX = boundaryXs.max() ?? Double(xEnd)

            let (topLine, bottomLine, refinedMidLine) = refineEdgeLines(
                image: image,
                midLine: midLine,
                approxHalfHeight: halfHeight,
                meanPitchPx: best.meanPitch,
                strip: strip,
                match: best.match,
                boundaries: best.boundaries
            )

            let correspondences = buildCorrespondences(
                strip: strip,
                match: best.match,
                boundaries: best.boundaries,
                topLine: topLine,
                midLine: refinedMidLine,
                bottomLine: bottomLine
            )

            let refinedRowHeight = abs(
                (bottomLine.y(at: (spanStartX + spanEndX) * 0.5)
                    - topLine.y(at: (spanStartX + spanEndX) * 0.5)) * 0.5
            )

            return .decoded(
                DecodedStripObservation(
                    match: best.match,
                    seamStart: CGPoint(x: spanStartX, y: refinedMidLine.y(at: spanStartX)),
                    seamEnd: CGPoint(x: spanEndX, y: refinedMidLine.y(at: spanEndX)),
                    estimatedRowHeightPx: max(2.0, refinedRowHeight),
                    meanContrast: best.meanContrast,
                    meanPitchPx: best.meanPitch,
                    correspondences: correspondences,
                    topEdgeLine: topLine,
                    midEdgeLine: refinedMidLine,
                    bottomEdgeLine: bottomLine
                )
            )
        }

        if let ambiguous = bestAmbiguous {
            return .ambiguous(match: ambiguous, roi: roi)
        }
        return .rejected(reason: lastRejection)
    }

    // MARK: - Seam Refinement

    private static func refineSeamLine(
        image: GrayscaleImage,
        roi: StripSegmentROI,
        xStart: Int,
        xEnd: Int
    ) -> (StripLine, Int) {
        let candidateHeights: [Int]
        if let est = roi.estimatedHalfHeightPx, est >= 2.5 {
            let h = max(2, min(28, Int(est.rounded())))
            candidateHeights = [max(2, h - 1), h, min(28, h + 1)]
        } else {
            candidateHeights = [3, 4, 5, 6, 8, 10]
        }

        let baseSlope = Double(roi.end.y - roi.start.y) / max(1.0, Double(roi.end.x - roi.start.x))
        let baseIntercept = Double(roi.start.y) - baseSlope * Double(roi.start.x)
        let fallback = StripLine(slope: baseSlope, intercept: baseIntercept)

        let searchRadius = roi.estimatedHalfHeightPx == nil ? 10 : 6
        let step = max(1, (xEnd - xStart) / 90)
        let xs = Array(stride(from: xStart, through: xEnd, by: step))
        guard xs.count >= 6 else { return (fallback, candidateHeights[0]) }

        // Evaluate (dy, halfHeight) globally across the whole segment and score by balanced
        // positive/negative contrast energy so solid outer wall/strip edges score near zero.
        var bestHeight = candidateHeights[0]
        var bestDy = 0
        var bestScore = -1.0

        for h in candidateHeights {
            for dy in -searchRadius...searchRadius {
                var posSum = 0.0
                var negSum = 0.0
                var flips = 0
                var prevSign = 0
                for x in xs {
                    let y = Int((fallback.y(at: Double(x)) + Double(dy)).rounded())
                    guard y - h >= 0, y + h < image.height else { continue }
                    let diff = bandDiff(image: image, x: x, y: y, halfHeight: h)
                    if diff >= 12.0 {
                        posSum += diff
                        if prevSign < 0 { flips += 1 }
                        prevSign = 1
                    } else if diff <= -12.0 {
                        negSum += -diff
                        if prevSign > 0 { flips += 1 }
                        prevSign = -1
                    }
                }
                guard flips >= 4 else { continue }
                let score = min(posSum, negSum)
                if score > bestScore {
                    bestScore = score
                    bestHeight = h
                    bestDy = dy
                }
            }
        }

        // Refine slight slope error using small balanced search around the winning seam offset.
        var refinedLine = StripLine(slope: baseSlope, intercept: baseIntercept + Double(bestDy))
        let xMid = 0.5 * Double(xStart + xEnd)
        let halfSpan = max(1.0, 0.5 * Double(xEnd - xStart))
        let yMidInitial = refinedLine.y(at: xMid)
        var bestRefinedScore = bestScore

        for dTiltPx in [-4.0, -2.0, -1.0, 0.0, 1.0, 2.0, 4.0] {
            let trialSlope = baseSlope + (dTiltPx / halfSpan)
            let trialIntercept = yMidInitial - trialSlope * xMid
            var posSum = 0.0
            var negSum = 0.0
            var flips = 0
            var prevSign = 0
            for x in xs {
                let y = Int((trialSlope * Double(x) + trialIntercept).rounded())
                guard y - bestHeight >= 0, y + bestHeight < image.height else { continue }
                let diff = bandDiff(image: image, x: x, y: y, halfHeight: bestHeight)
                if diff >= 12.0 {
                    posSum += diff
                    if prevSign < 0 { flips += 1 }
                    prevSign = 1
                } else if diff <= -12.0 {
                    negSum += -diff
                    if prevSign > 0 { flips += 1 }
                    prevSign = -1
                }
            }
            guard flips >= 4 else { continue }
            let score = min(posSum, negSum)
            if score > bestRefinedScore {
                bestRefinedScore = score
                refinedLine = StripLine(slope: trialSlope, intercept: trialIntercept)
            }
        }

        return (refinedLine, bestHeight)
    }

    private static func bandDiff(image: GrayscaleImage, x: Int, y: Int, halfHeight: Int) -> Double {
        let topSum = (1...halfHeight).reduce(0.0) { $0 + image.value(x: x, y: y - $1) }
        let botSum = (1...halfHeight).reduce(0.0) { $0 + image.value(x: x, y: y + $1) }
        return (botSum - topSum) / Double(halfHeight)
    }

    private static func sampleSignedDifferences(
        image: GrayscaleImage,
        line: StripLine,
        halfHeight: Int,
        xStart: Int,
        xEnd: Int
    ) -> [Double] {
        var result = [Double]()
        result.reserveCapacity(xEnd - xStart + 1)
        let innerOffset = max(0.75, Double(halfHeight) * 0.25)
        let outerOffset = max(2.0, Double(halfHeight) * 0.85)
        let sampleCount = max(2, min(5, halfHeight))

        for x in xStart...xEnd {
            let cy = line.y(at: Double(x))
            var topSum = 0.0
            var botSum = 0.0
            for s in 0..<sampleCount {
                let frac = sampleCount > 1 ? Double(s) / Double(sampleCount - 1) : 0.5
                let off = innerOffset + frac * (outerOffset - innerOffset)
                topSum += image.sample(x: Double(x), y: cy - off)
                botSum += image.sample(x: Double(x), y: cy + off)
            }
            result.append((botSum - topSum) / Double(sampleCount))
        }
        return result
    }

    private static func smooth3Tap(_ values: [Double]) -> [Double] {
        guard values.count >= 3 else { return values }
        var out = values
        for i in 1..<(values.count - 1) {
            out[i] = 0.25 * values[i - 1] + 0.5 * values[i] + 0.25 * values[i + 1]
        }
        return out
    }

    // MARK: - Run Extraction & Local-Pitch Manchester Decoding

    private static func extractRuns(
        smoothed: [Double],
        xStart: Int,
        contrastThreshold: Double
    ) -> [Run] {
        guard smoothed.count >= 4 else { return [] }

        // Find sub-pixel zero crossings.
        var crossings = [Double]()
        for i in 0..<(smoothed.count - 1) {
            let a = smoothed[i]
            let b = smoothed[i + 1]
            if (a <= 0 && b > 0) || (a >= 0 && b < 0) {
                let denom = b - a
                let frac = abs(denom) > 1e-9 ? -a / denom : 0.5
                crossings.append(Double(xStart + i) + max(0.0, min(1.0, frac)))
            }
        }

        guard crossings.count >= 2 else { return [] }

        var runs = [Run]()
        for i in 0..<(crossings.count - 1) {
            let sx = crossings[i]
            let ex = crossings[i + 1]
            guard ex - sx >= 1.5 else { continue }
            let i0 = max(0, Int(sx.rounded(.up)) - xStart)
            let i1 = min(smoothed.count - 1, Int(ex.rounded(.down)) - xStart)
            var sumSigned = 0.0
            var peak = 0.0
            var count = 0
            if i0 <= i1 {
                for j in i0...i1 {
                    sumSigned += smoothed[j]
                    peak = max(peak, abs(smoothed[j]))
                    count += 1
                }
            }
            guard count > 0, peak >= contrastThreshold else { continue }
            runs.append(Run(polarity: sumSigned >= 0, startX: sx, endX: ex, peakContrast: peak))
        }
        return runs
    }

    private struct DecodedRunSequence {
        let bits: [Bool]
        let boundaries: [(x: Double, colOffset: Int)]
        let meanPitch: Double
        let meanContrast: Double
    }

    private static func splitAtGapsAndDecode(
        runs: [Run],
        minimumBits: Int,
        minimumAgreement: Double,
        minimumMarginBits: Int
    ) -> [DecodedRunSequence] {
        // Split into contiguous groups separated by horizontal gaps.
        var groups = [[Run]]()
        var current = [runs[0]]
        for i in 1..<runs.count {
            let prev = runs[i - 1]
            let next = runs[i]
            let gap = next.startX - prev.endX
            if gap > max(6.0, prev.width * 1.6) {
                groups.append(current)
                current = [next]
            } else {
                current.append(next)
            }
        }
        groups.append(current)

        var results = [DecodedRunSequence]()
        for group in groups {
            // Trim first and last partial runs unless decoding with them matches strictly better.
            let slices: [ArraySlice<Run>] = group.count > 4
                ? [group[1..<(group.count - 1)], group[...]]
                : [group[...]]
            for slice in slices {
                let runArray = Array(slice)
                guard runArray.count >= 6 else { continue }
                results.append(contentsOf: decodeContiguousRuns(runArray))
            }
        }
        return results
    }

    private static func decodeContiguousRuns(_ runs: [Run]) -> [DecodedRunSequence] {
        guard runs.count >= 6 else { return [] }

        // Estimate local single-column pitch per run using a sliding window.
        // In Manchester coding, ~2/3 of runs have length 1 and ~1/3 have length 2,
        // so the 25th percentile of local run widths robustly seeds a single column width.
        let halfWindow = 8
        var localPitches = [Double](repeating: 0, count: runs.count)
        for i in 0..<runs.count {
            let lo = max(0, i - halfWindow)
            let hi = min(runs.count - 1, i + halfWindow)
            let widths = runs[lo...hi].map(\.width).sorted()
            var pitch = max(2.0, percentile(widths, fraction: 0.25))

            // One refinement pass averaging (width / estimatedRunLen) across the window.
            var refined = [Double]()
            for w in widths {
                let ratio = w / pitch
                if ratio >= 0.60 && ratio < 1.48 {
                    refined.append(w)
                } else if ratio >= 1.48 && ratio <= 2.55 {
                    refined.append(w * 0.5)
                }
            }
            if !refined.isEmpty {
                refined.sort()
                pitch = percentile(refined, fraction: 0.50)
            }
            localPitches[i] = max(2.0, pitch)
        }

        // Split into clean sub-sequences at any anomalous run width so a single glare spot
        // or clipped edge does not discard valid surrounding strip segments.
        var sequences = [DecodedRunSequence]()
        var bits = [Bool]()
        var boundaries = [(x: Double, colOffset: Int)]()
        var col = 0
        var pitchSum = 0.0
        var contrastSum = 0.0
        var runCount = 0

        func flushCurrent() {
            if !bits.isEmpty && runCount >= 6 {
                sequences.append(
                    DecodedRunSequence(
                        bits: bits,
                        boundaries: boundaries,
                        meanPitch: pitchSum / Double(runCount),
                        meanContrast: contrastSum / Double(runCount)
                    )
                )
            }
            bits.removeAll(keepingCapacity: true)
            boundaries.removeAll(keepingCapacity: true)
            col = 0
            pitchSum = 0.0
            contrastSum = 0.0
            runCount = 0
        }

        for (i, run) in runs.enumerated() {
            let ratio = run.width / localPitches[i]
            if ratio < 0.50 || ratio > 2.75 {
                flushCurrent()
                continue
            }
            if boundaries.isEmpty {
                boundaries.append((x: run.startX, colOffset: 0))
            }
            let count = ratio < 1.48 ? 1 : 2
            for _ in 0..<count {
                bits.append(run.polarity)
            }
            col += count
            boundaries.append((x: run.endX, colOffset: col))
            pitchSum += run.width / Double(count)
            contrastSum += run.peakContrast
            runCount += 1
        }
        flushCurrent()

        return sequences
    }

    // MARK: - Edge Refinement & Correspondences

    private static func refineEdgeLines(
        image: GrayscaleImage,
        midLine: StripLine,
        approxHalfHeight: Int,
        meanPitchPx: Double,
        strip: GpsFieldGeometry.StripDefinition,
        match: GpsFieldGeometry.MatchResult,
        boundaries: [(x: Double, colOffset: Int)]
    ) -> (top: StripLine, bottom: StripLine, mid: StripLine) {
        let aspectRatio = GpsFieldGeometry.rowHeightM / GpsFieldGeometry.columnWidthM
        let expectedHalfHeight = max(Double(approxHalfHeight), meanPitchPx * aspectRatio)
        let defaultTop = StripLine(
            slope: midLine.slope,
            intercept: midLine.intercept - expectedHalfHeight
        )
        let defaultBot = StripLine(
            slope: midLine.slope,
            intercept: midLine.intercept + expectedHalfHeight
        )

        guard boundaries.count >= 2 else {
            return (defaultTop, defaultBot, midLine)
        }

        var topPoints = [(x: Double, y: Double, weight: Double)]()
        var botPoints = [(x: Double, y: Double, weight: Double)]()
        let maxSearch = max(6, min(64, Int((expectedHalfHeight * 1.9).rounded(.up))))

        for i in 0..<(boundaries.count - 1) {
            let x0 = boundaries[i].x
            let x1 = boundaries[i + 1].x
            let midX = 0.5 * (x0 + x1)
            let colIdx = match.startColumn + boundaries[i].colOffset
            guard colIdx >= 0, colIdx < GpsFieldGeometry.columnsPerStrip else { continue }
            let darkTop = strip.isDarkTop(column: colIdx)
            let cy = midLine.y(at: midX)

            if darkTop {
                // Top row is dark -> strongest rising gradient moving upward from seam.
                if let edgeY = findOuterEdge(image: image, x: midX, startY: cy, direction: -1, maxDist: maxSearch) {
                    topPoints.append((midX, edgeY, 1.0))
                }
            } else {
                // Bottom row is dark -> strongest rising gradient moving downward from seam.
                if let edgeY = findOuterEdge(image: image, x: midX, startY: cy, direction: 1, maxDist: maxSearch) {
                    botPoints.append((midX, edgeY, 1.0))
                }
            }
        }

        let topLine = (topPoints.count >= 4 ? weightedLineFit(topPoints) : nil) ?? defaultTop
        let botLine = (botPoints.count >= 4 ? weightedLineFit(botPoints) : nil) ?? defaultBot
        let refinedMid = StripLine(
            slope: 0.5 * (topLine.slope + botLine.slope),
            intercept: 0.5 * (topLine.intercept + botLine.intercept)
        )
        return (topLine, botLine, refinedMid)
    }

    private static func findOuterEdge(
        image: GrayscaleImage,
        x: Double,
        startY: Double,
        direction: Double,
        maxDist: Int
    ) -> Double? {
        var bestDist = 0
        var bestGrad = 0.0
        // Skip first 2 pixels near the middle seam to avoid picking up the seam transition itself.
        guard maxDist >= 4 else { return nil }
        for d in 2..<maxDist {
            let yInner = startY + direction * Double(d - 1)
            let yOuter = startY + direction * Double(d + 1)
            guard yInner >= 0, yInner < Double(image.height - 1),
                  yOuter >= 0, yOuter < Double(image.height - 1)
            else {
                break
            }
            // Expect transition from dark inside the strip to brighter wall/background outside.
            let grad = image.sample(x: x, y: yOuter) - image.sample(x: x, y: yInner)
            if grad > bestGrad {
                bestGrad = grad
                bestDist = d
            }
        }
        guard bestGrad >= 18.0, bestDist >= 2 else { return nil }
        var refinedDist = Double(bestDist)
        if bestDist > 2 && bestDist + 1 < maxDist {
            let gPrev = gradAt(image: image, x: x, startY: startY, direction: direction, d: bestDist - 1)
            let gNext = gradAt(image: image, x: x, startY: startY, direction: direction, d: bestDist + 1)
            let denom = gPrev - 2.0 * bestGrad + gNext
            if abs(denom) > 1e-6 {
                let shift = max(-0.5, min(0.5, 0.5 * (gPrev - gNext) / denom))
                refinedDist += shift
            }
        }
        return startY + direction * refinedDist
    }

    private static func gradAt(
        image: GrayscaleImage,
        x: Double,
        startY: Double,
        direction: Double,
        d: Int
    ) -> Double {
        let yInner = startY + direction * Double(d - 1)
        let yOuter = startY + direction * Double(d + 1)
        guard yInner >= 0, yInner < Double(image.height - 1),
              yOuter >= 0, yOuter < Double(image.height - 1)
        else {
            return 0
        }
        return image.sample(x: x, y: yOuter) - image.sample(x: x, y: yInner)
    }

    private static func buildCorrespondences(
        strip: GpsFieldGeometry.StripDefinition,
        match: GpsFieldGeometry.MatchResult,
        boundaries: [(x: Double, colOffset: Int)],
        topLine: StripLine,
        midLine: StripLine,
        bottomLine: StripLine
    ) -> [StripCorrespondence] {
        var points = [StripCorrespondence]()
        points.reserveCapacity(boundaries.count * 3)
        for boundary in boundaries {
            let colPos = Double(match.startColumn + boundary.colOffset)
            let x = boundary.x
            for edge in GpsFieldGeometry.RowEdge.allCases {
                let y: Double
                switch edge {
                case .top: y = topLine.y(at: x)
                case .mid: y = midLine.y(at: x)
                case .bottom: y = bottomLine.y(at: x)
                }
                points.append(
                    StripCorrespondence(
                        imagePoint: CGPoint(x: x, y: y),
                        fieldPoint: strip.fieldPoint(columnPosition: colPos, zM: edge.zM),
                        stripID: strip.id,
                        columnPosition: colPos,
                        rowEdge: edge
                    )
                )
            }
        }
        return points
    }

    // MARK: - Math Helpers

    private static func weightedLineFit(_ points: [(x: Double, y: Double, weight: Double)]) -> StripLine? {
        var sw = 0.0, sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0
        for p in points {
            let w = p.weight
            sw += w
            sx += w * p.x
            sy += w * p.y
            sxx += w * p.x * p.x
            sxy += w * p.x * p.y
        }
        let denom = sw * sxx - sx * sx
        guard abs(denom) > 1e-6 else { return nil }
        let slope = (sw * sxy - sx * sy) / denom
        let intercept = (sy - slope * sx) / sw
        return StripLine(slope: slope, intercept: intercept)
    }

    private static func percentile(_ sorted: [Double], fraction: Double) -> Double {
        guard !sorted.isEmpty else { return 0 }
        let idx = max(0, min(sorted.count - 1, Int((Double(sorted.count - 1) * fraction).rounded())))
        return sorted[idx]
    }
}
