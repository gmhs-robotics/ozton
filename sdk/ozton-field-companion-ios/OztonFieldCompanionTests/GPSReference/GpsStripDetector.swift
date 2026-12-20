@testable import OztonFieldCompanion
import CoreGraphics
import Foundation

/// Full-scene detector for VEX GPS strips.
///
/// Exploits the unique physical signature of GPS strips: a straight horizontal/tilted seam
/// separating two complementary high-contrast black-and-white rows whose signed vertical
/// difference (`bottomGray - topGray`) alternates rapidly along the seam.
/// No photo-specific coordinates or constants are used.
enum GpsStripDetector {
    private struct SeamCandidate {
        let x: Double
        let y: Double
        let halfHeight: Int
        let score: Double
    }

    /// Scans the entire upright image for registered VEX GPS strips and returns
    /// deduplicated, code-verified strip observations.
    static func detect(
        in image: GrayscaleImage,
        minimumBits: Int = 14,
        minimumAgreement: Double = 0.88,
        minimumMarginBits: Int = 3
    ) -> [DecodedStripObservation] {
        guard image.width >= 64, image.height >= 48 else { return [] }

        let prefix = image.verticalPrefixSums()
        let candidates = findSeamCandidates(image: image, prefix: prefix)
        guard candidates.count >= 4 else { return [] }

        let rois = clusterCandidatesIntoROIs(
            candidates,
            imageWidth: image.width,
            imageHeight: image.height
        )
        var verified = [DecodedStripObservation]()

        for roi in rois {
            if case .decoded(let observation) = GpsStripDecoder.decode(
                image: image,
                roi: roi,
                minimumBits: minimumBits,
                minimumAgreement: minimumAgreement,
                minimumMarginBits: minimumMarginBits
            ) {
                verified.append(observation)
            }
        }

        return deduplicate(verified)
    }

    // MARK: - Candidate Seam Extraction

    private static func findSeamCandidates(
        image: GrayscaleImage,
        prefix: [Int32]
    ) -> [SeamCandidate] {
        let w = image.width
        let h = image.height
        // Keep horizontal stride <= 4 px so perspective-foreshortened ~5-6 px columns do not alias.
        let xStride = max(2, min(4, w / 320))
        // Multi-scale vertical band half-heights cover distant and close strips.
        let halfHeights = [3, 5, 8, 12].filter { $0 * 2 + 2 < h }
        let localWindowPx = max(28, min(64, w / 32))
        let contrastFloor = 20.0

        var candidates = [SeamCandidate]()
        candidates.reserveCapacity(2048)

        for hh in halfHeights {
            let yMin = hh + 1
            let yMax = h - hh - 2
            guard yMin < yMax else { continue }

            let yStride = max(1, hh / 2)
            for y in stride(from: yMin, through: yMax, by: yStride) {
                var rowDiffs = [Double]()
                var rowXs = [Int]()
                rowDiffs.reserveCapacity(w / xStride)
                rowXs.reserveCapacity(w / xStride)

                for x in stride(from: xStride, to: w - xStride, by: xStride) {
                    let topSum = prefix[y * w + x] - prefix[(y - hh) * w + x]
                    let botSum = prefix[(y + hh + 1) * w + x] - prefix[(y + 1) * w + x]
                    let diff = Double(botSum - topSum) / Double(hh)
                    rowDiffs.append(diff)
                    rowXs.append(x)
                }

                // Require strong alternating polarity within a short horizontal neighborhood.
                let neighborCount = max(3, min(10, localWindowPx / xStride))
                let count = rowDiffs.count
                guard count > neighborCount else { continue }

                var i = 0
                while i < count {
                    let d = rowDiffs[i]
                    if abs(d) < contrastFloor {
                        i += 1
                        continue
                    }

                    let lo = max(0, i - neighborCount)
                    let hi = min(count - 1, i + neighborCount)
                    var flips = 0
                    var posMax = 0.0
                    var negMax = 0.0
                    var prevSign = 0
                    for j in lo...hi {
                        let v = rowDiffs[j]
                        if v >= contrastFloor {
                            posMax = max(posMax, v)
                            if prevSign < 0 { flips += 1 }
                            prevSign = 1
                        } else if v <= -contrastFloor {
                            negMax = max(negMax, -v)
                            if prevSign > 0 { flips += 1 }
                            prevSign = -1
                        }
                    }

                    if flips >= 2 && posMax >= contrastFloor && negMax >= contrastFloor {
                        candidates.append(
                            SeamCandidate(
                                x: Double(rowXs[i]),
                                y: Double(y),
                                halfHeight: hh,
                                score: min(posMax, negMax) * Double(min(flips, 6))
                            )
                        )
                    }
                    i += 1
                }
            }
        }

        // Keep only the strongest candidate per coarse (x, y-bucket) cell.
        let cellW = max(4, xStride)
        let cellH = 6
        var bestByCell = [Int64: SeamCandidate]()
        bestByCell.reserveCapacity(candidates.count)
        for c in candidates {
            let cx = Int(c.x) / cellW
            let cy = Int(c.y) / cellH
            let key = (Int64(cx) << 32) | Int64(UInt32(cy))
            if let existing = bestByCell[key] {
                if c.score > existing.score {
                    bestByCell[key] = c
                }
            } else {
                bestByCell[key] = c
            }
        }
        return Array(bestByCell.values)
    }

    // MARK: - Line Clustering (Deterministic Hough Accumulator)

    private static func clusterCandidatesIntoROIs(
        _ candidates: [SeamCandidate],
        imageWidth: Int,
        imageHeight: Int
    ) -> [StripSegmentROI] {
        guard candidates.count >= 6 else { return [] }

        // Angle range covers tilted strips up to ±35° from horizontal.
        let angleSteps = 47 // -34.5° ... +34.5° in 1.5° increments
        var cosTable = [Double]()
        var sinTable = [Double]()
        cosTable.reserveCapacity(angleSteps)
        sinTable.reserveCapacity(angleSteps)
        for i in 0..<angleSteps {
            let deg = -34.5 + Double(i) * 1.5
            let rad = deg * .pi / 180.0
            cosTable.append(cos(rad))
            sinTable.append(sin(rad))
        }

        // Parameterize line by signed perpendicular distance from image center along normal (-sin θ, cos θ).
        let halfW = Double(imageWidth) * 0.5
        let halfH = Double(imageHeight) * 0.5
        let rhoBinSize = 6.0
        let maxRho = hypot(halfW, halfH) + rhoBinSize
        let rhoBins = Int((2.0 * maxRho / rhoBinSize).rounded(.up)) + 1

        var accumulator = [Double](repeating: 0, count: angleSteps * rhoBins)
        for c in candidates {
            let dx = c.x - halfW
            let dy = c.y - halfH
            for a in 0..<angleSteps {
                let rho = -dx * sinTable[a] + dy * cosTable[a]
                let bin = Int(((rho + maxRho) / rhoBinSize).rounded())
                if bin >= 0 && bin < rhoBins {
                    accumulator[a * rhoBins + bin] += c.score
                }
            }
        }

        // Find top suppressed Hough peaks.
        struct Peak {
            let angleIdx: Int
            let rhoBin: Int
            let score: Double
        }

        var peaks = [Peak]()
        var used = [Bool](repeating: false, count: angleSteps * rhoBins)
        let maxPeaks = 16
        let minPeakScore = 400.0
        let inlierThresholdPx = 7.0
        let maxGapPx = max(48.0, Double(imageWidth) * 0.04)
        var rois = [StripSegmentROI]()

        for _ in 0..<maxPeaks {
            var bestIdx = -1
            var bestScore = minPeakScore
            for idx in 0..<accumulator.count {
                if !used[idx] && accumulator[idx] > bestScore {
                    bestScore = accumulator[idx]
                    bestIdx = idx
                }
            }
            guard bestIdx >= 0 else { break }

            let a = bestIdx / rhoBins
            let r = bestIdx % rhoBins
            peaks.append(Peak(angleIdx: a, rhoBin: r, score: bestScore))

            // Suppress neighboring bins.
            for da in -3...3 {
                let na = a + da
                guard na >= 0 && na < angleSteps else { continue }
                for dr in -2...2 {
                    let nr = r + dr
                    guard nr >= 0 && nr < rhoBins else { continue }
                    used[na * rhoBins + nr] = true
                }
            }

            let cosA = cosTable[a]
            let sinA = sinTable[a]
            let rhoVal = Double(r) * rhoBinSize - maxRho

            var inliers = [SeamCandidate]()
            for c in candidates {
                let dist = abs(-(c.x - halfW) * sinA + (c.y - halfH) * cosA - rhoVal)
                if dist <= inlierThresholdPx {
                    inliers.append(c)
                }
            }
            guard inliers.count >= 5 else { continue }

            let sortedPoints = inliers.sorted { $0.x < $1.x }
            let segments = splitByGap(sortedPoints, maxGapPx: maxGapPx)
            for seg in segments where seg.count >= 4 {
                let first = seg[0]
                let last = seg[seg.count - 1]
                guard last.x - first.x >= 50.0 else { continue }

                let n = Double(seg.count)
                let sx = seg.reduce(0.0) { $0 + $1.x }
                let sy = seg.reduce(0.0) { $0 + $1.y }
                let sxx = seg.reduce(0.0) { $0 + $1.x * $1.x }
                let sxy = seg.reduce(0.0) { $0 + $1.x * $1.y }
                let denom = n * sxx - sx * sx
                guard abs(denom) > 1e-6 else { continue }
                let slope = (n * sxy - sx * sy) / denom
                let intercept = (sy - slope * sx) / n
                guard abs(slope) <= 0.75 else { continue }

                let medianHalfHeight = seg.map { Double($0.halfHeight) }.sorted()[seg.count / 2]
                let pad = 16.0
                let startX = max(0.0, first.x - pad)
                let endX = min(Double(imageWidth - 1), last.x + pad)
                rois.append(
                    StripSegmentROI(
                        start: CGPoint(x: startX, y: slope * startX + intercept),
                        end: CGPoint(x: endX, y: slope * endX + intercept),
                        estimatedHalfHeightPx: medianHalfHeight
                    )
                )
            }
        }

        return rois
    }

    private static func splitByGap(
        _ sortedPoints: [SeamCandidate],
        maxGapPx: Double
    ) -> [[SeamCandidate]] {
        var groups = [[SeamCandidate]]()
        var current = [sortedPoints[0]]
        for i in 1..<sortedPoints.count {
            if sortedPoints[i].x - sortedPoints[i - 1].x > maxGapPx {
                groups.append(current)
                current = [sortedPoints[i]]
            } else {
                current.append(sortedPoints[i])
            }
        }
        groups.append(current)
        return groups
    }

    // MARK: - Deduplication

    private static func deduplicate(_ observations: [DecodedStripObservation]) -> [DecodedStripObservation] {
        let sorted = observations.sorted { $0.match.matchedBits > $1.match.matchedBits }
        var kept = [DecodedStripObservation]()
        for obs in sorted {
            let overlaps = kept.contains { existing in
                guard existing.match.stripID == obs.match.stripID else { return false }
                let a0 = existing.match.startColumn
                let a1 = existing.endColumnExclusive
                let b0 = obs.match.startColumn
                let b1 = obs.endColumnExclusive
                let overlap = max(0, min(a1, b1) - max(a0, b0))
                let shorter = max(1, min(a1 - a0, b1 - b0))
                return Double(overlap) / Double(shorter) >= 0.25
            }
            if !overlaps {
                kept.append(obs)
            }
        }
        return kept.sorted {
            if $0.match.stripID != $1.match.stripID { return $0.match.stripID < $1.match.stripID }
            return $0.match.startColumn < $1.match.startColumn
        }
    }
}
