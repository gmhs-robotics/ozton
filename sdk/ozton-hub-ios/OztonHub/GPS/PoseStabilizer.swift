import Foundation
import simd

/// Confidence-weighted temporal stabilizer for live handheld camera pose and heading.
///
/// - Reduces stationary frame-to-frame heading and position jitter when the phone is still.
/// - Snaps quickly on real motion, reacquisition, or higher-confidence wall support so drift
///   is never hidden.
/// - Resets immediately on stale gaps, loss of fix, or ambiguous/conflicting frames, and
///   never fabricates or carries forward a pose when the current frame has no valid fix.
struct PoseStabilizer: Sendable {
    static let staleResetInterval: TimeInterval = 0.45

    private var lastPose: GpsPoseEstimate?
    private var lastUpdatedAt: Date?

    mutating func reset() {
        lastPose = nil
        lastUpdatedAt = nil
    }

    mutating func update(
        analysis: FieldAnalysis,
        at timestamp: Date
    ) -> FieldAnalysis {
        guard let raw = analysis.pose, analysis.status == .localized else {
            if analysis.status == .ambiguous || analysis.status == .noCalibration {
                reset()
            } else if let last = lastUpdatedAt, timestamp.timeIntervalSince(last) > Self.staleResetInterval {
                reset()
            }
            return analysis
        }

        defer { lastUpdatedAt = timestamp }

        guard let prev = lastPose,
              let prevTime = lastUpdatedAt,
              timestamp.timeIntervalSince(prevTime) <= Self.staleResetInterval
        else {
            lastPose = raw
            return analysis
        }

        let posDelta = simd_distance(
            SIMD3(raw.xM, raw.yM, raw.zM),
            SIMD3(prev.xM, prev.yM, prev.zM)
        )
        let headingDelta = abs(Self.wrapAngle(raw.headingRad - prev.headingRad))

        // Snap rapidly on genuine motion or when multi-wall support strengthens the fix.
        let upgradedWalls = raw.stripIDs.count > prev.stripIDs.count
        let alpha: Double
        if upgradedWalls || posDelta > 0.30 || headingDelta > 0.30 {
            alpha = 0.85
        } else {
            let baseLow = raw.stripIDs.count >= 2 ? 0.30 : 0.20
            let rmseScale = min(1.0, max(0.35, 1.0 - (raw.reprojectionRMSEPx / 3.0)))
            let low = baseLow * rmseScale
            let motionT = min(1.0, max(posDelta / 0.30, headingDelta / 0.30))
            alpha = low + (0.85 - low) * motionT
        }

        let x = prev.xM + alpha * (raw.xM - prev.xM)
        let y = prev.yM + alpha * (raw.yM - prev.yM)
        let z = prev.zM + alpha * (raw.zM - prev.zM)

        let rawFwd = simd_normalize(raw.forwardVector)
        let prevFwd = simd_normalize(prev.forwardVector)
        let blendedFwd = prevFwd * (1.0 - alpha) + rawFwd * alpha
        let fwd = simd_length_squared(blendedFwd) > 1e-8 ? simd_normalize(blendedFwd) : rawFwd

        let rawUp = simd_normalize(raw.upVector)
        let prevUp = simd_normalize(prev.upVector)
        let blendedUp = prevUp * (1.0 - alpha) + rawUp * alpha
        var up = simd_length_squared(blendedUp) > 1e-8 ? simd_normalize(blendedUp) : rawUp
        up = up - simd_dot(up, fwd) * fwd
        up = simd_length_squared(up) > 1e-8 ? simd_normalize(up) : rawUp

        // Derive heading directly from the stabilized orthonormal basis so displayed heading
        // and the 3D projected field overlay are always 100% consistent (including across ±π).
        let heading = atan2(-fwd.x, fwd.y)

        let stabilized = GpsPoseEstimate(
            xM: x,
            yM: y,
            zM: z,
            headingRad: heading,
            reprojectionRMSEPx: raw.reprojectionRMSEPx,
            inlierRatio: raw.inlierRatio,
            pointCount: raw.pointCount,
            stripIDs: raw.stripIDs,
            intrinsicsSource: raw.intrinsicsSource,
            forwardVector: fwd,
            upVector: up,
            intrinsics: raw.intrinsics,
            fieldMap: raw.fieldMap
        )
        lastPose = stabilized
        return FieldAnalysis(outlines: analysis.outlines, pose: stabilized, status: analysis.status)
    }

    static func wrapAngle(_ angle: Double) -> Double {
        var wrapped = angle.truncatingRemainder(dividingBy: 2.0 * .pi)
        if wrapped > .pi { wrapped -= 2.0 * .pi }
        if wrapped < -.pi { wrapped += 2.0 * .pi }
        return wrapped
    }
}
