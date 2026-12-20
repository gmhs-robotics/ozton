import Foundation
import simd

/// Solved camera pose and validation diagnostics in Ozton field coordinates.
struct GpsPoseEstimate: Equatable, Sendable {
    /// Camera optical center position in Ozton field coordinates (meters).
    let xM: Double
    let yM: Double
    let zM: Double
    /// Camera viewing heading in radians (`0` forward `+y`, positive turning left `-x`).
    let headingRad: Double
    /// Root-mean-square reprojection error across all correspondences (pixels).
    let reprojectionRMSEPx: Double
    /// Fraction of correspondences within the inlier reprojection threshold.
    let inlierRatio: Double
    /// Number of correspondences used in the solve.
    let pointCount: Int
    /// Distinct registered strip IDs contributing to the solve.
    let stripIDs: [Int]
    /// Intrinsics provenance used to solve this pose.
    let intrinsicsSource: IntrinsicsSource
    /// Unit camera optical viewing direction in Ozton field `(right, forward, up)`.
    let forwardVector: SIMD3<Double>
    /// Unit camera image-up direction in Ozton field `(right, forward, up)`.
    let upVector: SIMD3<Double>
    /// Intrinsics matching the solved upright frame pixel dimensions.
    let intrinsics: CameraIntrinsics?
    let fieldMap: FieldMapIdentity?

    init(
        xM: Double,
        yM: Double,
        zM: Double,
        headingRad: Double,
        reprojectionRMSEPx: Double,
        inlierRatio: Double,
        pointCount: Int,
        stripIDs: [Int],
        intrinsicsSource: IntrinsicsSource,
        forwardVector: SIMD3<Double> = SIMD3(0, 1, 0),
        upVector: SIMD3<Double> = SIMD3(0, 0, 1),
        intrinsics: CameraIntrinsics? = nil,
        fieldMap: FieldMapIdentity? = nil
    ) {
        self.xM = xM
        self.yM = yM
        self.zM = zM
        self.headingRad = headingRad
        self.reprojectionRMSEPx = reprojectionRMSEPx
        self.inlierRatio = inlierRatio
        self.pointCount = pointCount
        self.stripIDs = stripIDs
        self.intrinsicsSource = intrinsicsSource
        self.forwardVector = forwardVector
        self.upVector = upVector
        self.intrinsics = intrinsics
        self.fieldMap = fieldMap
    }

    var headingDeg: Double {
        headingRad * 180.0 / .pi
    }

    var isMultiWall: Bool {
        stripIDs.count >= 2
    }

    /// Builds a normalized `PoseProjection` for an already-uploaded upright JPEG derived
    /// from the exact same capture as this pose. Returns `nil` if intrinsics are missing
    /// or cannot be mapped cleanly to the transmitted JPEG aspect ratio.
    func makeProjection(
        frameSequence: UInt64,
        jpegWidth: Int,
        jpegHeight: Int
    ) -> PoseProjection? {
        guard frameSequence >= 1,
              jpegWidth > 0,
              jpegHeight > 0,
              let intrinsics,
              intrinsics.isValid
        else {
            return nil
        }

        // Verify the solved frame and transmitted upright JPEG share the same aspect ratio
        // (i.e., scaling only, no unmodeled crop or mismatched rotation).
        let srcAspect = Double(intrinsics.width) / Double(intrinsics.height)
        let dstAspect = Double(jpegWidth) / Double(jpegHeight)
        guard abs(srcAspect - dstAspect) / srcAspect <= 0.02 else {
            return nil
        }

        let mapped = intrinsics.scaled(toWidth: jpegWidth, height: jpegHeight)
        let fwdNorm = simd_length(forwardVector)
        let upRawNorm = simd_length(upVector)
        guard fwdNorm > 1e-6, upRawNorm > 1e-6 else { return nil }

        let fwdUnit = forwardVector / fwdNorm
        // Re-orthogonalize image-up against forward for exact numerical perpendicularity.
        let upOrth = upVector - fwdUnit * simd_dot(upVector, fwdUnit)
        let upNorm = simd_length(upOrth)
        guard upNorm > 1e-6 else { return nil }
        let upUnit = upOrth / upNorm

        let projection = PoseProjection(
            frameSequence: frameSequence,
            heightM: zM,
            forward: [fwdUnit.x, fwdUnit.y, fwdUnit.z],
            up: [upUnit.x, upUnit.y, upUnit.z],
            fx: mapped.fx / Double(jpegWidth),
            fy: mapped.fy / Double(jpegHeight),
            cx: mapped.cx / Double(jpegWidth),
            cy: mapped.cy / Double(jpegHeight),
            fieldMap: fieldMap
        )
        return projection.isValid ? projection : nil
    }

    func asPoseObservation(sequence: UInt64, projection: PoseProjection? = nil) -> PoseObservation {
        PoseObservation(
            sequence: sequence,
            xM: xM,
            yM: yM,
            headingRad: headingRad,
            projection: projection
        )
    }
}
