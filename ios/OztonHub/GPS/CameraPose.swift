import Foundation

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

    /// Serializes the solved basis and expresses the upright intrinsics as frame fractions
    /// for an already-uploaded JPEG from the same capture. An invalid projection is withheld.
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

        return makeOptics(intrinsics, frameSequence: frameSequence)
    }

    private func makeOptics(
        _ intrinsics: CameraIntrinsics,
        frameSequence: UInt64? = nil
    ) -> PoseProjection? {
        // Resizing the whole image scales each intrinsic and its corresponding image
        // dimension equally, so the upright frame fractions stay the same.
        let projection = PoseProjection(
            frameSequence: frameSequence,
            heightM: zM,
            forward: [forwardVector.x, forwardVector.y, forwardVector.z],
            up: [upVector.x, upVector.y, upVector.z],
            fx: intrinsics.fx / Double(intrinsics.width),
            fy: intrinsics.fy / Double(intrinsics.height),
            cx: intrinsics.cx / Double(intrinsics.width),
            cy: intrinsics.cy / Double(intrinsics.height),
            fieldMap: fieldMap,
            imageAspectRatio: frameSequence == nil
                ? Double(intrinsics.width) / Double(intrinsics.height) : nil
        )
        return projection.isValid ? projection : nil
    }

    func asPoseObservation(
        sequence: UInt64,
        projection: PoseProjection? = nil,
        captureTimeUnixUs: Int64? = nil,
        robotReference: RobotReference? = nil
    ) -> PoseObservation {
        PoseObservation(
            sequence: sequence,
            xM: xM,
            yM: yM,
            headingRad: headingRad,
            projection: projection,
            viewpoint: projection == nil && fieldMap != nil
                ? intrinsics.flatMap { $0.isValid ? makeOptics($0) : nil } : nil,
            captureTimeUnixUs: captureTimeUnixUs,
            fieldMap: fieldMap,
            robotReference: fieldMap != nil && (projection == nil || projection?.fieldMap == fieldMap)
                ? robotReference : nil
        )
    }
}
