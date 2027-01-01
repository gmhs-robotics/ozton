import CoreGraphics
import Foundation
import ImageIO
import simd

/// Source provenance for pinhole camera intrinsics.
enum IntrinsicsSource: String, Equatable, Sendable {
    case captureDevice = "Live Camera"
    case exif = "EXIF Metadata"
    case manual = "Manual"
    case synthetic = "Synthetic"
}

/// Pinhole camera intrinsic matrix `K` matching upright image pixel coordinates.
struct CameraIntrinsics: Equatable, Sendable {
    let fx: Double
    let fy: Double
    let cx: Double
    let cy: Double
    let width: Int
    let height: Int
    let source: IntrinsicsSource

    var isValid: Bool {
        fx.isFinite && fy.isFinite && cx.isFinite && cy.isFinite
            && fx > 10 && fy > 10 && width > 0 && height > 0
            && cx >= 0 && cx <= Double(width)
            && cy >= 0 && cy <= Double(height)
    }

    func scaled(toWidth newWidth: Int, height newHeight: Int) -> CameraIntrinsics {
        guard width > 0, height > 0 else { return self }
        let sx = Double(newWidth) / Double(width)
        let sy = Double(newHeight) / Double(height)
        return CameraIntrinsics(
            fx: fx * sx,
            fy: fy * sy,
            cx: cx * sx,
            cy: cy * sy,
            width: newWidth,
            height: newHeight,
            source: source
        )
    }

    /// Transforms intrinsics after rotating a buffer 90° clockwise (`u' = H - 1 - v`, `v' = u`).
    func rotatedClockwise90() -> CameraIntrinsics {
        CameraIntrinsics(
            fx: fy,
            fy: fx,
            cx: Double(height - 1) - cy,
            cy: cx,
            width: height,
            height: width,
            source: source
        )
    }

    /// Transforms intrinsics after rotating a buffer 180° (`u' = W - 1 - u`, `v' = H - 1 - v`).
    func rotated180() -> CameraIntrinsics {
        CameraIntrinsics(
            fx: fx,
            fy: fy,
            cx: Double(width - 1) - cx,
            cy: Double(height - 1) - cy,
            width: width,
            height: height,
            source: source
        )
    }

    /// Transforms intrinsics after rotating a buffer 270° clockwise / 90° CCW (`u' = v`, `v' = W - 1 - u`).
    func rotatedCounterClockwise90() -> CameraIntrinsics {
        CameraIntrinsics(
            fx: fy,
            fy: fx,
            cx: cy,
            cy: Double(width - 1) - cx,
            width: height,
            height: width,
            source: source
        )
    }

    /// Applies the upright orientation transform matching `fieldLuma`.
    func oriented(_ orientation: CGImagePropertyOrientation) -> CameraIntrinsics {
        switch orientation {
        case .right: rotatedClockwise90()
        case .down: rotated180()
        case .left: rotatedCounterClockwise90()
        default: self
        }
    }

    /// Builds `CameraIntrinsics` from a column-major 3×3 `matrix_float3x3` attached to `CMSampleBuffer`.
    static func fromSampleBufferMatrix(
        _ matrix: simd_float3x3,
        width: Int,
        height: Int
    ) -> CameraIntrinsics? {
        // The live solver accepts an affine-free, zero-skew pinhole calibration.
        guard abs(matrix.columns.0.y) <= 1e-4, abs(matrix.columns.1.x) <= 1e-4,
              abs(matrix.columns.0.z) <= 1e-6, abs(matrix.columns.1.z) <= 1e-6,
              abs(matrix.columns.2.z - 1) <= 1e-6 else { return nil }
        let intrinsics = CameraIntrinsics(
            fx: Double(matrix.columns.0.x),
            fy: Double(matrix.columns.1.y),
            cx: Double(matrix.columns.2.x),
            cy: Double(matrix.columns.2.y),
            width: width,
            height: height,
            source: .captureDevice
        )
        return intrinsics.isValid ? intrinsics : nil
    }

    func project(cameraPoint pc: SIMD3<Double>) -> CGPoint? {
        guard pc.z > 1e-6 else { return nil }
        return CGPoint(
            x: fx * (pc.x / pc.z) + cx,
            y: fy * (pc.y / pc.z) + cy
        )
    }
}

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

    private func makeOptics(_ intrinsics: CameraIntrinsics) -> PoseProjection? {
        // Resizing the whole image scales each intrinsic and its corresponding image
        // dimension equally, so the upright frame fractions stay the same.
        let projection = PoseProjection(
            frameSequence: nil,
            heightM: zM,
            forward: [forwardVector.x, forwardVector.y, forwardVector.z],
            up: [upVector.x, upVector.y, upVector.z],
            fx: intrinsics.fx / Double(intrinsics.width),
            fy: intrinsics.fy / Double(intrinsics.height),
            cx: intrinsics.cx / Double(intrinsics.width),
            cy: intrinsics.cy / Double(intrinsics.height),
            fieldMap: fieldMap,
            imageAspectRatio: Double(intrinsics.width) / Double(intrinsics.height)
        )
        return projection.isValid ? projection : nil
    }

    func asPoseObservation(
        sequence: UInt64,
        captureTimeUnixUs: Int64? = nil,
        robotReference: RobotReference? = nil
    ) -> PoseObservation {
        PoseObservation(
            sequence: sequence,
            xM: xM,
            yM: yM,
            headingRad: headingRad,
            viewpoint: fieldMap != nil
                ? intrinsics.flatMap { $0.isValid ? makeOptics($0) : nil } : nil,
            captureTimeUnixUs: captureTimeUnixUs,
            fieldMap: fieldMap,
            robotReference: fieldMap != nil
                ? robotReference : nil
        )
    }
}
