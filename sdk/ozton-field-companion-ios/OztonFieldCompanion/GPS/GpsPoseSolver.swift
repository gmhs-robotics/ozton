import CoreGraphics
import Foundation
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

    /// Builds `CameraIntrinsics` from a column-major 3×3 `matrix_float3x3` attached to `CMSampleBuffer`.
    static func fromSampleBufferMatrix(
        _ matrix: simd_float3x3,
        width: Int,
        height: Int
    ) -> CameraIntrinsics? {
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
        intrinsics: CameraIntrinsics? = nil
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
            cy: mapped.cy / Double(jpegHeight)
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

enum GpsPoseSolveOutcome: Equatable, Sendable {
    case solved(GpsPoseEstimate)
    case rejected(reason: String)
}

/// Calibrated 6-DoF PnP solver for VEX GPS strip correspondences.
///
/// Uses normalized multi-wall 3D DLT (when >= 2 strips are visible) or planar
/// homography decomposition (single strip), followed by Huber-weighted
/// Levenberg-Marquardt nonlinear refinement minimizing reprojection error.
enum GpsPoseSolver {
    struct Extrinsics: Equatable, Sendable {
        var rvec: SIMD3<Double>
        var tvec: SIMD3<Double>

        var rotation: simd_double3x3 {
            rodriguesMatrix(rvec)
        }

        func transform(_ worldPoint: SIMD3<Double>) -> SIMD3<Double> {
            rotation * worldPoint + tvec
        }
    }

    static func solve(
        correspondences: [StripCorrespondence],
        intrinsics: CameraIntrinsics,
        maxReprojectionRMSEPx: Double? = nil,
        minimumInlierRatio: Double = 0.85,
        maxDistanceFromCenterM: Double = 8.0
    ) -> GpsPoseSolveOutcome {
        guard intrinsics.isValid else {
            return .rejected(reason: "Camera intrinsics are invalid or missing.")
        }
        guard correspondences.count >= 8 else {
            return .rejected(reason: "Too few strip correspondences (\(correspondences.count); need >= 8).")
        }

        let distinctStrips = Set(correspondences.map(\.stripID)).sorted()
        let distinctEdges = Set(correspondences.map(\.rowEdge))
        guard distinctEdges.count >= 2 else {
            return .rejected(reason: "Strip observations must include top and bottom edges.")
        }

        let initial: Extrinsics?
        if distinctStrips.count >= 2 {
            initial = initializeFromDLT(correspondences: correspondences, intrinsics: intrinsics)
                ?? initializeFromSingleWallHomography(
                    correspondences: correspondences,
                    stripID: distinctStrips[0],
                    intrinsics: intrinsics
                )
        } else {
            initial = initializeFromSingleWallHomography(
                correspondences: correspondences,
                stripID: distinctStrips[0],
                intrinsics: intrinsics
            )
        }

        guard let startExtrinsics = initial else {
            return .rejected(reason: "Unable to initialize a valid camera pose from strip geometry.")
        }

        let refined = refineLevenbergMarquardt(
            initial: startExtrinsics,
            correspondences: correspondences,
            intrinsics: intrinsics
        )

        // Validate cheirality and reprojection error.
        let rotation = refined.rotation
        let det = simd_determinant(rotation)
        guard abs(det - 1.0) < 1e-3 else {
            return .rejected(reason: "Solved camera rotation matrix is not orthonormal.")
        }

        let allowedRMSE = maxReprojectionRMSEPx ?? max(3.0, Double(max(intrinsics.width, intrinsics.height)) * 0.003)
        let inlierThreshold = max(6.0, allowedRMSE * 2.0)

        var positiveDepthCount = 0
        var inlierCount = 0
        var sumSqErr = 0.0
        var validProjectedCount = 0

        for corr in correspondences {
            let pc = rotation * corr.fieldPoint + refined.tvec
            guard pc.z > 0.05, let projected = intrinsics.project(cameraPoint: pc) else {
                continue
            }
            positiveDepthCount += 1
            let dx = Double(projected.x - corr.imagePoint.x)
            let dy = Double(projected.y - corr.imagePoint.y)
            let err = hypot(dx, dy)
            sumSqErr += err * err
            validProjectedCount += 1
            if err <= inlierThreshold {
                inlierCount += 1
            }
        }

        let total = Double(correspondences.count)
        guard Double(positiveDepthCount) / total >= 0.90, validProjectedCount >= 6 else {
            return .rejected(reason: "Strip points failed positive camera depth check.")
        }

        let rmse = sqrt(sumSqErr / Double(validProjectedCount))
        let inlierRatio = Double(inlierCount) / total

        guard rmse.isFinite, rmse <= allowedRMSE else {
            return .rejected(
                reason: String(
                    format: "Reprojection error too high (%.2f px; limit %.2f px).",
                    rmse,
                    allowedRMSE
                )
            )
        }
        guard inlierRatio >= minimumInlierRatio else {
            return .rejected(
                reason: String(
                    format: "Too few reprojection inliers (%.0f%%; need >= %.0f%%).",
                    inlierRatio * 100,
                    minimumInlierRatio * 100
                )
            )
        }

        // Camera optical center in world coordinates: p_cam = -R^T * t.
        let rTranspose = rotation.transpose
        let cameraPos = -(rTranspose * refined.tvec)
        guard cameraPos.x.isFinite, cameraPos.y.isFinite, cameraPos.z.isFinite else {
            return .rejected(reason: "Solved camera position is non-finite.")
        }
        guard hypot(cameraPos.x, cameraPos.y) <= maxDistanceFromCenterM,
              cameraPos.z >= -0.05, cameraPos.z <= 5.0
        else {
            return .rejected(
                reason: String(
                    format: "Solved camera position (%.2f, %.2f, %.2f m) is outside valid range.",
                    cameraPos.x,
                    cameraPos.y,
                    cameraPos.z
                )
            )
        }

        // Camera optical axis (+Z_c) and image-up (-Y_c) transformed into Ozton field coordinates.
        let forwardWorld = simd_normalize(rTranspose * SIMD3<Double>(0, 0, 1))
        let upWorld = simd_normalize(rTranspose * SIMD3<Double>(0, -1, 0))
        guard let headingRad = GpsFieldGeometry.headingRad(fromForwardVector: forwardWorld) else {
            return .rejected(reason: "Viewing direction is nearly vertical; heading is undefined.")
        }

        return .solved(
            GpsPoseEstimate(
                xM: cameraPos.x,
                yM: cameraPos.y,
                zM: cameraPos.z,
                headingRad: headingRad,
                reprojectionRMSEPx: rmse,
                inlierRatio: inlierRatio,
                pointCount: correspondences.count,
                stripIDs: distinctStrips,
                intrinsicsSource: intrinsics.source,
                forwardVector: forwardWorld,
                upVector: upWorld,
                intrinsics: intrinsics
            )
        )
    }

    // MARK: - Multi-Wall 3D DLT Initialization

    private static func initializeFromDLT(
        correspondences: [StripCorrespondence],
        intrinsics: CameraIntrinsics
    ) -> Extrinsics? {
        guard correspondences.count >= 6 else { return nil }

        // Center and isotropically scale 3D points for numerical conditioning.
        var mean = SIMD3<Double>(0, 0, 0)
        for c in correspondences { mean += c.fieldPoint }
        mean /= Double(correspondences.count)

        var meanDist = 0.0
        for c in correspondences { meanDist += simd_length(c.fieldPoint - mean) }
        meanDist /= Double(correspondences.count)
        guard meanDist > 1e-6 else { return nil }
        let scale = sqrt(3.0) / meanDist

        // Build 12x12 normal matrix A^T A.
        var ata = [Double](repeating: 0, count: 144)
        for c in correspondences {
            let xn = (Double(c.imagePoint.x) - intrinsics.cx) / intrinsics.fx
            let yn = (Double(c.imagePoint.y) - intrinsics.cy) / intrinsics.fy
            let p = (c.fieldPoint - mean) * scale

            let row1: [Double] = [p.x, p.y, p.z, 1, 0, 0, 0, 0, -xn * p.x, -xn * p.y, -xn * p.z, -xn]
            let row2: [Double] = [0, 0, 0, 0, p.x, p.y, p.z, 1, -yn * p.x, -yn * p.y, -yn * p.z, -yn]
            accumulateOuterProduct(&ata, size: 12, row: row1)
            accumulateOuterProduct(&ata, size: 12, row: row2)
        }

        guard let vec = smallestEigenvector(symmetricMatrix: ata, size: 12) else { return nil }

        // Extract M = [R_scaled | t_shifted] from normalized coordinates.
        let r0 = SIMD3<Double>(vec[0], vec[1], vec[2])
        let r1 = SIMD3<Double>(vec[4], vec[5], vec[6])
        let r2 = SIMD3<Double>(vec[8], vec[9], vec[10])
        var m = simd_double3x3(rows: [r0, r1, r2])
        var tShifted = SIMD3<Double>(vec[3], vec[7], vec[11])

        // Pick sign so median point depth is positive.
        var positiveCount = 0
        for c in correspondences {
            let p = (c.fieldPoint - mean) * scale
            if simd_dot(r2, p) + tShifted.z > 0 { positiveCount += 1 }
        }
        if positiveCount < correspondences.count / 2 {
            m = -m
            tShifted = -tShifted
        }

        let normScale = (simd_length(r0) + simd_length(r1) + simd_length(r2)) / 3.0
        guard normScale > 1e-8 else { return nil }

        let rOrtho = orthonormalizeRotation(m * (1.0 / normScale))
        // Undo 3D scaling & centering: p_cam = R * scale * (X - mean) + t_shifted / normScale
        // => t_world = t_shifted / (normScale * scale) - R * mean.
        let tWorld = (tShifted / (normScale * scale)) - (rOrtho * mean)
        return Extrinsics(rvec: rodriguesVector(rOrtho), tvec: tWorld)
    }

    // MARK: - Single-Wall Planar Homography Initialization

    private static func initializeFromSingleWallHomography(
        correspondences: [StripCorrespondence],
        stripID: Int,
        intrinsics: CameraIntrinsics
    ) -> Extrinsics? {
        guard let strip = GpsFieldGeometry.strip(id: stripID) else { return nil }
        let wallPoints = correspondences.filter { $0.stripID == stripID }
        guard wallPoints.count >= 6 else { return nil }

        let origin = SIMD3<Double>(strip.startTopCorner.x, strip.startTopCorner.y, GpsFieldGeometry.stripMidZM)
        let uAxis = simd_normalize(strip.columnTangent)
        let vAxis = SIMD3<Double>(0, 0, -1) // downward along strip so uAxis × vAxis = -inwardNormal?
        let nAxis = simd_normalize(simd_cross(uAxis, vAxis))

        // Normalize 2D plane coordinates (u, v).
        var uMean = 0.0, vMean = 0.0
        let locals = wallPoints.map { c -> (u: Double, v: Double, xn: Double, yn: Double) in
            let d = c.fieldPoint - origin
            let u = simd_dot(d, uAxis)
            let v = simd_dot(d, vAxis)
            uMean += u
            vMean += v
            let xn = (Double(c.imagePoint.x) - intrinsics.cx) / intrinsics.fx
            let yn = (Double(c.imagePoint.y) - intrinsics.cy) / intrinsics.fy
            return (u, v, xn, yn)
        }
        uMean /= Double(locals.count)
        vMean /= Double(locals.count)

        var meanRadius = 0.0
        for p in locals { meanRadius += hypot(p.u - uMean, p.v - vMean) }
        meanRadius /= Double(locals.count)
        guard meanRadius > 1e-6 else { return nil }
        let s = sqrt(2.0) / meanRadius

        var ata = [Double](repeating: 0, count: 81)
        for p in locals {
            let un = (p.u - uMean) * s
            let vn = (p.v - vMean) * s
            let row1: [Double] = [un, vn, 1, 0, 0, 0, -p.xn * un, -p.xn * vn, -p.xn]
            let row2: [Double] = [0, 0, 0, un, vn, 1, -p.yn * un, -p.yn * vn, -p.yn]
            accumulateOuterProduct(&ata, size: 9, row: row1)
            accumulateOuterProduct(&ata, size: 9, row: row2)
        }

        guard let vec = smallestEigenvector(symmetricMatrix: ata, size: 9) else { return nil }
        var h1 = SIMD3<Double>(vec[0], vec[3], vec[6])
        var h2 = SIMD3<Double>(vec[1], vec[4], vec[7])
        var h3 = SIMD3<Double>(vec[2], vec[5], vec[8])

        // Undo plane normalization: H_orig = H_norm * [[s, 0, -s*uMean], [0, s, -s*vMean], [0, 0, 1]].
        let h1Orig = h1 * s
        let h2Orig = h2 * s
        let h3Orig = h3 - h1 * (s * uMean) - h2 * (s * vMean)

        let lambda = 0.5 * (simd_length(h1Orig) + simd_length(h2Orig))
        guard lambda > 1e-8 else { return nil }

        h1 = h1Orig / lambda
        h2 = h2Orig / lambda
        h3 = h3Orig / lambda
        var positiveDepthCount = 0
        for p in locals {
            if h1.z * p.u + h2.z * p.v + h3.z > 0 { positiveDepthCount += 1 }
        }
        if positiveDepthCount < locals.count / 2 {
            h1 = -h1
            h2 = -h2
            h3 = -h3
        }

        let r3 = simd_cross(h1, h2)
        let rPlane = orthonormalizeRotation(simd_double3x3(columns: (h1, h2, r3)))
        let basisWorldToPlane = simd_double3x3(rows: [uAxis, vAxis, nAxis])
        let rWorld = rPlane * basisWorldToPlane
        let tWorld = h3 - rWorld * origin
        return Extrinsics(rvec: rodriguesVector(rWorld), tvec: tWorld)
    }

    // MARK: - Levenberg-Marquardt Nonlinear Refinement

    private static func refineLevenbergMarquardt(
        initial: Extrinsics,
        correspondences: [StripCorrespondence],
        intrinsics: CameraIntrinsics,
        maxIterations: Int = 25
    ) -> Extrinsics {
        var current = initial
        var lambda = 1e-3
        let eps = 1e-6
        let huberDelta = 3.0

        func residuals(_ ext: Extrinsics) -> [Double] {
            let r = ext.rotation
            var out = [Double]()
            out.reserveCapacity(correspondences.count * 2)
            for c in correspondences {
                let pc = r * c.fieldPoint + ext.tvec
                let z = max(1e-4, pc.z)
                let u = intrinsics.fx * (pc.x / z) + intrinsics.cx
                let v = intrinsics.fy * (pc.y / z) + intrinsics.cy
                out.append(u - Double(c.imagePoint.x))
                out.append(v - Double(c.imagePoint.y))
            }
            return out
        }

        func robustCost(_ r: [Double]) -> Double {
            var total = 0.0
            for i in stride(from: 0, to: r.count, by: 2) {
                let err = hypot(r[i], r[i + 1])
                if err <= huberDelta {
                    total += 0.5 * err * err
                } else {
                    total += huberDelta * (err - 0.5 * huberDelta)
                }
            }
            return total
        }

        var res = residuals(current)
        var cost = robustCost(res)

        for _ in 0..<maxIterations {
            var jtj = [Double](repeating: 0, count: 36)
            var jtr = [Double](repeating: 0, count: 6)

            // Compute numerical Jacobian columns.
            var cols = [[Double]]()
            cols.reserveCapacity(6)
            for p in 0..<6 {
                var perturbed = current
                switch p {
                case 0: perturbed.rvec.x += eps
                case 1: perturbed.rvec.y += eps
                case 2: perturbed.rvec.z += eps
                case 3: perturbed.tvec.x += eps
                case 4: perturbed.tvec.y += eps
                default: perturbed.tvec.z += eps
                }
                let rPlus = residuals(perturbed)
                var col = [Double](repeating: 0, count: res.count)
                for k in 0..<res.count {
                    col[k] = (rPlus[k] - res[k]) / eps
                }
                cols.append(col)
            }

            for i in stride(from: 0, to: res.count, by: 2) {
                let err = hypot(res[i], res[i + 1])
                let w = err <= huberDelta ? 1.0 : (huberDelta / err)
                for k in i...(i + 1) {
                    let rk = res[k]
                    for r in 0..<6 {
                        let jr = cols[r][k]
                        jtr[r] += w * jr * rk
                        for c in 0..<6 {
                            jtj[r * 6 + c] += w * jr * cols[c][k]
                        }
                    }
                }
            }

            var damped = jtj
            var rhs = jtr.map { -$0 }
            for i in 0..<6 {
                damped[i * 6 + i] += lambda * max(1.0, jtj[i * 6 + i])
            }

            guard let step = solveLinearSystem(matrix: damped, rhs: &rhs, size: 6) else {
                break
            }

            let stepNorm = sqrt(step.reduce(0.0) { $0 + $1 * $1 })
            if stepNorm < 1e-7 { break }

            let candidate = Extrinsics(
                rvec: current.rvec + SIMD3<Double>(step[0], step[1], step[2]),
                tvec: current.tvec + SIMD3<Double>(step[3], step[4], step[5])
            )
            let candidateRes = residuals(candidate)
            let candidateCost = robustCost(candidateRes)

            if candidateCost < cost {
                current = candidate
                res = candidateRes
                cost = candidateCost
                lambda = max(1e-7, lambda * 0.3)
            } else {
                lambda = min(1e6, lambda * 5.0)
                if lambda >= 1e6 { break }
            }
        }

        return current
    }

    // MARK: - Linear Algebra Helpers

    private static func accumulateOuterProduct(_ ata: inout [Double], size: Int, row: [Double]) {
        for i in 0..<size {
            let ri = row[i]
            if ri == 0 { continue }
            let base = i * size
            for j in i..<size {
                ata[base + j] += ri * row[j]
            }
        }
        // Mirror upper triangle to lower triangle on caller or inside solver.
        for i in 0..<size {
            for j in (i + 1)..<size {
                ata[j * size + i] = ata[i * size + j]
            }
        }
    }

    /// Computes the eigenvector corresponding to the smallest eigenvalue of a real symmetric matrix
    /// using cyclic Jacobi rotations.
    private static func smallestEigenvector(symmetricMatrix input: [Double], size n: Int) -> [Double]? {
        var a = input
        var v = [Double](repeating: 0, count: n * n)
        for i in 0..<n { v[i * n + i] = 1.0 }

        for _ in 0..<80 {
            var p = 0
            var q = 1
            var maxOff = 0.0
            for i in 0..<n {
                for j in (i + 1)..<n {
                    let val = abs(a[i * n + j])
                    if val > maxOff {
                        maxOff = val
                        p = i
                        q = j
                    }
                }
            }
            if maxOff < 1e-12 { break }

            let app = a[p * n + p]
            let aqq = a[q * n + q]
            let apq = a[p * n + q]
            let phi = 0.5 * atan2(2.0 * apq, aqq - app)
            let c = cos(phi)
            let s = sin(phi)

            for i in 0..<n where i != p && i != q {
                let aip = a[i * n + p]
                let aiq = a[i * n + q]
                a[i * n + p] = c * aip - s * aiq
                a[p * n + i] = a[i * n + p]
                a[i * n + q] = s * aip + c * aiq
                a[q * n + i] = a[i * n + q]
            }

            a[p * n + p] = c * c * app - 2.0 * s * c * apq + s * s * aqq
            a[q * n + q] = s * s * app + 2.0 * s * c * apq + c * c * aqq
            a[p * n + q] = 0
            a[q * n + p] = 0

            for i in 0..<n {
                let vip = v[i * n + p]
                let viq = v[i * n + q]
                v[i * n + p] = c * vip - s * viq
                v[i * n + q] = s * vip + c * viq
            }
        }

        var minCol = 0
        var minVal = a[0]
        for i in 1..<n where a[i * n + i] < minVal {
            minVal = a[i * n + i]
            minCol = i
        }
        var eig = (0..<n).map { v[$0 * n + minCol] }
        let norm = sqrt(eig.reduce(0.0) { $0 + $1 * $1 })
        guard norm > 1e-12 else { return nil }
        for i in 0..<n { eig[i] /= norm }
        return eig
    }

    private static func solveLinearSystem(matrix input: [Double], rhs: inout [Double], size n: Int) -> [Double]? {
        var a = input
        var b = rhs

        for col in 0..<n {
            var pivotRow = col
            var maxAbs = abs(a[col * n + col])
            for row in (col + 1)..<n {
                let val = abs(a[row * n + col])
                if val > maxAbs {
                    maxAbs = val
                    pivotRow = row
                }
            }
            guard maxAbs > 1e-12 else { return nil }

            if pivotRow != col {
                for j in col..<n {
                    let tmp = a[col * n + j]
                    a[col * n + j] = a[pivotRow * n + j]
                    a[pivotRow * n + j] = tmp
                }
                let tmpB = b[col]
                b[col] = b[pivotRow]
                b[pivotRow] = tmpB
            }

            let pivot = a[col * n + col]
            for row in (col + 1)..<n {
                let factor = a[row * n + col] / pivot
                for j in col..<n {
                    a[row * n + j] -= factor * a[col * n + j]
                }
                b[row] -= factor * b[col]
            }
        }

        var x = [Double](repeating: 0, count: n)
        for row in stride(from: n - 1, through: 0, by: -1) {
            var sum = b[row]
            for j in (row + 1)..<n {
                sum -= a[row * n + j] * x[j]
            }
            x[row] = sum / a[row * n + row]
        }
        return x
    }

    private static func orthonormalizeRotation(_ m: simd_double3x3) -> simd_double3x3 {
        // Gram-Schmidt orthogonalization across columns + positive determinant check.
        var c0 = m.columns.0
        var c1 = m.columns.1
        c0 = simd_normalize(c0)
        c1 = simd_normalize(c1 - c0 * simd_dot(c0, c1))
        var c2 = simd_cross(c0, c1)
        if simd_dot(c2, m.columns.2) < 0 {
            c2 = -c2
            c1 = -c1
        }
        return simd_double3x3(columns: (c0, c1, c2))
    }

    static func rodriguesMatrix(_ rvec: SIMD3<Double>) -> simd_double3x3 {
        let theta = simd_length(rvec)
        if theta < 1e-10 {
            return matrix_identity_double3x3
        }
        let k = rvec / theta
        let c = cos(theta)
        let s = sin(theta)
        let t = 1.0 - c
        return simd_double3x3(
            rows: [
                SIMD3(t * k.x * k.x + c, t * k.x * k.y - s * k.z, t * k.x * k.z + s * k.y),
                SIMD3(t * k.x * k.y + s * k.z, t * k.y * k.y + c, t * k.y * k.z - s * k.x),
                SIMD3(t * k.x * k.z - s * k.y, t * k.y * k.z + s * k.x, t * k.z * k.z + c),
            ]
        )
    }

    static func rodriguesVector(_ r: simd_double3x3) -> SIMD3<Double> {
        let trace = r.columns.0.x + r.columns.1.y + r.columns.2.z
        let cosTheta = max(-1.0, min(1.0, (trace - 1.0) * 0.5))
        let theta = acos(cosTheta)
        if theta < 1e-9 {
            return SIMD3(0, 0, 0)
        }
        let s = 2.0 * sin(theta)
        if abs(s) < 1e-7 {
            // Near pi: extract dominant axis from (R + I) / 2.
            let xx = max(0.0, (r.columns.0.x + 1.0) * 0.5)
            let yy = max(0.0, (r.columns.1.y + 1.0) * 0.5)
            let zz = max(0.0, (r.columns.2.z + 1.0) * 0.5)
            let axis: SIMD3<Double>
            if xx >= yy && xx >= zz {
                let x = sqrt(xx)
                axis = SIMD3(x, r.columns.1.x / (2 * x), r.columns.2.x / (2 * x))
            } else if yy >= zz {
                let y = sqrt(yy)
                axis = SIMD3(r.columns.1.x / (2 * y), y, r.columns.2.y / (2 * y))
            } else {
                let z = sqrt(zz)
                axis = SIMD3(r.columns.2.x / (2 * z), r.columns.2.y / (2 * z), z)
            }
            return simd_normalize(axis) * theta
        }
        return SIMD3(
            r.columns.1.z - r.columns.2.y,
            r.columns.2.x - r.columns.0.z,
            r.columns.0.y - r.columns.1.x
        ) * (theta / s)
    }
}
