import CoreGraphics
import Foundation
import simd

/// Physical configuration of a rigid `tag36h11` practice marker mounted on the robot chassis.
///
/// Offsets are expressed in Ozton robot coordinates (`+x` right, `+y` forward, `+z` up;
/// heading `0` along `+y`, positive turning left).
struct TripodMountConfig: Equatable, Sendable {
    var tagID: UInt32 = 200
    /// Measured outer black-border width of the tag in meters (e.g., 0.1524 m = 6 in).
    var tagSizeM: Double = 0.1524
    /// Tag center position relative to the Ozton robot origin (right +, meters).
    var mountRightM: Double = 0.0
    /// Tag center position relative to the Ozton robot origin (forward +, meters).
    var mountForwardM: Double = 0.0
    /// CCW rotation of the tag's printed top edge relative to robot `+y` forward (radians).
    var mountYawRad: Double = 0.0

    var isValid: Bool {
        (200...255).contains(tagID)
            && tagSizeM.isFinite && tagSizeM > 0.02 && tagSizeM <= 1.0
            && mountRightM.isFinite && abs(mountRightM) <= 1.0
            && mountForwardM.isFinite && abs(mountForwardM) <= 1.0
            && mountYawRad.isFinite && abs(mountYawRad) <= .pi
    }
}

/// Explicitly locked stationary tripod camera calibration derived from stock VEX GPS strips.
struct TripodCalibrationLock: Equatable, Sendable {
    static let maxPositionDriftM: Double = 0.10
    static let minForwardAlignmentDot: Double = 0.992 // ~7.2 deg

    let lockID: String
    let lockedAt: Date
    let cameraPose: GpsPoseEstimate

    init(
        cameraPose: GpsPoseEstimate,
        lockID: String = UUID().uuidString.lowercased(),
        lockedAt: Date = Date()
    ) {
        self.lockID = lockID
        self.lockedAt = lockedAt
        self.cameraPose = cameraPose
    }

    /// Returns `false` if a newly solved GPS camera pose or frame setup disagrees with
    /// the locked tripod calibration, indicating the tripod or camera moved.
    func isConsistent(with livePose: GpsPoseEstimate) -> Bool {
        guard livePose.fieldMap == cameraPose.fieldMap,
              let lockedK = cameraPose.intrinsics,
              let liveK = livePose.intrinsics,
              lockedK.width == liveK.width,
              lockedK.height == liveK.height
        else {
            return false
        }
        let drift = simd_distance(
            SIMD3(livePose.xM, livePose.yM, livePose.zM),
            SIMD3(cameraPose.xM, cameraPose.yM, cameraPose.zM)
        )
        let fwdDot = simd_dot(
            simd_normalize(livePose.forwardVector),
            simd_normalize(cameraPose.forwardVector)
        )
        return drift <= Self.maxPositionDriftM && fwdDot >= Self.minForwardAlignmentDot
    }
}

enum TripodLockState: Equatable, Sendable {
    case unlocked
    case locked(TripodCalibrationLock)
    case invalidated(reason: String)

    var activeLock: TripodCalibrationLock? {
        if case .locked(let lock) = self { return lock }
        return nil
    }
}

/// Camera-only robot field pose estimator for a stationary GPS-locked tripod camera
/// observing a rigid `tag36h11` chassis marker detected on Metal.
enum TripodRobotPoseSolver {
    private static let maxReprojectionRMSEPx: Double = 3.5
    private static let minEdgePx: Double = 8.0

    static func solve(
        outline: FieldOutline,
        lock: TripodCalibrationLock,
        config: TripodMountConfig,
        captureUnixUs: UInt64
    ) -> RobotReferencePayload? {
        guard outline.kind == .robotTag,
              outline.id == config.tagID,
              outline.corners.count == 4,
              config.isValid,
              captureUnixUs >= 1,
              let k = lock.cameraPose.intrinsics,
              k.isValid
        else {
            return nil
        }

        let imagePx = outline.corners.map {
            SIMD2<Double>($0.x * Double(k.width) - 0.5, $0.y * Double(k.height) - 0.5)
        }
        let edges = (0..<4).map { i in simd_distance(imagePx[i], imagePx[(i + 1) % 4]) }
        guard let minEdge = edges.min(), minEdge >= minEdgePx else { return nil }

        let area1 = cross2(imagePx[1] - imagePx[0], imagePx[2] - imagePx[0])
        let area2 = cross2(imagePx[2] - imagePx[0], imagePx[3] - imagePx[0])
        guard area1 > 0, area2 > 0 else { return nil }

        let half = config.tagSizeM * 0.5
        // Canonical FieldTag.metal corner order: TL, TR, BR, BL -> +X right, +Y forward, +Z up.
        let tagWorld = [
            SIMD3<Double>(-half, half, 0),
            SIMD3<Double>(half, half, 0),
            SIMD3<Double>(half, -half, 0),
            SIMD3<Double>(-half, -half, 0),
        ]

        guard var pose = initializePlanarPose(world: tagWorld, image: imagePx, k: k) else {
            return nil
        }
        guard let rmse = refinePose(pose: &pose, world: tagWorld, image: imagePx, k: k),
              rmse.isFinite, rmse <= maxReprojectionRMSEPx
        else {
            return nil
        }

        // Compose T_field_from_cam * T_cam_from_tag.
        let camEye = SIMD3<Double>(lock.cameraPose.xM, lock.cameraPose.yM, lock.cameraPose.zM)
        let camFwd = simd_normalize(lock.cameraPose.forwardVector)
        let camUp = simd_normalize(lock.cameraPose.upVector)
        let camRight = simd_normalize(simd_cross(camFwd, camUp))
        let camDown = -camUp
        let rFieldFromCam = simd_double3x3(columns: (camRight, camDown, camFwd))

        let rFieldFromTag = rFieldFromCam * pose.rotation
        let tagCenterField = rFieldFromCam * pose.translation + camEye
        guard tagCenterField.x.isFinite, tagCenterField.y.isFinite, tagCenterField.z.isFinite,
              abs(tagCenterField.x) <= 3.0, abs(tagCenterField.y) <= 3.0,
              tagCenterField.z >= -0.2, tagCenterField.z <= 2.5
        else {
            return nil
        }

        // Tag +Y (column 1) projected onto field XY gives tag heading in Ozton convention.
        let tagFwdField = rFieldFromTag.columns.1
        let horizNorm = hypot(tagFwdField.x, tagFwdField.y)
        guard horizNorm >= 0.25 else { return nil }
        let tagHeading = atan2(-tagFwdField.x, tagFwdField.y)
        let robotHeading = wrapPi(tagHeading - config.mountYawRad)

        let robotFwd = SIMD2<Double>(-sin(robotHeading), cos(robotHeading))
        let robotRight = SIMD2<Double>(cos(robotHeading), sin(robotHeading))
        let robotX = tagCenterField.x - config.mountRightM * robotRight.x - config.mountForwardM * robotFwd.x
        let robotY = tagCenterField.y - config.mountRightM * robotRight.y - config.mountForwardM * robotFwd.y
        guard robotX.isFinite, robotY.isFinite, robotHeading.isFinite else { return nil }

        let rmseScore = max(0.0, min(1.0, 1.0 - rmse / maxReprojectionRMSEPx))
        let sizeScore = max(0.0, min(1.0, (minEdge - minEdgePx) / 32.0))
        let confidence = max(0.0, min(1.0, 0.65 * rmseScore + 0.35 * sizeScore))

        return RobotReferencePayload(
            lockID: lock.lockID,
            tagID: UInt16(config.tagID),
            captureUnixUs: captureUnixUs,
            xM: robotX,
            yM: robotY,
            headingRad: robotHeading,
            confidence: confidence,
            reprojectionRMSEPx: rmse
        )
    }

    // MARK: - SE(3) Planar Homography + Analytic Levenberg-Marquardt

    private struct Transform {
        var rotation: simd_double3x3
        var translation: SIMD3<Double>
    }

    private static func initializePlanarPose(
        world: [SIMD3<Double>],
        image: [SIMD2<Double>],
        k: CameraIntrinsics
    ) -> Transform? {
        let p = image.map { SIMD2<Double>(($0.x - k.cx) / k.fx, ($0.y - k.cy) / k.fy) }
        let a = p[1] - p[2]
        let b = p[3] - p[2]
        let c = p[0] - p[1] + p[2] - p[3]
        let det = cross2(a, b)
        guard abs(det) >= 1e-10 else { return nil }
        let g = cross2(c, b) / det
        let h = cross2(a, c) / det

        let w0 = world[0]
        let wxRaw = world[1] - w0
        let wyRaw = world[3] - w0
        let width = simd_length(wxRaw)
        let height = simd_length(wyRaw)
        guard min(width, height) >= 0.01 else { return nil }
        let wx = wxRaw / width
        let wy = wyRaw / height

        let hx = SIMD3<Double>(p[1].x * (1 + g) - p[0].x, p[1].y * (1 + g) - p[0].y, g) / width
        let hy = SIMD3<Double>(p[3].x * (1 + h) - p[0].x, p[3].y * (1 + h) - p[0].y, h) / height
        let hxLen = simd_length(hx)
        let hyLen = simd_length(hy)
        guard hxLen > 1e-8, hyLen > 1e-8 else { return nil }
        let scale = 2.0 / (hxLen + hyLen)
        let rx = hx / hxLen
        let rzRaw = simd_cross(rx, hy)
        let rzLen = simd_length(rzRaw)
        guard rzLen > 1e-8 else { return nil }
        let rz = rzRaw / rzLen
        let ry = simd_cross(rz, rx)

        let rCam = simd_double3x3(columns: (rx, ry, rz))
        let rWorld = simd_double3x3(columns: (wx, wy, simd_cross(wx, wy)))
        let rotation = rCam * rWorld.transpose
        let translation = scale * SIMD3<Double>(p[0].x, p[0].y, 1.0) - rotation * w0
        guard translation.x.isFinite, translation.y.isFinite, translation.z.isFinite else { return nil }
        return Transform(rotation: rotation, translation: translation)
    }

    private static func refinePose(
        pose: inout Transform,
        world: [SIMD3<Double>],
        image: [SIMD2<Double>],
        k: CameraIntrinsics
    ) -> Double? {
        var lambda = 1e-3
        var H = Array(repeating: Array(repeating: 0.0, count: 6), count: 6)
        var rhs = Array(repeating: 0.0, count: 6)
        guard var cost = evaluate(pose: pose, world: world, image: image, k: k, H: &H, rhs: &rhs) else {
            return nil
        }

        for _ in 0..<25 {
            var factor = H
            var step = rhs
            for i in 0..<6 {
                factor[i][i] += lambda * max(1.0, H[i][i])
            }
            guard solveCholesky(&factor, &step) else { break }
            let deltaNorm = sqrt(step.reduce(0.0) { $0 + $1 * $1 })
            if !deltaNorm.isFinite || deltaNorm < 1e-7 { break }

            let trial = applyUpdate(pose, step)
            var trialH = Array(repeating: Array(repeating: 0.0, count: 6), count: 6)
            var trialRhs = Array(repeating: 0.0, count: 6)
            if let trialCost = evaluate(pose: trial, world: world, image: image, k: k, H: &trialH, rhs: &trialRhs),
               trialCost < cost {
                pose = trial
                cost = trialCost
                H = trialH
                rhs = trialRhs
                lambda = max(1e-6, lambda * 0.3)
            } else {
                lambda *= 8.0
                if lambda > 1e6 { break }
            }
        }
        return sqrt(cost / Double(world.count))
    }

    private static func evaluate(
        pose: Transform,
        world: [SIMD3<Double>],
        image: [SIMD2<Double>],
        k: CameraIntrinsics,
        H: inout [[Double]],
        rhs: inout [Double]
    ) -> Double? {
        var squaredError = 0.0
        for i in 0..<world.count {
            let pc = pose.rotation * world[i] + pose.translation
            guard pc.z.isFinite, pc.z > 0.10 else { return nil }
            let invZ = 1.0 / pc.z
            let proj = SIMD2<Double>(k.fx * pc.x * invZ + k.cx, k.fy * pc.y * invZ + k.cy)
            let res = image[i] - proj
            squaredError += simd_length_squared(res)

            let du = SIMD3<Double>(k.fx * invZ, 0, -k.fx * pc.x * invZ * invZ)
            let dv = SIMD3<Double>(0, k.fy * invZ, -k.fy * pc.y * invZ * invZ)
            let ru = simd_cross(pc, du)
            let rv = simd_cross(pc, dv)
            let u = [du.x, du.y, du.z, ru.x, ru.y, ru.z]
            let v = [dv.x, dv.y, dv.z, rv.x, rv.y, rv.z]
            for r in 0..<6 {
                rhs[r] += u[r] * res.x + v[r] * res.y
                for c in 0...r {
                    H[r][c] += u[r] * u[c] + v[r] * v[c]
                }
            }
        }
        return squaredError
    }

    private static func applyUpdate(_ pose: Transform, _ step: [Double]) -> Transform {
        let v = SIMD3<Double>(step[0], step[1], step[2])
        let w = SIMD3<Double>(step[3], step[4], step[5])
        let angle = simd_length(w)
        let a = angle < 1e-4 ? 1.0 - angle * angle / 6.0 : sin(angle) / angle
        let b = angle < 1e-4 ? 0.5 - angle * angle / 24.0 : (1.0 - cos(angle)) / (angle * angle)
        let c = angle < 1e-4 ? 1.0 / 6.0 : (1.0 - a) / (angle * angle)
        let W = simd_double3x3(columns: (
            SIMD3<Double>(0, w.z, -w.y),
            SIMD3<Double>(-w.z, 0, w.x),
            SIMD3<Double>(w.y, -w.x, 0)
        ))
        let I = matrix_identity_double3x3
        let W2 = W * W
        let R = I + a * W + b * W2
        return Transform(
            rotation: R * pose.rotation,
            translation: R * pose.translation + (I + b * W + c * W2) * v
        )
    }

    private static func solveCholesky(_ H: inout [[Double]], _ rhs: inout [Double]) -> Bool {
        for i in 0..<6 {
            var d = H[i][i]
            for k in 0..<i { d -= H[i][k] * H[i][k] }
            guard d.isFinite, d > 1e-9 else { return false }
            H[i][i] = sqrt(d)
            for j in (i + 1)..<6 {
                var l = H[j][i]
                for k in 0..<i { l -= H[j][k] * H[i][k] }
                H[j][i] = l / H[i][i]
            }
            for k in 0..<i { rhs[i] -= H[i][k] * rhs[k] }
            rhs[i] /= H[i][i]
        }
        for i in stride(from: 5, through: 0, by: -1) {
            for k in (i + 1)..<6 { rhs[i] -= H[k][i] * rhs[k] }
            rhs[i] /= H[i][i]
        }
        return true
    }

    private static func cross2(_ a: SIMD2<Double>, _ b: SIMD2<Double>) -> Double {
        a.x * b.y - a.y * b.x
    }

    private static func wrapPi(_ angle: Double) -> Double {
        var wrapped = angle.truncatingRemainder(dividingBy: 2.0 * .pi)
        if wrapped > .pi { wrapped -= 2.0 * .pi }
        if wrapped < -.pi { wrapped += 2.0 * .pi }
        return wrapped
    }
}
