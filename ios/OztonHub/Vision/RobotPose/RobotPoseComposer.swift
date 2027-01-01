import CoreGraphics
import Foundation
import simd

/// Composes a robot pose on CPU strictly *after* independent GPS camera localization
/// and AprilTag detection complete on the same exposure. Never feeds back into camera
/// pose estimation and requires no stationary lock.
enum RobotPoseComposer {
    private static let minEdgePixels = 16.0
    private static let minIncidence = 0.12
    private static let maxRMSEPx = 2.5
    private static let maxRelativePlaneError = 0.10
    // Nearest IEEE-754 float below pi so values round strictly inside the inclusive wire limit.
    private static let piInsideWireRange = Double(Float(0x1.921fb4p+1))

    /// Fits the mounted tag square to the camera pose and transforms the
    /// tag center into the robot chassis origin. Returns `nil` if the matching tag is
    /// missing, duplicated, occluded, grazing, or geometrically inconsistent.
    static func fit(
        cameraPose: GpsPoseEstimate,
        tagOutlines: [FieldOutline],
        intrinsics: CameraIntrinsics,
        mount: ChassisTagMount
    ) -> RobotTagFit? {
        guard intrinsics.isValid, mount.isValid else { return nil }

        let matching = tagOutlines.filter { $0.kind == .robotTag && $0.id == mount.id }
        guard matching.count == 1, matching[0].corners.count == 4 else { return nil }
        let corners = matching[0].corners.map {
            SIMD2<Double>(
                $0.x * Double(intrinsics.width) - 0.5,
                $0.y * Double(intrinsics.height) - 0.5
            )
        }

        let eye = SIMD3(cameraPose.xM, cameraPose.yM, cameraPose.zM)
        let forward = simd_normalize(cameraPose.forwardVector)
        let up = simd_normalize(cameraPose.upVector)
        let right = simd_normalize(simd_cross(forward, up))
        guard [eye, forward, up, right].allSatisfy({ $0.x.isFinite && $0.y.isFinite && $0.z.isFinite }) else {
            return nil
        }

        let edge = mount.sizeM
        let height = mount.heightM
        let sideMount = mount.sideMount == true
        let cornerHeights = sideMount
            ? [height + edge / 2, height + edge / 2, height - edge / 2, height - edge / 2]
            : [Double](repeating: height, count: 4)
        var plane = [SIMD2<Double>](repeating: .zero, count: 4)
        var grazing = 1.0
        var minimumEdgePixels = Double.infinity
        for k in 0..<4 {
            let pixel = corners[k]
            let nextPixel = corners[(k + 1) & 3]
            minimumEdgePixels = min(minimumEdgePixels, simd_distance(pixel, nextPixel))
            let nx = (pixel.x - intrinsics.cx) / intrinsics.fx
            let ny = (pixel.y - intrinsics.cy) / intrinsics.fy
            let rayRaw = forward + nx * right - ny * up
            let rayLen = simd_length(rayRaw)
            guard rayLen.isFinite, rayLen > 0 else { return nil }
            let ray = rayRaw / rayLen
            guard ray.x.isFinite, ray.y.isFinite, ray.z.isFinite, abs(ray.z) > minIncidence else { return nil }
            grazing = min(grazing, abs(ray.z))
            let scale = (cornerHeights[k] - eye.z) / ray.z
            guard scale > 0 else { return nil }
            plane[k] = SIMD2(eye.x + ray.x * scale, eye.y + ray.y * scale)
        }
        guard minimumEdgePixels >= minEdgePixels else { return nil }

        // Fit the known square to the XY intersections at the surveyed corner heights.
        var center = (plane[0] + plane[1] + plane[2] + plane[3]) * 0.25
        let horizontal = plane[1] + plane[2] - plane[0] - plane[3]
        let vertical = plane[0] + plane[1] - plane[2] - plane[3]
        if !sideMount && horizontal.x * vertical.y - horizontal.y * vertical.x <= 0 { return nil }
        let direction = sideMount ? horizontal : horizontal + SIMD2(vertical.y, -vertical.x)
        guard simd_length_squared(direction) > edge * edge else { return nil }
        var angle = atan2(direction.y, direction.x)

        // Intersecting rays with a height plane amplifies vertical pixel errors at
        // shallow angles. Fit the three rigid degrees of freedom in the image,
        // keeping the surveyed size, heights and independent plane check fixed.
        func evaluate(center: SIMD2<Double>, angle: Double) -> Reprojection? {
            let axis = SIMD2(cos(angle), sin(angle))
            let top = sideMount ? SIMD2<Double>.zero : SIMD2(-axis.y, axis.x)
            let normal = sideMount ? SIMD3(axis.y, -axis.x, 0) : SIMD3(0, 0, 1)
            let toEye = eye - SIMD3(center.x, center.y, height)
            let incidence = simd_dot(simd_normalize(toEye), normal)
            guard incidence > minIncidence else { return nil }
            var result = Reprojection(incidence: incidence)
            let offsets = [-axis + top, axis + top, axis - top, -axis - top]
            for k in 0..<4 {
                let offset = (edge * 0.5) * offsets[k]
                let xy = center + offset
                result.planeError += simd_length_squared(plane[k] - xy)
                let delta = SIMD3(xy.x, xy.y, cornerHeights[k]) - eye
                let depth = simd_dot(delta, forward)
                guard depth > 0 else { return nil }
                let u = simd_dot(delta, right) / depth
                let v = simd_dot(delta, -up) / depth
                result.add(
                    residual: corners[k].x - (intrinsics.fx * u + intrinsics.cx),
                    gradient: (intrinsics.fx / depth) * (right - u * forward), offset: offset
                )
                result.add(
                    residual: corners[k].y - (intrinsics.fy * v + intrinsics.cy),
                    gradient: (intrinsics.fy / depth) * (-up - v * forward), offset: offset
                )
            }
            guard result.pixelError.isFinite,
                  sqrt(result.planeError * 0.25) / edge <= maxRelativePlaneError else { return nil }
            return result
        }

        guard var fit = evaluate(center: center, angle: angle) else { return nil }
        for _ in 0..<5 {
            guard simd_determinant(fit.normal) > 0 else { break }
            let step = simd_inverse(fit.normal) * fit.rhs
            let next = center + SIMD2(step.x, step.y)
            guard let trial = evaluate(center: next, angle: angle + step.z),
                  trial.pixelError < fit.pixelError else { break }
            center = next
            angle += step.z
            fit = trial
        }
        let rms = sqrt(fit.pixelError * 0.25)
        guard rms <= maxRMSEPx else { return nil }
        let relativeError = sqrt(fit.planeError * 0.25) / edge
        grazing = min(grazing, fit.incidence)
        let yaw = angle - mount.topYawRad
        let wrapped = atan2(sin(yaw), cos(yaw))
        let heading = min(max(wrapped, -piInsideWireRange), piInsideWireRange)
        let chassisForward = SIMD2(-sin(heading), cos(heading))
        let chassisRight = SIMD2(chassisForward.y, -chassisForward.x)
        let origin = center - mount.rightM * chassisRight - mount.forwardM * chassisForward
        guard origin.x.isFinite, origin.y.isFinite else { return nil }

        let confidence = min(grazing, min(1.0 - rms / maxRMSEPx, 1.0 - relativeError / maxRelativePlaneError))
        return RobotTagFit(
            tagID: mount.id,
            xM: origin.x,
            yM: origin.y,
            headingRad: heading,
            confidence: min(max(confidence, 0.0), 1.0),
            reprojectionRMSEPx: rms
        )
    }

    private struct Reprojection {
        let incidence: Double
        var planeError = 0.0
        var pixelError = 0.0
        var normal = simd_double3x3(diagonal: .zero)
        var rhs = SIMD3<Double>.zero

        mutating func add(residual: Double, gradient: SIMD3<Double>, offset: SIMD2<Double>) {
            let yaw = offset.x * gradient.y - offset.y * gradient.x
            let row = SIMD3(gradient.x, gradient.y, yaw)
            normal = normal + simd_double3x3(row.x * row, row.y * row, row.z * row)
            rhs += residual * row
            pixelError += residual * residual
        }
    }

    /// Evaluates every configured chassis tag mount and selects the highest-confidence fit
    /// (breaking ties by lowest reprojection RMSE).
    static func fitBest(
        cameraPose: GpsPoseEstimate,
        tagOutlines: [FieldOutline],
        intrinsics: CameraIntrinsics,
        mounts: [ChassisTagMount]
    ) -> RobotTagFit? {
        var best: RobotTagFit?
        for mount in mounts {
            guard let candidate = fit(
                cameraPose: cameraPose,
                tagOutlines: tagOutlines,
                intrinsics: intrinsics,
                mount: mount
            ) else { continue }
            if let current = best {
                let betterConfidence = candidate.confidence > current.confidence + 1e-4
                let tiedWithLowerRMSE = abs(candidate.confidence - current.confidence) <= 1e-4
                    && candidate.reprojectionRMSEPx < current.reprojectionRMSEPx
                if betterConfidence || tiedWithLowerRMSE {
                    best = candidate
                }
            } else {
                best = candidate
            }
        }
        return best
    }
}

/// Locally measured chassis AprilTag mount relative to the robot origin
/// in Ozton's right, forward, up axes (meters, radians).
struct ChassisTagMount: Hashable, Codable, Sendable {
    let id: UInt32
    let sizeM: Double
    let heightM: Double
    let rightM: Double
    let forwardM: Double
    let topYawRad: Double
    var sideMount: Bool? = nil

    enum CodingKeys: String, CodingKey {
        case id
        case sizeM = "size_m"
        case heightM = "height_m"
        case rightM = "right_m"
        case forwardM = "forward_m"
        case topYawRad = "top_yaw_rad"
        case sideMount = "side_mount"
    }

    var isValid: Bool {
        RobotTagFamily.robotIDRange.contains(id) &&
        [sizeM, heightM, rightM, forwardM, topYawRad].allSatisfy { Float($0).isFinite } &&
        Float(sizeM) > 0 && Float(heightM) > 0
    }
}

/// Composed same-exposure robot pose reference serialized over companion/v1.
/// The `lock_id` wire field carries the local phone mount-session UUID for Hub
/// monotonicity and provenance without any stationary lock workflow.
struct RobotReference: Hashable, Codable, Sendable {
    let lockID: String
    let tagID: UInt32
    let captureUnixUs: Int64
    let xM: Double
    let yM: Double
    let headingRad: Double
    let confidence: Double
    let reprojectionRMSEPx: Double
    var xStdM: Double? = nil
    var yStdM: Double? = nil
    var headingStdRad: Double? = nil

    enum CodingKeys: String, CodingKey {
        case lockID = "lock_id"
        case tagID = "tag_id"
        case captureUnixUs = "capture_unix_us"
        case xM = "x_m"
        case yM = "y_m"
        case headingRad = "heading_rad"
        case xStdM = "x_std_m"
        case yStdM = "y_std_m"
        case headingStdRad = "heading_std_rad"
        case confidence
        case reprojectionRMSEPx = "reprojection_rmse_px"
    }

    func isFresh(at now: Date) -> Bool {
        guard captureUnixUs > 0, captureUnixUs <= (1 << 53),
              RobotTagFamily.robotIDRange.contains(tagID),
              let uuid = UUID(uuidString: lockID), uuid.uuidString.lowercased() == lockID,
              [xM, yM, headingRad, confidence, reprojectionRMSEPx].allSatisfy(\.isFinite),
              (-Double.pi...Double.pi).contains(headingRad),
              (0...1).contains(confidence), reprojectionRMSEPx >= 0 else { return false }
        let age = now.timeIntervalSince1970 - Double(captureUnixUs) / 1_000_000
        return (0...0.5).contains(age)
    }
}

/// Geometric fit of a surveyed chassis tag against a camera pose.
struct RobotTagFit: Equatable, Codable, Sendable {
    let tagID: UInt32
    let xM: Double
    let yM: Double
    let headingRad: Double
    let confidence: Double
    let reprojectionRMSEPx: Double
}
