import CoreGraphics
import Foundation
import simd

/// Composes a robot pose on CPU strictly *after* independent GPS camera localization
/// and AprilTag detection complete on the same exposure. Never feeds back into camera
/// pose estimation and requires no stationary lock.
enum RobotPoseComposer {
    private static let minEdgePixels = 16.0
    private static let maxGrazingZ = -0.12
    private static let maxRMSEPx = 2.5
    private static let maxRelativePlaneError = 0.10
    // Nearest IEEE-754 float below pi so values round strictly inside the inclusive wire limit.
    private static let piInsideWireRange = Double(Float(0x1.921fb4p+1))

    /// Fits the horizontal up-facing tag square to the camera pose and transforms the
    /// tag center into the robot chassis origin. Returns `nil` if the matching tag is
    /// missing, duplicated, occluded, grazing, or geometrically inconsistent.
    static func fit(
        cameraPose: GpsPoseEstimate,
        tagOutlines: [FieldOutline],
        intrinsics: CameraIntrinsics,
        mount: ChassisTagMount
    ) -> RobotTagFit? {
        guard intrinsics.isValid, mount.isValid, cameraPose.zM > mount.heightM else { return nil }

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
            guard ray.x.isFinite, ray.y.isFinite, ray.z.isFinite, ray.z < maxGrazingZ else { return nil }
            grazing = min(grazing, -ray.z)
            let scale = (height - eye.z) / ray.z
            plane[k] = SIMD2(eye.x + ray.x * scale, eye.y + ray.y * scale)
        }
        guard minimumEdgePixels >= minEdgePixels else { return nil }

        // Orthogonal Procrustes for a known-size square in the horizontal plane z = height.
        let center = (plane[0] + plane[1] + plane[2] + plane[3]) * 0.25
        let horizontal = plane[1] + plane[2] - plane[0] - plane[3]
        let vertical = plane[0] + plane[1] - plane[2] - plane[3]
        guard horizontal.x * vertical.y - horizontal.y * vertical.x > 0 else { return nil }
        let direction = horizontal + SIMD2(vertical.y, -vertical.x)
        guard simd_length_squared(direction) > edge * edge else { return nil }
        let axis = simd_normalize(direction)
        let top = SIMD2(-axis.y, axis.x)
        let offsets: [SIMD2<Double>] = [-axis + top, axis + top, axis - top, -axis - top]

        var planeError = 0.0
        var pixelError = 0.0
        for k in 0..<4 {
            let xy = center + (edge * 0.5) * offsets[k]
            planeError += simd_length_squared(plane[k] - xy)
            let delta = SIMD3(xy.x, xy.y, height) - eye
            let z = simd_dot(delta, forward)
            guard z > 0 else { return nil }
            let proj = SIMD2(
                intrinsics.fx * simd_dot(delta, right) / z + intrinsics.cx,
                intrinsics.fy * simd_dot(delta, -up) / z + intrinsics.cy
            )
            pixelError += simd_length_squared(corners[k] - proj)
        }
        let rms = sqrt(pixelError * 0.25)
        let relativeError = sqrt(planeError * 0.25) / edge
        guard rms.isFinite, rms <= maxRMSEPx, relativeError <= maxRelativePlaneError else { return nil }

        let yaw = atan2(-top.x, top.y) - mount.topYawRad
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

    /// Produces a same-exposure `RobotReference` when GPS pose, unique AprilTag, and local mount agree.
    static func composeReference(
        cameraPose: GpsPoseEstimate?,
        tagOutlines: [FieldOutline],
        intrinsics: CameraIntrinsics?,
        mount: ChassisTagMount?,
        captureUnixUs: Int64?,
        sessionID: UUID?
    ) -> RobotReference? {
        guard let cameraPose, let intrinsics, let mount, let captureUnixUs, let sessionID,
              captureUnixUs > 0, captureUnixUs <= (1 << 53),
              let fit = fit(cameraPose: cameraPose, tagOutlines: tagOutlines, intrinsics: intrinsics, mount: mount)
        else { return nil }
        return RobotReference(
            lockID: sessionID.uuidString.lowercased(),
            tagID: mount.id,
            captureUnixUs: captureUnixUs,
            xM: fit.xM,
            yM: fit.yM,
            headingRad: fit.headingRad,
            confidence: fit.confidence,
            reprojectionRMSEPx: fit.reprojectionRMSEPx
        )
    }
}
