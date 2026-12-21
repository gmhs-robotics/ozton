import Foundation
import ImageIO
import simd

/// Confined to the camera analysis queue. Stationary checks select an unchanged GPS pose
/// as the anchor. They never filter the raw scanner or average robot measurements.
struct TripodTracker {
    private var request: TripodRequest?
    private(set) var anchor: TripodAnchor?
    private var pending: (pose: GpsPoseEstimate, since: Int64)?
    private var lastCaptureUs: Int64?
    private var invalidated = false
    private var anchorOrientation: CGImagePropertyOrientation?

    mutating func setRequest(_ request: TripodRequest?) {
        guard request != self.request else { return }
        self = Self()
        self.request = request
    }

    mutating func observe(
        analysis: FieldAnalysis, intrinsics: CameraIntrinsics?, orientation: CGImagePropertyOrientation,
        captureUnixUs: Int64?
    ) -> TripodFrameState {
        guard let request else { return .inactive }
        if invalidated { return .invalidated(request.id) }
        if let anchorOrientation, anchorOrientation != orientation { return invalidate(request.id) }

        if let locked = anchor?.pose.intrinsics, let current = intrinsics, current.isValid,
           !sameCalibration(locked, current) {
            return invalidate(request.id)
        }

        // A repeated, out-of-order or missing exposure cannot verify a lock.
        guard let captureUnixUs, captureUnixUs > 0, captureUnixUs > (lastCaptureUs ?? 0) else {
            pending = nil
            return anchor == nil ? .acquiring(request.id) : .unverified(request.id)
        }
        let gap = lastCaptureUs.map { captureUnixUs - $0 }
        lastCaptureUs = captureUnixUs

        guard let pose = analysis.pose, trustworthy(pose) else {
            pending = nil
            return anchor == nil ? .acquiring(request.id) : .unverified(request.id)
        }

        if let anchor {
            if pose.fieldMap != anchor.pose.fieldMap || moved(pose, from: anchor.pose, meters: 0.06, degrees: 3) {
                return invalidate(request.id)
            }
            guard !moved(pose, from: anchor.pose, meters: 0.025, degrees: 1.5) else {
                return .unverified(request.id)
            }
            // The GPU fit uses the previous frame's immutable anchor and this frame's corners.
            let reference = analysis.robotFit.map {
                RobotReference(
                    lockID: request.id.uuidString.lowercased(), tagID: request.mount.id,
                    captureUnixUs: captureUnixUs, xM: $0.xM, yM: $0.yM,
                    headingRad: $0.headingRad, confidence: $0.confidence,
                    reprojectionRMSEPx: $0.reprojectionRMSEPx
                )
            }
            return .verified(request.id, reference)
        }

        // Require continuous evidence against a fixed candidate over half a second.
        if let pending, let gap, gap <= 150_000,
           let previousK = pending.pose.intrinsics, let currentK = pose.intrinsics,
           sameCalibration(previousK, currentK),
           pending.pose.fieldMap == pose.fieldMap,
           !moved(pose, from: pending.pose, meters: 0.025, degrees: 1.5) {
            if captureUnixUs - pending.since >= 500_000 {
                anchor = TripodAnchor(request: request, pose: pose)
                anchorOrientation = orientation
                self.pending = nil
                return .verified(request.id, nil)
            }
        } else {
            pending = (pose, captureUnixUs)
        }
        return .acquiring(request.id)
    }

    private mutating func invalidate(_ id: UUID) -> TripodFrameState {
        invalidated = true
        anchor = nil
        pending = nil
        return .invalidated(id)
    }

    private func trustworthy(_ pose: GpsPoseEstimate) -> Bool {
        pose.intrinsicsSource == .captureDevice && pose.intrinsics?.isValid == true &&
        pose.fieldMap != nil && pose.isMultiWall && pose.inlierRatio >= 0.75 &&
        pose.reprojectionRMSEPx <= 1.5
    }

    private func sameCalibration(_ a: CameraIntrinsics, _ b: CameraIntrinsics) -> Bool {
        a.width == b.width && a.height == b.height &&
        abs(a.fx - b.fx) <= 0.005 * a.fx && abs(a.fy - b.fy) <= 0.005 * a.fy &&
        abs(a.cx - b.cx) <= 2 && abs(a.cy - b.cy) <= 2
    }

    private func moved(_ pose: GpsPoseEstimate, from anchor: GpsPoseEstimate,
                       meters: Double, degrees: Double) -> Bool {
        let offset = SIMD3(pose.xM - anchor.xM, pose.yM - anchor.yM, pose.zM - anchor.zM)
        let alignment = cos(degrees * .pi / 180)
        return simd_length_squared(offset) > meters * meters ||
            simd_dot(pose.forwardVector, anchor.forwardVector) < alignment ||
            simd_dot(pose.upVector, anchor.upVector) < alignment
    }
}
