import Foundation
import ImageIO
import simd

/// Selects whether the vision pipeline runs live GPS localization or locked-pose AprilTag tracking.
enum FieldVisionMode: Equatable, Sendable {
    case gps
    case lockedTagTracking(
        calibrationID: UUID,
        pose: GpsPoseEstimate,
        fieldMap: FieldMapIdentity,
        orientation: CGImagePropertyOrientation,
        intrinsics: CameraIntrinsics
    )

    var calibrationID: UUID? {
        switch self {
        case .gps: nil
        case .lockedTagTracking(let id, _, _, _, _): id
        }
    }
}

/// Reason a tripod GPS lock was invalidated and cleared.
enum CalibrationInvalidationReason: Equatable, Sendable {
    case cameraMoved(angleDeg: Double)
    case cameraFormatChanged
    case orientationChanged
    case intrinsicsChanged
    case intrinsicsUnavailable
    case fieldMapChanged
    case captureInterrupted
    case captureStopped
    case appBackgrounded

    var message: String {
        switch self {
        case .cameraMoved(let angleDeg):
            String(format: "Camera moved %.1f° — locked pose cleared. Re-scan to lock the new position.", angleDeg)
        case .cameraFormatChanged:
            "Camera resolution or format changed — locked pose cleared. Re-scan at the selected resolution."
        case .orientationChanged:
            "Camera orientation changed — locked pose cleared. Re-scan to lock the new orientation."
        case .intrinsicsChanged:
            "Camera lens intrinsics changed — locked pose cleared. Re-scan to recalibrate."
        case .intrinsicsUnavailable:
            "Camera intrinsics became unavailable — locked pose cleared. Re-scan once calibration returns."
        case .fieldMapChanged:
            "Field map changed — locked pose cleared. Re-scan to lock against the active field."
        case .captureInterrupted:
            "Camera capture was interrupted — locked pose cleared. Re-scan to continue."
        case .captureStopped:
            "Camera preview stopped — locked pose cleared."
        case .appBackgrounded:
            "App left the foreground — locked pose cleared."
        }
    }
}

/// Live summary emitted while one-time tripod GPS calibration collects samples.
struct CalibrationProgress: Equatable, Sendable {
    let sampleCount: Int
    let requiredSamples: Int
    let spanSeconds: Double
    let requiredSpanSeconds: Double
    let positionStdM: Double?
    let angularStdRad: Double?
    let captureProfile: CameraCaptureProfile?
    let notice: String?

    var fraction: Double {
        let countProgress = requiredSamples > 0 ? Double(sampleCount) / Double(requiredSamples) : 1.0
        let spanProgress = requiredSpanSeconds > 0 ? spanSeconds / requiredSpanSeconds : 1.0
        return min(max(min(countProgress, spanProgress), 0.0), 1.0)
    }

    static func initial(
        captureProfile: CameraCaptureProfile?,
        requiredSamples: Int = TripodGPSCalibrator.defaultMinSamples,
        requiredSpanSeconds: Double = TripodGPSCalibrator.defaultMinSpanSeconds,
        notice: String? = nil
    ) -> Self {
        Self(
            sampleCount: 0,
            requiredSamples: requiredSamples,
            spanSeconds: 0,
            requiredSpanSeconds: requiredSpanSeconds,
            positionStdM: nil,
            angularStdRad: nil,
            captureProfile: captureProfile,
            notice: notice
        )
    }
}

/// Immutable converged camera calibration locked for tripod AprilTag tracking.
struct LockedCameraCalibration: Equatable, Sendable {
    let id: UUID
    let lockedAt: Date
    let pose: GpsPoseEstimate
    let intrinsics: CameraIntrinsics
    let orientation: CGImagePropertyOrientation
    let fieldMap: FieldMapIdentity
    let sampleCount: Int
    let spanSeconds: Double
    let positionStdM: Double
    let angularStdRad: Double
    let maxPositionDeviationM: Double
    let maxAngularDeviationRad: Double
    let captureProfile: CameraCaptureProfile?

    var visionMode: FieldVisionMode {
        .lockedTagTracking(
            calibrationID: id,
            pose: pose,
            fieldMap: fieldMap,
            orientation: orientation,
            intrinsics: intrinsics
        )
    }

    /// Validates an incoming frame's camera configuration against this locked calibration.
    func validate(
        frameWidth: Int,
        frameHeight: Int,
        orientation: CGImagePropertyOrientation,
        intrinsics: CameraIntrinsics?,
        fieldMap: FieldMapIdentity?
    ) -> CalibrationInvalidationReason? {
        if let fieldMap, fieldMap != self.fieldMap {
            return .fieldMapChanged
        }
        if orientation != self.orientation {
            return .orientationChanged
        }
        if frameWidth != self.intrinsics.width || frameHeight != self.intrinsics.height {
            return .cameraFormatChanged
        }
        guard let intrinsics, intrinsics.isValid else {
            return .intrinsicsUnavailable
        }
        if intrinsics.width != self.intrinsics.width || intrinsics.height != self.intrinsics.height {
            return .cameraFormatChanged
        }
        if !Self.intrinsicsMatch(locked: self.intrinsics, current: intrinsics) {
            return .intrinsicsChanged
        }
        return nil
    }

    /// Allows minor live autofocus breathing while rejecting lens, zoom, or resolution changes.
    static func intrinsicsMatch(locked: CameraIntrinsics, current: CameraIntrinsics) -> Bool {
        guard locked.width == current.width,
              locked.height == current.height,
              locked.source == current.source,
              current.isValid
        else { return false }
        let fxRel = abs(current.fx - locked.fx) / max(locked.fx, 1.0)
        let fyRel = abs(current.fy - locked.fy) / max(locked.fy, 1.0)
        let maxPrincipalShiftPx = max(8.0, 0.01 * Double(max(locked.width, locked.height)))
        let cxDiff = abs(current.cx - locked.cx)
        let cyDiff = abs(current.cy - locked.cy)
        return fxRel <= 0.02 && fyRel <= 0.02 && cxDiff <= maxPrincipalShiftPx && cyDiff <= maxPrincipalShiftPx
    }
}

/// Explicit state machine for the tripod GPS-lock -> AprilTag-tracking workflow.
enum TripodCalibrationState: Equatable, Sendable {
    case idle
    case calibrating(CalibrationProgress)
    case locked(LockedCameraCalibration)
    case invalidated(CalibrationInvalidationReason)
}
