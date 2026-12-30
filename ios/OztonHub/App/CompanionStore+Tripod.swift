import Foundation
import ImageIO

/// Manages the tripod Scan & Lock GPS -> locked AprilTag tracking workflow on `CompanionStore`.
@MainActor
extension CompanionStore {
    var isTripodTrackingLocked: Bool {
        if case .locked = tripodState { return true }
        return false
    }

    var isTripodCalibrating: Bool {
        if case .calibrating = tripodState { return true }
        return false
    }

    var tripodCalibrationID: UUID? {
        if case .locked(let lock) = tripodState { return lock.id }
        return nil
    }

    var lockedCameraCalibration: LockedCameraCalibration? {
        if case .locked(let lock) = tripodState { return lock }
        return nil
    }

    /// Effective AprilTag detection state without mutating the user's persisted standby toggle.
    var effectiveDetectRobotTags: Bool {
        switch tripodState {
        case .calibrating: false
        case .locked: true
        case .idle, .invalidated: detectRobotTags
        }
    }

    var isCameraMotionAvailable: Bool {
        motionMonitor.isAvailable
    }

    /// Starts (or restarts) one-time tripod GPS calibration at the active camera resolution.
    func startTripodCalibration() async {
        guard isSceneActive else { return }
        if !isPreviewing {
            await startCameraPreview()
        }
        guard isPreviewing, isSceneActive else { return }
        beginTripodCalibrationSession()
    }

    /// Synchronous entry point for starting/re-scanning a tripod GPS calibration session.
    func beginTripodCalibrationSession() {
        let wasRescan: Bool
        switch tripodState {
        case .locked, .invalidated: wasRescan = true
        case .idle, .calibrating: wasRescan = false
        }
        stopStreamingToHub()
        resetReferenceGate()
        resetSendPoseState()
        tripodSessionGeneration &+= 1
        let generation = tripodSessionGeneration
        tripodCalibrator.reset(captureProfile: captureProfile)
        lockedAttitudeBaseline = nil
        captureService.setVisionMode(.gps)
        captureService.setDetectRobotTags(false)
        clearTransientFrameState()
        updateTripodState(.calibrating(tripodCalibrator.currentProgress()))
        motionMonitor.stop()
        motionMonitor.start { [weak self] attitude in
            self?.handleTripodAttitude(attitude, generation: generation)
        }
        recordTripodDiagnostic(
            .info,
            wasRescan ? "Tripod calibration re-scan started" : "Tripod GPS calibration started"
        )
    }

    /// Cancels an active calibration and returns to live GPS preview with the user's tag setting.
    func cancelTripodCalibration() {
        guard case .calibrating = tripodState else { return }
        motionMonitor.stop()
        tripodSessionGeneration &+= 1
        tripodCalibrator.reset()
        lockedAttitudeBaseline = nil
        updateTripodState(.idle)
        captureService.setVisionMode(.gps)
        captureService.setDetectRobotTags(detectRobotTags)
        syncRobotTagSessionForCurrentState()
        clearTransientFrameState()
        recordTripodDiagnostic(.info, "Tripod GPS calibration cancelled")
    }

    /// Clears any active calibration/lock, stops streaming and discards pending poses.
    func invalidateTripodCalibration(_ reason: CalibrationInvalidationReason) {
        switch tripodState {
        case .calibrating, .locked:
            break
        case .idle, .invalidated:
            return
        }
        motionMonitor.stop()
        tripodSessionGeneration &+= 1
        tripodCalibrator.reset()
        lockedAttitudeBaseline = nil
        stopStreamingToHub(reason: reason.message)
        resetReferenceGate()
        resetSendPoseState()
        updateTripodState(.invalidated(reason))
        captureService.setVisionMode(.gps)
        captureService.setDetectRobotTags(detectRobotTags)
        rotateRobotTagSessionForTripodChange()
        clearTransientFrameState()
        recordTripodDiagnostic(.warning, "Tripod calibration invalidated (\(reason.message))")
    }

    /// Resets tripod state silently when the user exits Field scan normally.
    func resetTripodStateOnExit() {
        motionMonitor.stop()
        tripodSessionGeneration &+= 1
        tripodCalibrator.reset()
        lockedAttitudeBaseline = nil
        updateTripodState(.idle)
        captureService.setVisionMode(.gps)
        captureService.setDetectRobotTags(detectRobotTags)
    }

    /// Routes an incoming camera frame through calibration, lock validation, and optional live upload.
    func processIncomingCameraFrame(_ frame: LiveCameraFrame) {
        switch tripodState {
        case .locked(let lock):
            guard frame.calibrationID == lock.id else { return }
            if let reason = lock.validate(
                frameWidth: frame.metrics.frameWidth,
                frameHeight: frame.metrics.frameHeight,
                orientation: frame.metrics.orientation,
                intrinsics: frame.metrics.intrinsics,
                fieldMap: fieldGeometry.identity
            ) {
                if reason == .intrinsicsUnavailable {
                    // Single missing intrinsics attachment: drop pose/overlay without unlocking prematurely.
                    applyLiveFrame(frame, updateOverlay: false)
                    return
                }
                invalidateTripodCalibration(reason)
                return
            }
        case .idle, .calibrating, .invalidated:
            guard frame.calibrationID == nil else { return }
        }

        applyLiveFrame(frame, updateOverlay: true)

        if case .calibrating = tripodState {
            let outcome = tripodCalibrator.observe(
                pose: frame.analysis.pose,
                orientation: frame.metrics.orientation,
                exposureUnixUs: frame.exposureUnixUs,
                capturedAt: frame.capturedAt,
                expectedFieldMap: fieldGeometry.identity,
                captureProfile: captureProfile,
                attitude: motionMonitor.currentAttitude,
                lockedAt: Date()
            )
            switch outcome {
            case .collecting(let progress):
                updateTripodState(.calibrating(progress))
            case .converged(let locked):
                completeTripodCalibration(with: locked)
            }
            return
        }

        recordFrameDiagnosticsIfEnabled(frame)

        if case .invalidated = tripodState { return }
        submitLiveFrameIfPublishing(frame)
    }

    func handleTripodCaptureFormatChanged(profile: CameraCaptureProfile?, reconfigured: Bool) {
        guard reconfigured else { return }
        switch tripodState {
        case .locked:
            invalidateTripodCalibration(.cameraFormatChanged)
        case .calibrating:
            tripodCalibrator.reset(captureProfile: profile, notice: "Camera format changed — restarting calibration.")
            updateTripodState(.calibrating(tripodCalibrator.currentProgress()))
        case .idle, .invalidated:
            break
        }
    }

    func handleTripodOrientationChanged(_ orientation: CGImagePropertyOrientation) {
        switch tripodState {
        case .locked(let lock) where lock.orientation != orientation:
            invalidateTripodCalibration(.orientationChanged)
        case .calibrating:
            tripodCalibrator.reset(captureProfile: captureProfile, notice: "Orientation changed — restarting calibration.")
            updateTripodState(.calibrating(tripodCalibrator.currentProgress()))
        default:
            break
        }
    }

    private func completeTripodCalibration(with locked: LockedCameraCalibration) {
        updateTripodState(.locked(locked))
        lockedAttitudeBaseline = motionMonitor.currentAttitude
        clearTransientFrameState()
        captureService.setDetectRobotTags(true)
        captureService.setVisionMode(locked.visionMode)
        rotateRobotTagSessionForTripodChange()
        recordTripodDiagnostic(
            .info,
            String(
                format: "Tripod GPS pose locked (%d samples, std %.1f cm, %.2f deg)",
                locked.sampleCount,
                locked.positionStdM * 100.0,
                locked.angularStdRad * 180.0 / .pi
            )
        )
        startPoseStreamIfConnected()
    }

    private func handleTripodAttitude(_ attitude: CameraAttitude, generation: UInt64) {
        guard tripodSessionGeneration == generation else { return }
        switch tripodState {
        case .calibrating:
            if let progress = tripodCalibrator.observeAttitude(attitude) {
                updateTripodState(.calibrating(progress))
            }
        case .locked:
            guard let baseline = lockedAttitudeBaseline else {
                lockedAttitudeBaseline = attitude
                return
            }
            let shift = baseline.angle(to: attitude)
            if shift > TripodGPSCalibrator.maxAttitudeShiftRad {
                invalidateTripodCalibration(.cameraMoved(angleDeg: shift * 180.0 / .pi))
            }
        case .idle, .invalidated:
            break
        }
    }
}
