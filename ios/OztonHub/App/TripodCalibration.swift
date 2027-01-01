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

/// Accumulates fresh, calibrated GPS poses over time and locks only once sample
/// count, elapsed span, and Bessel-corrected position/orientation spread stabilize.
/// Uses pure sample statistics (arithmetic mean and orthonormalized mean basis)
/// with no smoothing gains.
struct TripodGPSCalibrator {
    /// Physical tolerances derived relative to `GPSPose.metal` hypothesis separation
    /// (0.12 m translation, dot < 0.996 ≈ 5.1° rotation).
    static let defaultMinSamples = 8
    static let defaultMinSpanSeconds = 0.75
    static let defaultMinSampleIntervalSeconds = 0.05
    static let defaultMaxWindowSeconds = 3.0
    static let defaultMaxSamples = 32
    static let defaultMaxPositionStdM = 0.025
    static let defaultMaxPositionSpreadM = 0.06
    static let defaultMaxAngularStdRad = 0.01
    static let defaultMaxAngularSpreadRad = 1.5 * Double.pi / 180.0
    static let maxAttitudeShiftRad = 1.5 * Double.pi / 180.0

    enum Outcome: Equatable, Sendable {
        case collecting(CalibrationProgress)
        case converged(LockedCameraCalibration)
    }

    let minSamples: Int
    let minSpanSeconds: Double
    let minSampleIntervalSeconds: Double
    let maxWindowSeconds: Double
    let maxSamples: Int
    let maxPositionStdM: Double
    let maxPositionSpreadM: Double
    let maxAngularStdRad: Double
    let maxAngularSpreadRad: Double
    let maxAttitudeShiftRad: Double

    private var samples: [Sample] = []
    private var baselineAttitude: CameraAttitude?
    private var lastExposureUnixUs: Int64?
    private var activeProfile: CameraCaptureProfile?
    private var lastNotice: String?

    init(
        minSamples: Int = TripodGPSCalibrator.defaultMinSamples,
        minSpanSeconds: Double = TripodGPSCalibrator.defaultMinSpanSeconds,
        minSampleIntervalSeconds: Double = TripodGPSCalibrator.defaultMinSampleIntervalSeconds,
        maxWindowSeconds: Double = TripodGPSCalibrator.defaultMaxWindowSeconds,
        maxSamples: Int = TripodGPSCalibrator.defaultMaxSamples,
        maxPositionStdM: Double = TripodGPSCalibrator.defaultMaxPositionStdM,
        maxPositionSpreadM: Double = TripodGPSCalibrator.defaultMaxPositionSpreadM,
        maxAngularStdRad: Double = TripodGPSCalibrator.defaultMaxAngularStdRad,
        maxAngularSpreadRad: Double = TripodGPSCalibrator.defaultMaxAngularSpreadRad,
        maxAttitudeShiftRad: Double = TripodGPSCalibrator.maxAttitudeShiftRad
    ) {
        self.minSamples = max(2, minSamples)
        self.minSpanSeconds = max(0, minSpanSeconds)
        self.minSampleIntervalSeconds = max(0, minSampleIntervalSeconds)
        self.maxWindowSeconds = max(minSpanSeconds, maxWindowSeconds)
        self.maxSamples = max(self.minSamples, maxSamples)
        self.maxPositionStdM = maxPositionStdM
        self.maxPositionSpreadM = maxPositionSpreadM
        self.maxAngularStdRad = maxAngularStdRad
        self.maxAngularSpreadRad = maxAngularSpreadRad
        self.maxAttitudeShiftRad = maxAttitudeShiftRad
    }

    mutating func reset(captureProfile: CameraCaptureProfile? = nil, notice: String? = nil) {
        samples.removeAll(keepingCapacity: true)
        baselineAttitude = nil
        lastExposureUnixUs = nil
        activeProfile = captureProfile
        lastNotice = notice
    }

    mutating func observeAttitude(_ attitude: CameraAttitude) -> CalibrationProgress? {
        guard let baseline = baselineAttitude else {
            baselineAttitude = attitude
            return nil
        }
        let shift = baseline.angle(to: attitude)
        guard shift > maxAttitudeShiftRad else { return nil }
        let angleDeg = shift * 180.0 / .pi
        reset(
            captureProfile: activeProfile,
            notice: String(format: "Camera moved %.1f° — hold steady while recalibrating.", angleDeg)
        )
        baselineAttitude = attitude
        return currentProgress()
    }

    mutating func observe(
        pose: GpsPoseEstimate?,
        orientation: CGImagePropertyOrientation,
        exposureUnixUs: Int64?,
        capturedAt: Date,
        expectedFieldMap: FieldMapIdentity,
        captureProfile: CameraCaptureProfile?,
        attitude: CameraAttitude? = nil,
        lockedAt: Date = Date(),
        id: UUID = UUID()
    ) -> Outcome {
        if let captureProfile, let activeProfile, captureProfile != activeProfile {
            reset(captureProfile: captureProfile, notice: "Camera format changed — restarting calibration.")
        } else if activeProfile == nil {
            activeProfile = captureProfile
        }

        if let attitude, let baseline = baselineAttitude, baseline.angle(to: attitude) > maxAttitudeShiftRad {
            let angleDeg = baseline.angle(to: attitude) * 180.0 / .pi
            reset(
                captureProfile: captureProfile,
                notice: String(format: "Camera moved %.1f° — hold steady while recalibrating.", angleDeg)
            )
            baselineAttitude = attitude
        }

        guard let sample = Self.validateSample(
            pose: pose,
            orientation: orientation,
            exposureUnixUs: exposureUnixUs,
            capturedAt: capturedAt,
            expectedFieldMap: expectedFieldMap,
            attitude: attitude
        ) else {
            return .collecting(currentProgress())
        }

        if let lastExposureUnixUs, sample.exposureUnixUs <= lastExposureUnixUs {
            return .collecting(currentProgress())
        }

        if let first = samples.first {
            if let changeNotice = Self.configurationChangeNotice(from: first, to: sample) {
                reset(captureProfile: captureProfile, notice: changeNotice)
            }
        }

        if let latest = samples.last {
            let dt = Double(sample.exposureUnixUs - latest.exposureUnixUs) / 1_000_000.0
            if dt < minSampleIntervalSeconds {
                return .collecting(currentProgress())
            }
        }

        if let stats = Self.computeStats(for: samples) {
            let center = SIMD3(sample.pose.xM, sample.pose.yM, sample.pose.zM)
            let posJump = simd_length(center - stats.center)
            let fwdJump = Self.angleBetween(simd_normalize(sample.pose.forwardVector), stats.forward)
            let upJump = Self.angleBetween(simd_normalize(sample.pose.upVector), stats.up)
            if posJump > maxPositionSpreadM || max(fwdJump, upJump) > maxAngularSpreadRad {
                reset(captureProfile: captureProfile, notice: "Pose shifted — hold steady while recalibrating.")
            }
        }

        if baselineAttitude == nil {
            baselineAttitude = sample.attitude
        }
        samples.append(sample)
        lastExposureUnixUs = sample.exposureUnixUs
        trimWindow()

        if samples.count >= 2 {
            lastNotice = nil
        }

        guard let stats = Self.computeStats(for: samples) else {
            return .collecting(currentProgress())
        }

        let maxRMSE = stats.stripIDs.count >= 2 ? 2.5 : 1.5
        let converged = samples.count >= minSamples
            && stats.spanSeconds >= minSpanSeconds
            && stats.positionStdM <= maxPositionStdM
            && stats.maxPositionDeviationM <= maxPositionSpreadM
            && stats.angularStdRad <= maxAngularStdRad
            && stats.maxAngularDeviationRad <= maxAngularSpreadRad
            && stats.meanRMSEPx <= maxRMSE
            && stats.center.z > 0 && stats.center.z <= 5.0
            && (stats.forward.x * stats.forward.x + stats.forward.y * stats.forward.y) >= 1e-4

        if converged {
            let lockedPose = GpsPoseEstimate(
                xM: stats.center.x,
                yM: stats.center.y,
                zM: stats.center.z,
                headingRad: stats.headingRad,
                reprojectionRMSEPx: stats.meanRMSEPx,
                inlierRatio: stats.meanInlierRatio,
                pointCount: stats.pointCount,
                stripIDs: stats.stripIDs,
                intrinsicsSource: stats.intrinsics.source,
                forwardVector: stats.forward,
                upVector: stats.up,
                intrinsics: stats.intrinsics,
                fieldMap: expectedFieldMap
            )
            let lock = LockedCameraCalibration(
                id: id,
                lockedAt: lockedAt,
                pose: lockedPose,
                intrinsics: stats.intrinsics,
                orientation: sample.orientation,
                fieldMap: expectedFieldMap,
                sampleCount: samples.count,
                spanSeconds: stats.spanSeconds,
                positionStdM: stats.positionStdM,
                angularStdRad: stats.angularStdRad,
                maxPositionDeviationM: stats.maxPositionDeviationM,
                maxAngularDeviationRad: stats.maxAngularDeviationRad,
                captureProfile: captureProfile
            )
            return .converged(lock)
        }

        return .collecting(CalibrationProgress(
            sampleCount: samples.count,
            requiredSamples: minSamples,
            spanSeconds: stats.spanSeconds,
            requiredSpanSeconds: minSpanSeconds,
            positionStdM: samples.count >= 2 ? stats.positionStdM : nil,
            angularStdRad: samples.count >= 2 ? stats.angularStdRad : nil,
            captureProfile: activeProfile,
            notice: lastNotice
        ))
    }

    func currentProgress() -> CalibrationProgress {
        let stats = Self.computeStats(for: samples)
        return CalibrationProgress(
            sampleCount: samples.count,
            requiredSamples: minSamples,
            spanSeconds: stats?.spanSeconds ?? 0,
            requiredSpanSeconds: minSpanSeconds,
            positionStdM: samples.count >= 2 ? stats?.positionStdM : nil,
            angularStdRad: samples.count >= 2 ? stats?.angularStdRad : nil,
            captureProfile: activeProfile,
            notice: lastNotice
        )
    }

    private mutating func trimWindow() {
        guard let latest = samples.last else { return }
        let maxSpanUs = Int64((maxWindowSeconds * 1_000_000.0).rounded())
        while let oldest = samples.first, samples.count > maxSamples || latest.exposureUnixUs - oldest.exposureUnixUs > maxSpanUs {
            samples.removeFirst()
        }
    }
}

extension TripodGPSCalibrator {
    struct Sample {
        let exposureUnixUs: Int64
        let capturedAt: Date
        let pose: GpsPoseEstimate
        let intrinsics: CameraIntrinsics
        let orientation: CGImagePropertyOrientation
        let fieldMap: FieldMapIdentity
        let attitude: CameraAttitude?
    }

    struct WindowStats {
        let center: SIMD3<Double>
        let forward: SIMD3<Double>
        let up: SIMD3<Double>
        let headingRad: Double
        let intrinsics: CameraIntrinsics
        let meanRMSEPx: Double
        let meanInlierRatio: Double
        let pointCount: Int
        let stripIDs: [Int]
        let positionStdM: Double
        let angularStdRad: Double
        let maxPositionDeviationM: Double
        let maxAngularDeviationRad: Double
        let spanSeconds: Double
    }

    static func validateSample(
        pose: GpsPoseEstimate?,
        orientation: CGImagePropertyOrientation,
        exposureUnixUs: Int64?,
        capturedAt: Date,
        expectedFieldMap: FieldMapIdentity,
        attitude: CameraAttitude?
    ) -> Sample? {
        guard let pose,
              let exposureUnixUs,
              (1...(1 << 53)).contains(exposureUnixUs),
              pose.intrinsicsSource == .captureDevice || pose.intrinsicsSource == .manual,
              pose.fieldMap == expectedFieldMap,
              let intrinsics = pose.intrinsics,
              intrinsics.isValid,
              [pose.xM, pose.yM, pose.zM, pose.headingRad, pose.reprojectionRMSEPx, pose.inlierRatio].allSatisfy(\.isFinite),
              pose.zM > 0, pose.zM <= 5.0,
              pose.reprojectionRMSEPx >= 0,
              pose.pointCount >= 4
        else { return nil }

        let forwardLen = simd_length(pose.forwardVector)
        let upLen = simd_length(pose.upVector)
        guard forwardLen.isFinite, upLen.isFinite,
              (0.9...1.1).contains(forwardLen),
              (0.9...1.1).contains(upLen)
        else { return nil }
        let forward = pose.forwardVector / forwardLen
        let up = pose.upVector / upLen
        guard abs(simd_dot(forward, up)) < 0.05,
              (forward.x * forward.x + forward.y * forward.y) >= 1e-4
        else { return nil }

        return Sample(
            exposureUnixUs: exposureUnixUs,
            capturedAt: capturedAt,
            pose: pose,
            intrinsics: intrinsics,
            orientation: orientation,
            fieldMap: expectedFieldMap,
            attitude: attitude
        )
    }

    static func configurationChangeNotice(from first: Sample, to next: Sample) -> String? {
        if first.fieldMap != next.fieldMap {
            return "Field map changed — restarting calibration."
        }
        if first.orientation != next.orientation {
            return "Orientation changed — restarting calibration."
        }
        if first.intrinsics.width != next.intrinsics.width || first.intrinsics.height != next.intrinsics.height {
            return "Resolution changed — restarting calibration."
        }
        if !LockedCameraCalibration.intrinsicsMatch(locked: first.intrinsics, current: next.intrinsics) {
            return "Lens intrinsics changed — restarting calibration."
        }
        return nil
    }

    static func computeStats(for samples: [Sample]) -> WindowStats? {
        guard let first = samples.first, let last = samples.last else { return nil }
        let n = Double(samples.count)
        var sumCenter = SIMD3<Double>.zero
        var sumForward = SIMD3<Double>.zero
        var sumUp = SIMD3<Double>.zero
        var sumFx = 0.0
        var sumFy = 0.0
        var sumCx = 0.0
        var sumCy = 0.0
        var sumRMSE = 0.0
        var sumInlier = 0.0
        var sumPoints = 0.0
        var stripSet = Set<Int>()

        for sample in samples {
            sumCenter += SIMD3(sample.pose.xM, sample.pose.yM, sample.pose.zM)
            sumForward += simd_normalize(sample.pose.forwardVector)
            sumUp += simd_normalize(sample.pose.upVector)
            sumFx += sample.intrinsics.fx
            sumFy += sample.intrinsics.fy
            sumCx += sample.intrinsics.cx
            sumCy += sample.intrinsics.cy
            sumRMSE += sample.pose.reprojectionRMSEPx
            sumInlier += sample.pose.inlierRatio
            sumPoints += Double(sample.pose.pointCount)
            stripSet.formUnion(sample.pose.stripIDs)
        }

        let meanCenter = sumCenter / n
        let forwardLen = simd_length(sumForward)
        guard forwardLen.isFinite, forwardLen > 1e-6 else { return nil }
        let meanForward = sumForward / forwardLen
        let upOrtho = sumUp - simd_dot(sumUp, meanForward) * meanForward
        let upLen = simd_length(upOrtho)
        guard upLen.isFinite, upLen > 1e-6 else { return nil }
        let meanUp = upOrtho / upLen

        var posSqSum = 0.0
        var angSqSum = 0.0
        var maxPosDev = 0.0
        var maxAngDev = 0.0
        for sample in samples {
            let center = SIMD3(sample.pose.xM, sample.pose.yM, sample.pose.zM)
            let dPos = simd_length(center - meanCenter)
            let dFwd = angleBetween(simd_normalize(sample.pose.forwardVector), meanForward)
            let dUp = angleBetween(simd_normalize(sample.pose.upVector), meanUp)
            let dAng = max(dFwd, dUp)
            posSqSum += dPos * dPos
            angSqSum += dAng * dAng
            maxPosDev = max(maxPosDev, dPos)
            maxAngDev = max(maxAngDev, dAng)
        }

        let denom = max(1.0, n - 1.0)
        let posStd = samples.count >= 2 ? sqrt(posSqSum / denom) : 0.0
        let angStd = samples.count >= 2 ? sqrt(angSqSum / denom) : 0.0
        let meanIntrinsics = CameraIntrinsics(
            fx: sumFx / n,
            fy: sumFy / n,
            cx: sumCx / n,
            cy: sumCy / n,
            width: first.intrinsics.width,
            height: first.intrinsics.height,
            source: first.intrinsics.source
        )
        let spanSeconds = Double(max(0, last.exposureUnixUs - first.exposureUnixUs)) / 1_000_000.0
        return WindowStats(
            center: meanCenter,
            forward: meanForward,
            up: meanUp,
            headingRad: atan2(-meanForward.x, meanForward.y),
            intrinsics: meanIntrinsics,
            meanRMSEPx: sumRMSE / n,
            meanInlierRatio: sumInlier / n,
            pointCount: max(4, Int((sumPoints / n).rounded())),
            stripIDs: stripSet.sorted(),
            positionStdM: posStd,
            angularStdRad: angStd,
            maxPositionDeviationM: maxPosDev,
            maxAngularDeviationRad: maxAngDev,
            spanSeconds: spanSeconds
        )
    }

    static func angleBetween(_ a: SIMD3<Double>, _ b: SIMD3<Double>) -> Double {
        acos(min(max(simd_dot(a, b), -1.0), 1.0))
    }
}
