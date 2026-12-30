import Foundation
import ImageIO
import simd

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
        if let captureProfile {
            if let activeProfile, captureProfile.width != activeProfile.width
                || captureProfile.height != activeProfile.height
                || captureProfile.pixelFormat != activeProfile.pixelFormat
                || captureProfile.requestedFPS != activeProfile.requestedFPS {
                reset(captureProfile: captureProfile, notice: "Camera format changed — restarting calibration.")
            }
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
