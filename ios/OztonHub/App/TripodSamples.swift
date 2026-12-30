import Foundation
import ImageIO
import simd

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
