import Foundation
import simd

/// Accepts a visual pose only when it agrees with recent handheld motion or when
/// a new run of independent exposures agrees. The One Euro filter reduces pose
/// jitter at rest and increases its bandwidth during motion.
struct CameraPoseTracker {
    // The pose solver treats solutions 12 cm or about 5° apart as distinct.
    // Add a handheld motion allowance for the time between observations.
    private static let positionTolerance = 0.12
    private static let angleTolerance = 5.0 * Double.pi / 180
    private static let translationRate = 2.0 // m/s
    private static let rotationRate = 2 * Double.pi // rad/s
    private static let maximumGap = 0.15
    private static let acquisitionTime = 0.06

    private struct Measurement {
        let pose: GpsPoseEstimate
        let time: UInt64
        let position: SIMD3<Double>
        let rotation: simd_quatd

        init(_ pose: GpsPoseEstimate, time: UInt64) {
            self.pose = pose
            self.time = time
            position = SIMD3(pose.xM, pose.yM, pose.zM)
            let forward = simd_normalize(pose.forwardVector)
            let right = simd_normalize(simd_cross(forward, pose.upVector))
            let up = simd_cross(right, forward)
            rotation = simd_quatd(simd_double3x3(columns: (right, forward, up)))
        }

        func interval(since previous: Measurement) -> Double {
            Double(time - previous.time) / 1_000_000
        }

        func agrees(with previous: Measurement) -> Bool {
            let dt = interval(since: previous)
            let translation = simd_distance(position, previous.position)
            let alignment = min(1, abs(simd_dot(rotation.vector, previous.rotation.vector)))
            return dt <= CameraPoseTracker.maximumGap &&
                translation <= CameraPoseTracker.positionTolerance + CameraPoseTracker.translationRate * dt &&
                2 * acos(alignment) <= CameraPoseTracker.angleTolerance + CameraPoseTracker.rotationRate * dt
        }
    }

    private struct Acquisition {
        let began: UInt64
        var latest: Measurement
        var count = 1
    }

    private struct Filter {
        var latest: Measurement
        var position: SIMD3<Double>
        var rotation: simd_quatd
        var velocity: SIMD3<Double> = .zero
        var angularVelocity: SIMD3<Double> = .zero

        init(_ measurement: Measurement) {
            latest = measurement
            position = measurement.position
            rotation = measurement.rotation
        }

        mutating func update(_ measurement: Measurement) {
            let dt = measurement.interval(since: latest)
            let derivativeWeight = Self.weight(cutoff: 1, dt: dt)
            velocity += derivativeWeight * ((measurement.position - latest.position) / dt - velocity)

            let delta = measurement.rotation * latest.rotation.inverse
            let axis = delta.real < 0 ? -delta.imag : delta.imag
            let sinus = simd_length(axis)
            let turn = sinus > Double.ulpOfOne
                ? (2 * atan2(sinus, abs(delta.real)) / sinus) * axis : .zero
            angularVelocity += derivativeWeight * (turn / dt - angularVelocity)

            // Cutoffs in Hz, adapting to speed in m/s and angular speed in rad/s.
            position += Self.weight(cutoff: 1.5 + 3 * simd_length(velocity), dt: dt) *
                (measurement.position - position)
            rotation = simd_slerp(
                rotation, measurement.rotation,
                Self.weight(cutoff: 1.5 + 1.5 * simd_length(angularVelocity), dt: dt)
            )
            latest = measurement
        }

        var estimate: GpsPoseEstimate {
            let sample = latest.pose
            let forward = rotation.act(SIMD3(0, 1, 0))
            let up = rotation.act(SIMD3(0, 0, 1))
            return GpsPoseEstimate(
                xM: position.x, yM: position.y, zM: position.z, headingRad: atan2(-forward.x, forward.y),
                reprojectionRMSEPx: sample.reprojectionRMSEPx, inlierRatio: sample.inlierRatio,
                pointCount: sample.pointCount, stripIDs: sample.stripIDs, intrinsicsSource: sample.intrinsicsSource,
                forwardVector: forward, upVector: up, intrinsics: sample.intrinsics, fieldMap: sample.fieldMap
            )
        }

        private static func weight(cutoff: Double, dt: Double) -> Double {
            let step = 2 * Double.pi * cutoff * dt
            return step / (1 + step)
        }
    }

    private var filter: Filter?
    private var pending: Acquisition?
    private var lastCapture: UInt64?

    mutating func observe(_ pose: GpsPoseEstimate?, at time: UInt64) -> GpsPoseEstimate? {
        guard lastCapture.map({ time > $0 }) ?? true else { return nil }
        lastCapture = time
        guard let pose else { return nil }
        let measurement = Measurement(pose, time: time)
        if let previous = filter?.latest ?? pending?.latest,
           previous.pose.fieldMap != pose.fieldMap {
            filter = nil
            pending = nil
        }
        if var active = filter, measurement.agrees(with: active.latest) {
            active.update(measurement)
            filter = active
            pending = nil
            return active.estimate
        }

        guard var acquisition = pending, measurement.agrees(with: acquisition.latest) else {
            pending = Acquisition(began: time, latest: measurement)
            return nil
        }
        acquisition.latest = measurement
        acquisition.count += 1
        guard acquisition.count >= 3,
              Double(time - acquisition.began) / 1_000_000 >= Self.acquisitionTime else {
            pending = acquisition
            return nil
        }

        // Reacquisition starts a new filter instead of interpolating across a
        // position or orientation that tracking could not observe.
        filter = Filter(measurement)
        pending = nil
        return measurement.pose
    }
}
