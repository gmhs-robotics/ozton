import CoreMotion
import Foundation
import simd

/// Device attitude sample represented as a unit quaternion for shortest-angle motion checks.
struct CameraAttitude: Equatable, Sendable {
    let quaternion: simd_quatd

    init?(quaternion: simd_quatd) {
        let len = simd_length(quaternion.vector)
        guard len.isFinite, len > 1e-6 else { return nil }
        self.quaternion = simd_quatd(vector: quaternion.vector / len)
    }

    init?(cmQuaternion: CMQuaternion) {
        self.init(quaternion: simd_quatd(
            ix: cmQuaternion.x,
            iy: cmQuaternion.y,
            iz: cmQuaternion.z,
            r: cmQuaternion.w
        ))
    }

    /// Shortest rotation angle in radians between two attitudes.
    func angle(to other: CameraAttitude) -> Double {
        let dot = abs(simd_dot(quaternion.vector, other.quaternion.vector))
        return 2.0 * acos(min(max(dot, 0.0), 1.0))
    }
}

/// Abstracts device attitude monitoring so tripod movement invalidation is testable without hardware.
@MainActor
protocol CameraMotionMonitoring: AnyObject {
    var isAvailable: Bool { get }
    var currentAttitude: CameraAttitude? { get }
    func start(onAttitude: @escaping @MainActor (CameraAttitude) -> Void)
    func stop()
}

/// Uses CoreMotion gyro-fused attitude without a magnetometer so field magnets do not disturb it.
@MainActor
final class SystemCameraMotionMonitor: CameraMotionMonitoring {
    private let manager = CMMotionManager()
    private var isRunning = false
    private(set) var currentAttitude: CameraAttitude?

    var isAvailable: Bool {
        manager.isDeviceMotionAvailable
    }

    func start(onAttitude: @escaping @MainActor (CameraAttitude) -> Void) {
        guard !isRunning, manager.isDeviceMotionAvailable else { return }
        isRunning = true
        manager.deviceMotionUpdateInterval = 1.0 / 20.0
        manager.startDeviceMotionUpdates(using: .xArbitraryZVertical, to: .main) { [weak self] motion, _ in
            guard let motion else { return }
            let cmQuat = motion.attitude.quaternion
            MainActor.assumeIsolated {
                guard let self, self.isRunning,
                      let attitude = CameraAttitude(cmQuaternion: cmQuat) else { return }
                self.currentAttitude = attitude
                onAttitude(attitude)
            }
        }
    }

    func stop() {
        guard isRunning else { return }
        isRunning = false
        currentAttitude = nil
        manager.stopDeviceMotionUpdates()
    }
}
