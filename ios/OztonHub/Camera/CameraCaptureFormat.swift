import AVFoundation
import CoreVideo

struct CameraCaptureProfile: Equatable, Sendable {
    let width: Int32
    let height: Int32
    let fps: Double
    let pixelFormat: OSType

    var label: String { "\(width)×\(height) @ \(Int(fps.rounded())) fps" }
}

/// Selects fixed durations from the back camera's actual format ranges. Keep spatial
/// detail when lowering capture bandwidth, and favor smaller frames when GPU-bound.
struct CameraCaptureFormat {
    let format: AVCaptureDevice.Format
    let duration: CMTime

    var profile: CameraCaptureProfile {
        let desc = format.formatDescription
        let dimensions = CMVideoFormatDescriptionGetDimensions(desc)
        return CameraCaptureProfile(
            width: dimensions.width, height: dimensions.height, fps: 1 / duration.seconds,
            pixelFormat: CMFormatDescriptionGetMediaSubType(desc)
        )
    }

    static let outputPixelFormats: [OSType] = [
        kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange,
        kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
        kCVPixelFormatType_32BGRA,
    ]

    func apply(
        to device: AVCaptureDevice, session: AVCaptureSession, output: AVCaptureVideoDataOutput
    ) throws -> CameraCaptureProfile? {
        session.beginConfiguration()
        defer { session.commitConfiguration() }
        try device.lockForConfiguration()
        defer { device.unlockForConfiguration() }
        device.activeFormat = format
        device.activeVideoMinFrameDuration = duration
        device.activeVideoMaxFrameDuration = duration

        let available = output.availableVideoPixelFormatTypes
        let native = profile.pixelFormat
        guard let pixelFormat = ([native].filter(Self.outputPixelFormats.contains) + Self.outputPixelFormats).first(where: available.contains),
              let connection = output.connection(with: .video),
              connection.isCameraIntrinsicMatrixDeliverySupported,
              connection.isVideoRotationAngleSupported(0) else { return nil }
        output.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String: pixelFormat]
        connection.videoRotationAngle = 0
        if connection.isVideoMirroringSupported {
            connection.automaticallyAdjustsVideoMirroring = false
            connection.isVideoMirrored = false
        }
        if connection.isVideoStabilizationSupported {
            connection.preferredVideoStabilizationMode = .off
        }
        connection.isCameraIntrinsicMatrixDeliveryEnabled = true
        let actual = profile
        return CameraCaptureProfile(
            width: actual.width, height: actual.height, fps: 1 / device.activeVideoMinFrameDuration.seconds,
            pixelFormat: pixelFormat
        )
    }

    static func candidates(for device: AVCaptureDevice) -> [Self] {
        let tiers: [(width: Int32, height: Int32, fps: Int32)] = [
            (3840, 2160, 120), (3840, 2160, 60), (3840, 2160, 30),
            (1920, 1080, 60), (1920, 1080, 30), (1280, 720, 30), (640, 480, 30),
        ]
        return tiers.flatMap { tier in
            device.formats.compactMap { format -> Self? in
                let desc = format.formatDescription
                let dims = CMVideoFormatDescriptionGetDimensions(desc)
                guard dims.width == tier.width, dims.height == tier.height
                else { return nil }
                let requested = CMTime(value: 1, timescale: tier.fps)
                let duration = format.videoSupportedFrameRateRanges.compactMap { range -> CMTime? in
                    // Fractional rates such as 119.88 also qualify for their nominal tier.
                    guard range.maxFrameRate >= Double(tier.fps) * 0.998,
                          range.minFrameRate <= Double(tier.fps) * 1.002 else { return nil }
                    return CMTimeMinimum(CMTimeMaximum(requested, range.minFrameDuration), range.maxFrameDuration)
                }.min()
                return duration.map { Self(format: format, duration: $0) }
            }.sorted {
                let a = $0.profile.pixelFormat
                let b = $1.profile.pixelFormat
                if a == b { return $0.format.videoFieldOfView > $1.format.videoFieldOfView }
                let aRank = outputPixelFormats.firstIndex(of: a) ?? outputPixelFormats.count
                let bRank = outputPixelFormats.firstIndex(of: b) ?? outputPixelFormats.count
                return aRank < bRank
            }
        }
    }
}

enum CameraFallbackReason: String, Sendable {
    case captureCadence = "Capture cadence below target"
    case analysisCadence = "Vision throughput below target"
    case calibration = "Capture intrinsics unavailable"
    case pressure = "High system pressure"
}

/// One-second PTS windows. Require two consecutive degraded windows to let auto
/// exposure and the first Metal dispatch settle before changing the camera format.
struct CameraCadence {
    private var firstPTS: Double?
    private var received = 0
    private var analyzed = 0
    private var withIntrinsics = 0
    private var previousIssue: CameraFallbackReason?
    private(set) var fps: Double?

    mutating func record(
        pts: Double, accepted: Bool, calibrated: Bool, targetFPS: Double
    ) -> CameraFallbackReason? {
        guard pts.isFinite else { return nil }
        guard let firstPTS, pts >= firstPTS else {
            self = Self()
            self.firstPTS = pts
            return nil
        }
        received += 1
        if accepted {
            analyzed += 1
            if calibrated { withIntrinsics += 1 }
        }
        let span = pts - firstPTS
        guard span >= 1 else { return nil }
        let measuredFPS = Double(received) / span
        fps = measuredFPS
        let issue: CameraFallbackReason?
        if analyzed > 0 && withIntrinsics == 0 {
            issue = .calibration
        } else if measuredFPS < targetFPS * 0.85 {
            issue = .captureCadence
        } else if Double(analyzed) / span < min(30, targetFPS) * 0.8 {
            issue = .analysisCadence
        } else {
            issue = nil
        }
        let confirmed = previousIssue == issue ? issue : nil
        previousIssue = issue
        self.firstPTS = pts
        received = 0
        analyzed = 0
        withIntrinsics = 0
        return confirmed
    }
}
