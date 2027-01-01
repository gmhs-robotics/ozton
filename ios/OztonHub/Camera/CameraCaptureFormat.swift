import AVFoundation
import CoreVideo
import Foundation

struct CameraCaptureProfile: Equatable, Sendable {
    let width: Int32
    let height: Int32
    let fps: Double
    let pixelFormat: OSType
    var requestedFPS: Int32? = nil

    var label: String { "\(width)×\(height) @ \(Int(fps.rounded())) fps" }
}

/// Canonical resolution and nominal frame-rate tier selectable in the app.
struct CameraCaptureMode: Codable, Equatable, Hashable, Identifiable, Sendable {
    let width: Int32
    let height: Int32
    let fps: Int32

    static let uhd4K120 = Self(width: 3840, height: 2160, fps: 120)
    static let uhd4K60 = Self(width: 3840, height: 2160, fps: 60)
    static let uhd4K30 = Self(width: 3840, height: 2160, fps: 30)
    static let fhd1080p120 = Self(width: 1920, height: 1080, fps: 120)
    static let fhd1080p60 = Self(width: 1920, height: 1080, fps: 60)
    static let fhd1080p30 = Self(width: 1920, height: 1080, fps: 30)
    static let hd720p30 = Self(width: 1280, height: 720, fps: 30)
    static let vga480p30 = Self(width: 640, height: 480, fps: 30)

    /// Display order for manual selection.
    static let preferredOrder: [Self] = [
        .uhd4K120, .uhd4K60, .uhd4K30,
        .fhd1080p120, .fhd1080p60, .fhd1080p30,
        .hd720p30, .vga480p30,
    ]

    static let automaticOrder: [Self] = [
        .fhd1080p60, .fhd1080p30, .uhd4K30, .hd720p30, .vga480p30,
    ]

    var id: String { storageKey }
    var storageKey: String { "\(width)x\(height)@\(fps)" }
    var label: String { "\(width)×\(height) @ \(fps) fps" }

    init(width: Int32, height: Int32, fps: Int32) {
        self.width = width
        self.height = height
        self.fps = fps
    }

    init?(storageKey: String) {
        let parts = storageKey.split(separator: "@", omittingEmptySubsequences: false)
        guard parts.count == 2,
              let fps = Int32(parts[1]),
              fps > 0 else { return nil }
        let dims = parts[0].split(separator: "x", omittingEmptySubsequences: false)
        guard dims.count == 2,
              let width = Int32(dims[0]),
              let height = Int32(dims[1]),
              width > 0, height > 0 else { return nil }
        self.init(width: width, height: height, fps: fps)
    }

    func matches(_ profile: CameraCaptureProfile) -> Bool {
        // Fractional rates such as 119.88, 59.94, and 29.97 belong to their nominal tier.
        profile.width == width && profile.height == height
            && profile.fps >= Double(fps) * 0.998 && profile.fps <= Double(fps) * 1.002
    }
}

enum CameraCaptureSelectionError: LocalizedError, Equatable, Sendable {
    case noSupportedModes
    case unsupportedMode(CameraCaptureMode, available: [CameraCaptureMode])

    var errorDescription: String? {
        switch self {
        case .noSupportedModes:
            "No supported camera capture modes were reported by this device."
        case .unsupportedMode(let requested, let available):
            if available.isEmpty {
                "Requested \(requested.label) is not supported on this device."
            } else {
                "Requested \(requested.label) is not supported on this device (supported: \(available.map(\.label).joined(separator: ", ")))."
            }
        }
    }
}

/// Persisted user selection for camera capture format. Selection is resolved when
/// starting or deliberately reconfiguring a scan; dimensions never downgrade mid-scan.
enum CameraCapturePreference: Equatable, Hashable, Sendable {
    case automatic
    case explicit(CameraCaptureMode)

    static let autoStorageKey = "auto"

    var storageKey: String {
        switch self {
        case .automatic: Self.autoStorageKey
        case .explicit(let mode): mode.storageKey
        }
    }

    init?(storageKey: String) {
        if storageKey == Self.autoStorageKey {
            self = .automatic
        } else if let mode = CameraCaptureMode(storageKey: storageKey) {
            self = .explicit(mode)
        } else {
            return nil
        }
    }

    static func load(from defaults: UserDefaults, key: String) -> Self {
        defaults.string(forKey: key).flatMap(Self.init(storageKey:)) ?? .automatic
    }

    func save(to defaults: UserDefaults, key: String) {
        defaults.set(storageKey, forKey: key)
    }

    /// Returns candidate modes allowed for this preference in startup order.
    func orderedModes(from available: [CameraCaptureMode]) throws -> [CameraCaptureMode] {
        let orderedAvailable = CameraCaptureMode.preferredOrder.filter(available.contains)
        switch self {
        case .automatic:
            let candidates = CameraCaptureMode.automaticOrder.filter(available.contains)
            guard !candidates.isEmpty else {
                throw CameraCaptureSelectionError.noSupportedModes
            }
            return candidates
        case .explicit(let requested):
            guard orderedAvailable.contains(requested) else {
                throw CameraCaptureSelectionError.unsupportedMode(requested, available: orderedAvailable)
            }
            return [requested]
        }
    }
}

/// Truthful snapshot of rear wide-angle capture formats reported by the device.
/// Per-format camera intrinsics support is confirmed when the capture session connects.
struct CameraCaptureSupport: Equatable, Sendable {
    let isProbed: Bool
    let hasRearWideCamera: Bool
    let availableModes: [CameraCaptureMode]
    let unavailableReason: String?

    static let unprobed = Self(
        isProbed: false, hasRearWideCamera: false, availableModes: [], unavailableReason: nil
    )

    var automatic: CameraCaptureMode? { CameraCaptureMode.automaticOrder.first(where: availableModes.contains) }

    var unsupportedModes: [CameraCaptureMode] {
        CameraCaptureMode.preferredOrder.filter { !availableModes.contains($0) }
    }

    func isSupported(_ mode: CameraCaptureMode) -> Bool {
        availableModes.contains(mode)
    }
}

/// Selects fixed durations from the back camera's actual format ranges.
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
        kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
        kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange,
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
        let activeDuration = device.activeVideoMinFrameDuration.seconds
        let actualFPS = activeDuration.isFinite && activeDuration > 0 ? 1 / activeDuration : actual.fps
        return CameraCaptureProfile(
            width: actual.width, height: actual.height, fps: actualFPS, pixelFormat: pixelFormat
        )
    }

    static func candidates(for device: AVCaptureDevice) -> [Self] {
        CameraCaptureMode.preferredOrder.flatMap { tier in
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

    static func supportedModes(for device: AVCaptureDevice) -> [CameraCaptureMode] {
        supportedModes(in: candidates(for: device))
    }

    static func supportedModes(in candidates: [Self]) -> [CameraCaptureMode] {
        var seen = Set<CameraCaptureMode>()
        var modes: [CameraCaptureMode] = []
        for candidate in candidates {
            let profile = candidate.profile
            guard let mode = CameraCaptureMode.preferredOrder.first(where: { $0.matches(profile) }),
                  seen.insert(mode).inserted else { continue }
            modes.append(mode)
        }
        return modes
    }

    static func candidates(matching mode: CameraCaptureMode, in candidates: [Self]) -> [Self] {
        candidates.filter { mode.matches($0.profile) }
    }
}

/// Diagnostic capture/analysis health conditions surfaced without downgrading capture format.
enum CameraCaptureIssue: String, Equatable, Sendable {
    case calibration = "Capture intrinsics unavailable"
    case criticalPressure = "Critical system pressure"
    case pressure = "High system pressure"
    case captureCadence = "Capture cadence below target"
    case analysisCadence = "Vision throughput below 24 fps"

    static func effective(cadence: Self?, pressure: Self?) -> Self? {
        switch (cadence, pressure) {
        case (.calibration, _): .calibration
        case (_, .criticalPressure): .criticalPressure
        case (_, .pressure): .pressure
        case (let issue?, _): issue
        case (nil, _): nil
        }
    }
}

struct CameraCadenceUpdate: Equatable, Sendable {
    let issue: CameraCaptureIssue?
}

/// One-second PTS windows measuring capture and analysis cadences independently.
/// Emits confirmed state transitions (including recovery) without altering capture format.
struct CameraCadence {
    private var firstPTS: Double?
    private var received = 0
    private var analyzed = 0
    private var withIntrinsics = 0
    private var previousIssue: CameraCaptureIssue?
    private(set) var activeIssue: CameraCaptureIssue?
    private(set) var fps: Double?
    private(set) var analyzedFPS: Double?

    mutating func record(
        pts: Double, accepted: Bool, calibrated: Bool, targetFPS: Double
    ) -> CameraCadenceUpdate? {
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
        let measuredAnalyzedFPS = Double(analyzed) / span
        fps = measuredFPS
        analyzedFPS = measuredAnalyzedFPS
        let issue: CameraCaptureIssue?
        if analyzed > 0 && withIntrinsics == 0 {
            issue = .calibration
        } else if measuredFPS < targetFPS * 0.85 {
            issue = .captureCadence
        } else if measuredAnalyzedFPS < min(30, targetFPS) * 0.8 {
            issue = .analysisCadence
        } else {
            issue = nil
        }
        let update: CameraCadenceUpdate?
        if previousIssue == issue, activeIssue != issue {
            activeIssue = issue
            update = CameraCadenceUpdate(issue: issue)
        } else {
            update = nil
        }
        previousIssue = issue
        self.firstPTS = pts
        received = 0
        analyzed = 0
        withIntrinsics = 0
        return update
    }
}

/// Represents hardware availability and permission state for the field scanner.
enum CameraAvailability: Equatable, Sendable {
    case availableAuthorized
    case availableNotDetermined
    case denied
    case restricted
    case unavailable(reason: String)

    var statusLabel: String {
        switch self {
        case .availableAuthorized:
            "Ready"
        case .availableNotDetermined:
            "Permission Needed"
        case .denied:
            "Permission Denied"
        case .restricted:
            "Restricted"
        case .unavailable:
            "Camera Unavailable"
        }
    }

    var detailMessage: String {
        switch self {
        case .availableAuthorized:
            "Camera access is granted. You can scan the field and choose when to share your pose."
        case .availableNotDetermined:
            "Starting the camera will request permission."
        case .denied:
            "Camera access was denied. Enable it in iOS Settings to scan the field."
        case .restricted:
            "Camera access is restricted on this device."
        case .unavailable(let reason):
            reason
        }
    }

    var canStart: Bool {
        switch self {
        case .availableAuthorized, .availableNotDetermined:
            true
        case .denied, .restricted, .unavailable:
            false
        }
    }

    var shouldOfferSettingsLink: Bool {
        self == .denied
    }
}

protocol CameraAccessProviding: Sendable {
    func currentAvailability() -> CameraAvailability
    func requestAccess() async -> CameraAvailability
}

struct SystemCameraAccessProvider: CameraAccessProviding {
    static let simulatorUnavailableMessage =
        "No camera hardware is available in the iOS Simulator. Hub connection and session list remain usable."

    func currentAvailability() -> CameraAvailability {
        #if targetEnvironment(simulator)
        return .unavailable(reason: Self.simulatorUnavailableMessage)
        #else
        guard AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back) != nil
            || AVCaptureDevice.default(for: .video) != nil
        else {
            return .unavailable(reason: "No compatible video camera was found on this device.")
        }

        switch AVCaptureDevice.authorizationStatus(for: .video) {
        case .authorized:
            return .availableAuthorized
        case .notDetermined:
            return .availableNotDetermined
        case .denied:
            return .denied
        case .restricted:
            return .restricted
        @unknown default:
            return .unavailable(reason: "Camera authorization state is unrecognized.")
        }
        #endif
    }

    func requestAccess() async -> CameraAvailability {
        let initial = currentAvailability()
        guard case .availableNotDetermined = initial else {
            return initial
        }

        let granted = await AVCaptureDevice.requestAccess(for: .video)
        return granted ? .availableAuthorized : .denied
    }
}
