import AVFoundation
import Foundation

/// Represents hardware availability and permission state for camera publishing.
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
            "Camera access is granted. Publishing remains off until you tap Start."
        case .availableNotDetermined:
            "Camera permission will be requested when you tap Start Publishing."
        case .denied:
            "Camera access was denied. Enable it in iOS Settings to publish frames."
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
