import AVFoundation
import Foundation
import Observation

enum ConnectionState: Equatable, Sendable {
    case disconnected
    case connecting
    case connected
    case authorizationFailed(String)
    case error(String)

    var badgeTitle: String {
        switch self {
        case .disconnected: "Disconnected"
        case .connecting: "Connecting…"
        case .connected: "Connected"
        case .authorizationFailed: "Auth Failed"
        case .error: "Error"
        }
    }

    var isConnected: Bool {
        if case .connected = self { return true }
        return false
    }
}

/// Top-level app state coordinating Hub connection, read-only status polling,
/// and opt-in camera publishing.
///
/// Only the non-secret Hub URL is persisted in `UserDefaults`; the pairing token
/// stays strictly in memory for the current session.
@MainActor
@Observable
final class CompanionStore {
    private static let savedHubURLKey = "ozton.companion.hubURL"

    var hubURLInput: String {
        didSet {
            UserDefaults.standard.set(hubURLInput, forKey: Self.savedHubURLKey)
        }
    }
    var pairingTokenInput = ""

    private(set) var connectionState: ConnectionState = .disconnected
    private(set) var sessions: [HubSession] = []
    private(set) var schemaVersion: Int?
    private(set) var lastStatusUpdatedAt: Date?
    private(set) var statusErrorMessage: String?

    private(set) var cameraAvailability: CameraAvailability = .availableNotDetermined
    private(set) var isCameraStarting = false
    private(set) var cameraStatusNote: String?

    let publisher: CameraPublisher
    let captureService: CameraCaptureService

    private let client: CompanionClient
    private let poller: StatusPoller
    private let cameraAccess: any CameraAccessProviding
    private var activeConfiguration: CompanionConfiguration?
    private var connectionGeneration: UInt64 = 0
    private var isSceneActive = true

    init(
        client: CompanionClient = CompanionClient(),
        cameraAccess: any CameraAccessProviding = SystemCameraAccessProvider(),
        captureService: CameraCaptureService = CameraCaptureService()
    ) {
        self.client = client
        self.cameraAccess = cameraAccess
        self.captureService = captureService
        self.poller = StatusPoller()
        self.publisher = CameraPublisher(transport: client)
        self.hubURLInput = UserDefaults.standard.string(forKey: Self.savedHubURLKey)
            ?? "http://127.0.0.1:8080"
        self.cameraAvailability = cameraAccess.currentAvailability()
    }

    var isConnected: Bool {
        connectionState.isConnected
    }

    var canConnect: Bool {
        !hubURLInput.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty
            && !pairingTokenInput.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty
            && connectionState != .connecting
    }

    var canStartCamera: Bool {
        isConnected && isSceneActive && !isCameraStarting && cameraAvailability.canStart
    }

    var captureSession: AVCaptureSession {
        captureService.session
    }

    func connect() async {
        stopCameraPublishing()
        poller.stop()

        let configuration: CompanionConfiguration
        do {
            configuration = try CompanionConfiguration(
                rawBaseURL: hubURLInput,
                rawToken: pairingTokenInput
            )
        } catch {
            connectionState = .error(error.errorDescription ?? "Invalid Hub settings.")
            return
        }

        hubURLInput = configuration.baseURL.absoluteString
        connectionGeneration &+= 1
        activeConfiguration = configuration
        connectionState = .connecting
        statusErrorMessage = nil

        let succeeded = await refreshStatusOnce()
        if succeeded && isSceneActive && activeConfiguration != nil {
            startPolling()
        }
    }

    func disconnect(clearToken: Bool = false) {
        stopCameraPublishing()
        poller.stop()
        connectionGeneration &+= 1
        activeConfiguration = nil
        sessions = []
        schemaVersion = nil
        lastStatusUpdatedAt = nil
        statusErrorMessage = nil
        connectionState = .disconnected
        if clearToken {
            pairingTokenInput = ""
        }
    }

    func manualRefresh() async {
        guard activeConfiguration != nil else { return }
        _ = await refreshStatusOnce()
    }

    func refreshCameraAvailability() {
        cameraAvailability = cameraAccess.currentAvailability()
    }

    func startCameraPublishing() async {
        guard let configuration = activeConfiguration, isConnected else {
            cameraStatusNote = "Connect to the Hub before starting camera publishing."
            return
        }
        guard isSceneActive else {
            cameraStatusNote = "Camera publishing is only available while the app is active."
            return
        }

        isCameraStarting = true
        cameraStatusNote = nil
        defer { isCameraStarting = false }

        let generation = connectionGeneration
        let availability = await cameraAccess.requestAccess()
        cameraAvailability = availability
        guard availability == .availableAuthorized else {
            cameraStatusNote = availability.detailMessage
            return
        }
        guard connectionGeneration == generation, isConnected, isSceneActive else {
            cameraStatusNote = "Camera start cancelled because connection or app state changed."
            return
        }

        let cameraID = publisher.start(configuration: configuration) { [weak self] error in
            guard let self else { return }
            self.captureService.stop()
            self.poller.stop()
            self.connectionState = .authorizationFailed(
                error.errorDescription ?? "Hub rejected the pairing token."
            )
        }

        let gate = publisher.gate
        let publisherRef = publisher

        do {
            try await captureService.start(
                onFrame: { pixelBuffer, orientation in
                    let result = gate.tryAcquireSlot(at: Date())
                    guard case .accepted(let generation, let sequence, let droppedCount) = result else {
                        return
                    }
                    do {
                        let encoded = try FrameEncoder.encode(
                            pixelBuffer: pixelBuffer,
                            orientation: orientation
                        )
                        Task { @MainActor in
                            publisherRef.submitAcceptedFrame(
                                encoded,
                                generation: generation,
                                sequence: sequence,
                                droppedCount: droppedCount
                            )
                        }
                    } catch {
                        Task { @MainActor in
                            publisherRef.recordEncodingFailure(
                                generation: generation,
                                droppedCount: droppedCount
                            )
                        }
                    }
                },
                onEvent: { [weak self] event in
                    Task { @MainActor in
                        self?.handleCaptureEvent(event)
                    }
                }
            )
            guard connectionGeneration == generation, isConnected, isSceneActive else {
                stopCameraPublishing(reason: "Camera start cancelled because connection or app state changed.")
                return
            }
            cameraStatusNote = "Publishing upright JPEG frames as \(cameraID)."
        } catch {
            publisher.stop(reason: error.localizedDescription)
            captureService.stop()
            cameraStatusNote = error.localizedDescription
        }
    }

    func stopCameraPublishing(reason: String? = nil) {
        captureService.stop()
        if publisher.isPublishing {
            publisher.stop(reason: reason)
        }
        if let reason {
            cameraStatusNote = reason
        }
    }

    func handleScenePhaseChange(isActive: Bool) {
        isSceneActive = isActive
        if isActive {
            refreshCameraAvailability()
            if activeConfiguration != nil && connectionState.isConnected {
                startPolling()
            }
        } else {
            poller.stop()
            if publisher.isPublishing {
                stopCameraPublishing(reason: "Stopped camera publishing when app left the foreground.")
            }
        }
    }

    private func startPolling() {
        poller.start(immediate: false) { [weak self] in
            guard let self else { return }
            _ = await self.refreshStatusOnce()
        }
    }

    private func refreshStatusOnce() async -> Bool {
        guard let configuration = activeConfiguration else { return false }
        let generation = connectionGeneration
        do {
            let status = try await client.fetchStatus(configuration: configuration)
            guard connectionGeneration == generation else { return false }
            schemaVersion = status.schemaVersion
            sessions = status.sessions
            lastStatusUpdatedAt = Date()
            statusErrorMessage = nil
            connectionState = .connected
            return true
        } catch is CancellationError {
            return false
        } catch let error as CompanionError {
            guard connectionGeneration == generation else { return false }
            if case .rateLimitedLocally = error {
                return isConnected
            }
            let message = error.errorDescription ?? "Unable to reach Hub."
            statusErrorMessage = message
            if error.isAuthorizationFailure {
                stopCameraPublishing(reason: message)
                poller.stop()
                connectionState = .authorizationFailed(message)
            } else {
                connectionState = .error(message)
            }
            return false
        } catch {
            guard connectionGeneration == generation else { return false }
            let message = "Unable to reach Hub."
            statusErrorMessage = message
            connectionState = .error(message)
            return false
        }
    }

    private func handleCaptureEvent(_ event: CameraCaptureEvent) {
        switch event {
        case .interrupted(let reason):
            stopCameraPublishing(reason: reason)
        case .interruptionEnded:
            if !publisher.isPublishing {
                cameraStatusNote = "Camera interruption ended. Tap Start Publishing to resume with a new UUID."
            }
        case .runtimeError(let message):
            stopCameraPublishing(reason: message)
        }
    }
}
