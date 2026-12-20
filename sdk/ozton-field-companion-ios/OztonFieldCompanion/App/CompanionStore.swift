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
/// opt-in camera publishing, live optical GPS, and still-image strip inspection.
///
/// Only the non-secret Hub URL is persisted in `UserDefaults`; the pairing token
/// stays strictly in memory for the current session.
@MainActor
@Observable
final class CompanionStore {
    private static let savedHubURLKey = "ozton.companion.hubURL"

    var hubURLInput: String
    var pairingTokenInput = ""

    private(set) var connectionState: ConnectionState = .disconnected
    private(set) var sessions: [HubSession] = []
    private(set) var schemaVersion: Int?
    private var hubFieldMap: FieldMapIdentity?
    private(set) var lastStatusUpdatedAt: Date?
    private(set) var statusErrorMessage: String?

    private(set) var cameraAvailability: CameraAvailability = .availableNotDetermined
    private(set) var isCameraStarting = false
    private(set) var cameraStatusNote: String?

    private(set) var liveFrame: LiveCameraFrame?
    private(set) var isPreviewing = false
    private var captureGeneration: UInt64 = 0
    private var frameTask: Task<Void, Never>?
    private var publishRequestedAt = Date.distantFuture

    let publisher: CameraPublisher
    let captureService: CameraCaptureService

    private let client: CompanionClient
    private let poller: StatusPoller
    private let cameraAccess: any CameraAccessProviding
    private let defaults: UserDefaults
    private var activeConfiguration: CompanionConfiguration?
    private var connectionGeneration: UInt64 = 0
    private var isSceneActive = true

    init(
        client: CompanionClient = CompanionClient(),
        cameraAccess: any CameraAccessProviding = SystemCameraAccessProvider(),
        captureService: CameraCaptureService = CameraCaptureService(),
        defaults: UserDefaults = .standard
    ) {
        self.client = client
        self.cameraAccess = cameraAccess
        self.captureService = captureService
        self.defaults = defaults
        self.poller = StatusPoller()
        self.publisher = CameraPublisher(transport: client)
        self.hubURLInput = defaults.string(forKey: Self.savedHubURLKey) ?? ""
        self.cameraAvailability = cameraAccess.currentAvailability()
    }

    var isConnected: Bool { connectionState.isConnected }

    var isPoseMapMatched: Bool {
        guard let map = liveFrame?.image.analysis.pose?.fieldMap else { return true }
        return map == hubFieldMap
    }


    var canConnect: Bool {
        !hubURLInput.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty
            && !pairingTokenInput.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty
            && connectionState != .connecting
    }

    var canStartCamera: Bool {
        isSceneActive && !isCameraStarting && cameraAvailability.canStart
    }

    // MARK: - Hub Connection

    func connect() async {
        publisher.stop()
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
        hubFieldMap = nil
        connectionState = .connecting
        statusErrorMessage = nil

        let succeeded = await refreshStatusOnce()
        if succeeded && isSceneActive && activeConfiguration != nil {
            startPolling()
        }
    }

    func disconnect(clearToken: Bool = false) {
        publisher.stop()
        poller.stop()
        connectionGeneration &+= 1
        activeConfiguration = nil
        sessions = []
        schemaVersion = nil
        hubFieldMap = nil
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

    // MARK: - Live Camera & Optical GPS

    func startCameraPublishing() async {
        guard let configuration = activeConfiguration, isConnected else { return }
        let generation = connectionGeneration
        await startCameraPreview()
        guard isPreviewing, isSceneActive, connectionGeneration == generation, isConnected else { return }
        publishRequestedAt = Date()
        _ = publisher.start(configuration: configuration) { [weak self] error in
            guard let self else { return }
            self.poller.stop()
            self.connectionState = .authorizationFailed(
                error.errorDescription ?? "Hub rejected the pairing token."
            )
        }
    }

    func startCameraPreview() async {
        guard !isPreviewing, canStartCamera else { return }
        isCameraStarting = true
        cameraStatusNote = nil
        captureGeneration &+= 1
        let generation = captureGeneration
        defer { isCameraStarting = false }

        let availability = await cameraAccess.requestAccess()
        cameraAvailability = availability
        guard availability == .availableAuthorized else {
            cameraStatusNote = availability.detailMessage
            return
        }
        guard captureGeneration == generation, isSceneActive else { return }

        let (frames, continuation) = AsyncStream.makeStream(of: LiveCameraFrame.self, bufferingPolicy: .bufferingNewest(1))
        frameTask = Task { [weak self] in
            for await frame in frames {
                guard let self, self.captureGeneration == generation, !Task.isCancelled else { return }
                guard frame.id > (self.liveFrame?.id ?? 0) else { continue }
                self.liveFrame = frame
                if self.publisher.isPublishing && frame.capturedAt >= self.publishRequestedAt {
                    let pairedPose = frame.image.analysis.pose.flatMap { pose in
                        self.publisher.isPosePublishingEnabled && pose.fieldMap == self.hubFieldMap ? pose : nil
                    }
                    self.publisher.submitEncodedFrame(frame.image.jpeg, at: frame.capturedAt, poseEstimate: pairedPose)
                }
            }
        }
        do {
            try await captureService.start(
                onFrame: { frame in continuation.yield(frame) },
                onEvent: { [weak self] event in
                    Task { @MainActor in
                        guard self?.captureGeneration == generation else { return }
                        self?.handleCaptureEvent(event)
                    }
                }
            )
            guard captureGeneration == generation, isSceneActive else { return }
            isPreviewing = true
        } catch {
            stopCameraPreview(reason: error.localizedDescription)
        }
    }

    func stopCameraPreview(reason: String? = nil) {
        captureGeneration &+= 1
        captureService.stop()
        frameTask?.cancel()
        frameTask = nil
        liveFrame = nil
        isPreviewing = false
        publisher.stop(reason: reason)
        cameraStatusNote = reason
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
            if isPreviewing || isCameraStarting {
                stopCameraPreview(reason: "Camera paused when the app left the foreground.")
            }
        }
    }

    // MARK: - Private Helpers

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
            hubFieldMap = status.fieldMap
            sessions = status.sessions
            lastStatusUpdatedAt = Date()
            statusErrorMessage = nil
            if !isConnected {
                defaults.set(configuration.baseURL.absoluteString, forKey: Self.savedHubURLKey)
            }
            connectionState = .connected
            return true
        } catch is CancellationError {
            return false
        } catch let error as CompanionError {
            guard connectionGeneration == generation else { return false }
            if case .rateLimitedLocally = error, connectionState != .connecting {
                return isConnected
            }
            let message = error.errorDescription ?? "Unable to reach Hub."
            statusErrorMessage = message
            if error.isAuthorizationFailure {
                publisher.stop(reason: message)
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
            stopCameraPreview(reason: reason)
        case .interruptionEnded:
            break
        case .runtimeError(let message):
            stopCameraPreview(reason: message)
        }
    }
}
