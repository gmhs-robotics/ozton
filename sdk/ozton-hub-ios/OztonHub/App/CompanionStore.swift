import AVFoundation
import Foundation
import ImageIO
import Metal
import Observation

enum ConnectionState: Equatable, Sendable {
    case disconnected
    case connecting
    case connected
    case authorizationFailed(String)
    case error(String)

    var badgeTitle: String {
        switch self {
        case .disconnected: "Offline"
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

enum RemoteToolDestination: Equatable, Sendable {
    case liveSessions
}

enum SendPoseState: Equatable, Sendable {
    case idle
    case sending
    case acknowledged(Date)
    case failed(String)
}

/// Shared app-level state for Ozton Hub (iOS).
///
/// Explicitly separates local offline Field scan operation from optional
/// Hub connection and explicit user-initiated transmission.
@MainActor
@Observable
final class CompanionStore {
    private static let savedHubURLKey = "ozton.companion.hubURL"
    private static let savedAccentKey = "ozton.hub.accent"
    private static let savedUnitsKey = "ozton.hub.units"
    private static let savedAppearanceKey = "ozton.hub.appearance"

    // MARK: - Hub Connection (App-Level Shared State)

    var hubURLInput: String
    var pairingTokenInput = ""
    var isHubSheetPresented = false
    var isFieldScanPresented = false
    private var pendingFieldScanLaunch = false
    var pendingRemoteDestination: RemoteToolDestination?

    private(set) var connectionState: ConnectionState = .disconnected
    private(set) var sessions: [HubSession] = []
    private(set) var schemaVersion: Int?
    private(set) var hubFieldMap: FieldMapIdentity?
    private(set) var lastStatusUpdatedAt: Date?
    private(set) var statusErrorMessage: String?

    // MARK: - Local Field Scan State (Works 100% Offline)

    private(set) var cameraAvailability: CameraAvailability = .availableNotDetermined
    private(set) var isCameraStarting = false
    private(set) var cameraStatusNote: String?
    private(set) var liveFrame: LiveCameraFrame?
    private(set) var isPreviewing = false
    private(set) var lastLocalizedAt: Date?
    private(set) var sendPoseState: SendPoseState = .idle
    private(set) var tripodLockState: TripodLockState = .unlocked
    private(set) var lastRobotReference: RobotReferencePayload?
    private(set) var isRecordingDiagnostics = false
    private(set) var savedDiagnosticFiles: [URL] = []
    private(set) var recordedDiagnosticFrames = 0
    private(set) var diagnosticsCapped = false

    let diagnosticsRecorder = ScannerDiagnosticsRecorder()

    var tripodConfig = TripodMountConfig()
    var showFieldBoundary = true
    var showTelemetryHUD = false
    var detectRobotTags = false {
        didSet {
            captureService.setDetectRobotTags(detectRobotTags || tripodLockState.activeLock != nil)
        }
    }
    var selectedAccent: OztonAccent {
        didSet { defaults.set(selectedAccent.rawValue, forKey: Self.savedAccentKey) }
    }
    var selectedUnits: OztonUnits {
        didSet { defaults.set(selectedUnits.rawValue, forKey: Self.savedUnitsKey) }
    }
    var selectedAppearance: OztonAppearance {
        didSet { defaults.set(selectedAppearance.rawValue, forKey: Self.savedAppearanceKey) }
    }

    let fieldMap: FieldLandmarkMap?
    let publisher: CameraPublisher
    let captureService: CameraCaptureService

    private let client: CompanionClient
    private let poller: StatusPoller
    private let cameraAccess: any CameraAccessProviding
    private let defaults: UserDefaults
    private var activeConfiguration: CompanionConfiguration?
    private var connectionGeneration: UInt64 = 0
    private var captureGeneration: UInt64 = 0
    private var frameTask: Task<Void, Never>?
    private var publishRequestedAt = Date.distantFuture
    private var isSceneActive = true
    private var oneShotCameraID: String?
    private var oneShotFrameSeq: UInt64 = 0
    private var oneShotPoseSeq: UInt64 = 0
    private var pendingOneShotContinuation: CheckedContinuation<LiveCameraFrame?, Never>?

    init(
        client: CompanionClient = CompanionClient(),
        cameraAccess: any CameraAccessProviding = SystemCameraAccessProvider(),
        captureService: CameraCaptureService = CameraCaptureService(),
        defaults: UserDefaults = .standard,
        launchArguments: [String] = ProcessInfo.processInfo.arguments
    ) {
        self.client = client
        self.cameraAccess = cameraAccess
        self.captureService = captureService
        self.defaults = defaults
        self.poller = StatusPoller()
        self.publisher = CameraPublisher(transport: client)
        self.fieldMap = try? FieldLandmarkMap.load()
        self.hubURLInput = defaults.string(forKey: Self.savedHubURLKey) ?? ""
        self.selectedAccent = defaults.string(forKey: Self.savedAccentKey)
            .flatMap(OztonAccent.init(rawValue:)) ?? .overrideGold
        self.selectedUnits = defaults.string(forKey: Self.savedUnitsKey)
            .flatMap(OztonUnits.init(rawValue:)) ?? .inches
        self.selectedAppearance = defaults.string(forKey: Self.savedAppearanceKey)
            .flatMap(OztonAppearance.init(rawValue:)) ?? .dark
        // Query authorization status without prompting at startup.
        self.cameraAvailability = cameraAccess.currentAvailability()
        self.savedDiagnosticFiles = diagnosticsRecorder.savedFiles()

        self.pendingFieldScanLaunch = launchArguments.contains("--open-field-scan")
        if launchArguments.contains("--record-diagnostics") {
            self.setDiagnosticsRecordingEnabled(true)
        }
    }

    func presentPendingFieldScan(isSceneActive: Bool) {
        guard isSceneActive, pendingFieldScanLaunch else { return }
        pendingFieldScanLaunch = false
        isFieldScanPresented = true
    }

    var latestDiagnosticFileURL: URL? {
        savedDiagnosticFiles.first
    }

    func setDiagnosticsRecordingEnabled(_ enabled: Bool) {
        guard enabled != isRecordingDiagnostics else { return }
        if enabled {
            let mapID = fieldMap.map { FieldMapIdentity(id: $0.id, revision: $0.revision) }
            let metalName = MTLCreateSystemDefaultDevice()?.name ?? "Unknown"
            _ = diagnosticsRecorder.startSession(metalDevice: metalName, fieldMap: mapID)
            isRecordingDiagnostics = true
            recordedDiagnosticFrames = 0
            diagnosticsCapped = false
            captureService.setCollectDiagnostics(true)
        } else {
            captureService.setCollectDiagnostics(false)
            _ = diagnosticsRecorder.stopSession()
            isRecordingDiagnostics = false
            savedDiagnosticFiles = diagnosticsRecorder.savedFiles()
        }
    }

    func clearDiagnosticsFiles() {
        if isRecordingDiagnostics {
            setDiagnosticsRecordingEnabled(false)
        }
        diagnosticsRecorder.clearSavedFiles()
        savedDiagnosticFiles = []
        recordedDiagnosticFrames = 0
        diagnosticsCapped = false
    }

    var isConnected: Bool { connectionState.isConnected }

    var connectedHostDisplay: String {
        activeConfiguration?.baseURL.host() ?? hubURLInput
    }

    var hasUsbRobotLink: Bool {
        sessions.contains { $0.kind == .usb }
    }

    var isPoseMapMatched: Bool {
        guard let map = liveFrame?.analysis.pose?.fieldMap else { return true }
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

    var canStreamToHub: Bool {
        isConnected && isPreviewing
    }

    /// Marks pose stale if older than 500 ms.
    func isCurrentPoseFresh(now: Date = Date()) -> Bool {
        guard let frame = liveFrame, frame.analysis.pose != nil else { return false }
        return now.timeIntervalSince(frame.capturedAt) <= 0.5
    }

    /// Ozton Design Contract v2.1 `sendRequires`: ["connected", "valid", "fresh", "idle"].
    func canSendPose(now: Date = Date()) -> Bool {
        isConnected
            && isCurrentPoseFresh(now: now)
            && isPoseMapMatched
            && sendPoseState != .sending
    }

    // MARK: - Hub Connection

    func connect() async {
        stopStreamingToHub()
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
        oneShotCameraID = nil
        oneShotFrameSeq = 0
        oneShotPoseSeq = 0
        sendPoseState = .idle
        connectionState = .connecting
        statusErrorMessage = nil

        let succeeded = await refreshStatusOnce()
        if succeeded && isSceneActive && activeConfiguration != nil {
            startPolling()
            isHubSheetPresented = false
        }
    }

    func disconnect(clearToken: Bool = false) {
        stopStreamingToHub()
        poller.stop()
        connectionGeneration &+= 1
        activeConfiguration = nil
        sessions = []
        schemaVersion = nil
        hubFieldMap = nil
        lastStatusUpdatedAt = nil
        statusErrorMessage = nil
        oneShotCameraID = nil
        sendPoseState = .idle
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

    func updateInterfaceOrientation(_ orientation: CGImagePropertyOrientation) {
        captureService.setOrientation(orientation)
    }

    var canLockTripod: Bool {
        guard let frame = liveFrame,
              let pose = frame.analysis.pose,
              isCurrentPoseFresh(),
              pose.intrinsics?.isValid == true,
              pose.fieldMap != nil,
              tripodConfig.isValid
        else {
            return false
        }
        return true
    }

    func lockTripod() {
        guard let frame = liveFrame,
              let pose = frame.analysis.pose,
              isCurrentPoseFresh(),
              pose.intrinsics?.isValid == true,
              pose.fieldMap != nil,
              tripodConfig.isValid
        else {
            return
        }
        let lock = TripodCalibrationLock(cameraPose: pose)
        tripodLockState = .locked(lock)
        lastRobotReference = nil
        captureService.setDetectRobotTags(true)
    }

    func unlockTripod() {
        tripodLockState = .unlocked
        lastRobotReference = nil
        captureService.setDetectRobotTags(detectRobotTags)
    }

    private func evaluateTripodReference(for frame: LiveCameraFrame) -> RobotReferencePayload? {
        guard let lock = tripodLockState.activeLock else {
            lastRobotReference = nil
            return nil
        }
        if let livePose = frame.analysis.pose, !lock.isConsistent(with: livePose) {
            tripodLockState = .invalidated(reason: "Tripod or camera moved — re-lock before recording.")
            lastRobotReference = nil
            captureService.setDetectRobotTags(detectRobotTags)
            return nil
        }
        let matchingTags = frame.analysis.outlines.filter {
            $0.kind == .robotTag && $0.id == tripodConfig.tagID
        }
        guard matchingTags.count == 1, let tagOutline = matchingTags.first else {
            lastRobotReference = nil
            return nil
        }
        let resolved = TripodRobotPoseSolver.solve(
            outline: tagOutline,
            lock: lock,
            config: tripodConfig,
            captureUnixUs: frame.captureUnixUs
        )
        lastRobotReference = resolved
        return resolved
    }

    // MARK: - Explicit Fresh Send Pose (Real HTTP 204 Ack)

    /// Sends one fresh calibrated frame + pose to the connected Hub over `/v1/cameras/{id}/frame`
    /// and `/v1/cameras/{id}/pose`. Confirms success ONLY after real HTTP 204 acknowledgment.
    func sendCurrentPose() async {
        guard let configuration = activeConfiguration, canSendPose() else { return }
        let generation = connectionGeneration
        sendPoseState = .sending

        // Acquire a fresh JPEG paired with its own pose (never replay queued stale samples).
        let candidate: LiveCameraFrame?
        if let current = liveFrame, current.jpeg != nil, isCurrentPoseFresh() {
            candidate = current
        } else {
            captureService.requestSingleFrameJPEG()
            candidate = await withCheckedContinuation { continuation in
                pendingOneShotContinuation?.resume(returning: nil)
                pendingOneShotContinuation = continuation
            }
        }

        // Recheck destination, freshness, and validity at dispatch.
        guard connectionGeneration == generation,
              isConnected,
              let frame = candidate,
              let jpeg = frame.jpeg,
              let pose = frame.analysis.pose,
              Date().timeIntervalSince(frame.capturedAt) <= 0.5,
              pose.fieldMap == hubFieldMap
        else {
            sendPoseState = .failed("Pose became stale or Hub disconnected before send.")
            return
        }

        let cameraID = oneShotCameraID ?? UUID().uuidString.lowercased()
        oneShotCameraID = cameraID
        oneShotFrameSeq &+= 1
        oneShotPoseSeq &+= 1
        let frameSeq = oneShotFrameSeq
        let poseSeq = oneShotPoseSeq

        guard let projection = pose.makeProjection(
            frameSequence: frameSeq,
            jpegWidth: jpeg.width,
            jpegHeight: jpeg.height
        ) else {
            sendPoseState = .failed("Camera projection is invalid.")
            return
        }
        let observation = pose.asPoseObservation(
            sequence: poseSeq,
            projection: projection,
            robotReference: evaluateTripodReference(for: frame)
        )

        do {
            try await client.uploadFrame(
                configuration: configuration,
                cameraID: cameraID,
                sequence: frameSeq,
                jpegData: jpeg.data
            )
            try await client.uploadPose(
                configuration: configuration,
                cameraID: cameraID,
                pose: observation
            )
            guard connectionGeneration == generation else {
                sendPoseState = .idle
                return
            }
            sendPoseState = .acknowledged(Date())
        } catch let error as CompanionError {
            guard connectionGeneration == generation else { return }
            let message = error.errorDescription ?? "Hub rejected pose upload."
            if error.isAuthorizationFailure {
                stopStreamingToHub(reason: message)
                poller.stop()
                connectionState = .authorizationFailed(message)
            }
            sendPoseState = .failed(message)
        } catch {
            guard connectionGeneration == generation else { return }
            sendPoseState = .failed("Unable to deliver pose to Hub.")
        }
    }

    // MARK: - Local Field Scan & Optional Continuous Streaming

    func startCameraPreview() async {
        guard !isPreviewing, canStartCamera else { return }
        isCameraStarting = true
        cameraStatusNote = nil
        captureGeneration &+= 1
        let generation = captureGeneration
        defer { isCameraStarting = false }

        // Request camera permission only on entry to Field scan.
        let availability = await cameraAccess.requestAccess()
        cameraAvailability = availability
        guard availability == .availableAuthorized else {
            cameraStatusNote = availability.detailMessage
            return
        }
        guard captureGeneration == generation, isSceneActive else { return }

        captureService.setDetectRobotTags(detectRobotTags || tripodLockState.activeLock != nil)
        captureService.setCollectDiagnostics(isRecordingDiagnostics)
        captureService.setStreamingEnabled(publisher.isPublishing)

        let (frames, continuation) = AsyncStream.makeStream(
            of: LiveCameraFrame.self,
            bufferingPolicy: .bufferingNewest(1)
        )
        frameTask = Task { [weak self] in
            for await frame in frames {
                guard let self, self.captureGeneration == generation, !Task.isCancelled else { return }
                guard frame.id > (self.liveFrame?.id ?? 0) else { continue }
                self.liveFrame = frame
                if frame.analysis.pose != nil {
                    self.lastLocalizedAt = frame.capturedAt
                }
                let robotReference = self.evaluateTripodReference(for: frame)
                if self.isRecordingDiagnostics {
                    self.diagnosticsRecorder.record(
                        frame: frame,
                        showFieldBoundary: self.showFieldBoundary,
                        isPoseFresh: self.isCurrentPoseFresh(now: frame.capturedAt),
                        tripodLockState: self.tripodLockState
                    )
                    let stats = self.diagnosticsRecorder.currentStats()
                    self.recordedDiagnosticFrames = stats.frames
                    self.diagnosticsCapped = stats.capped
                }
                if let waiting = self.pendingOneShotContinuation, frame.jpeg != nil {
                    self.pendingOneShotContinuation = nil
                    waiting.resume(returning: frame)
                }
                if self.isConnected,
                   self.publisher.isPublishing,
                   let jpeg = frame.jpeg,
                   frame.capturedAt >= self.publishRequestedAt {
                    let activeLockPose = self.tripodLockState.activeLock?.cameraPose
                    let candidatePose = activeLockPose ?? frame.analysis.pose
                    let pairedPose = candidatePose.flatMap { pose in
                        (self.publisher.isPosePublishingEnabled || activeLockPose != nil)
                            && pose.fieldMap == self.hubFieldMap ? pose : nil
                    }
                    self.publisher.submitEncodedFrame(
                        jpeg,
                        at: frame.capturedAt,
                        poseEstimate: pairedPose,
                        robotReference: pairedPose != nil ? robotReference : nil
                    )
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
        pendingOneShotContinuation?.resume(returning: nil)
        pendingOneShotContinuation = nil
        stopStreamingToHub(reason: reason)
        captureService.stop()
        frameTask?.cancel()
        frameTask = nil
        liveFrame = nil
        isPreviewing = false
        sendPoseState = .idle
        if tripodLockState.activeLock != nil {
            tripodLockState = .invalidated(reason: "Camera preview stopped — re-lock tripod.")
        }
        if isRecordingDiagnostics {
            setDiagnosticsRecordingEnabled(false)
        }
        lastRobotReference = nil
        cameraStatusNote = reason
    }

    func startCameraPublishing() async {
        guard let configuration = activeConfiguration, isConnected else { return }
        let generation = connectionGeneration
        if !isPreviewing {
            await startCameraPreview()
        }
        guard isPreviewing, isSceneActive, connectionGeneration == generation, isConnected else { return }
        publishRequestedAt = Date()
        _ = publisher.start(configuration: configuration) { [weak self] error in
            guard let self else { return }
            self.captureService.setStreamingEnabled(false)
            self.poller.stop()
            self.connectionState = .authorizationFailed(
                error.errorDescription ?? "Hub rejected the pairing token."
            )
        }
        captureService.setStreamingEnabled(publisher.isPublishing)
    }

    func stopStreamingToHub(reason: String? = nil) {
        captureService.setStreamingEnabled(false)
        publisher.stop(reason: reason)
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
                stopCameraPreview(reason: "Camera paused when Ozton Hub left the foreground.")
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
                stopStreamingToHub(reason: message)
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
