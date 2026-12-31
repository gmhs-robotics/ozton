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
        case .error: "Offline"
        }
    }

    var isConnected: Bool {
        if case .connected = self { return true }
        return false
    }
}

enum RemoteToolDestination: Hashable, Sendable {
    case liveSessions, batches
}

enum SendPoseState: Equatable, Sendable {
    case idle
    case sending
    case acknowledged(Date)
    case failed(String)
}

/// Shared app-level state for Ozton.
///
/// Explicitly separates local offline Field scan operation from optional
/// Hub connection and explicit user-initiated transmission.
@MainActor
@Observable
final class CompanionStore {
    private static let savedHubURLKey = "ozton.companion.hubURL"
    private static let themeKey = "ozton.hub.theme"
    private static let variantKey = "ozton.hub.catppuccinDark"
    private static let boundaryKey = "ozton.scanner.boundary"
    private static let telemetryKey = "ozton.scanner.telemetry"
    private static let tagsKey = "ozton.scanner.tags"
    private static let savedAccentKey = "ozton.hub.accent"
    private static let savedUnitsKey = "ozton.hub.units"
    private static let savedAppearanceKey = "ozton.hub.appearance"
    static let savedCaptureModeKey = "ozton.hub.captureMode"

    // MARK: - Hub Connection (App-Level Shared State)

    var hubURLInput: String
    var pairingTokenInput = ""
    var certificateFingerprintInput = ""
    var isHubSheetPresented = false
    var isFieldScanPresented = false
    private var pendingFieldScanLaunch = false
    var pendingRemoteDestination: RemoteToolDestination?

    private(set) var connectionState: ConnectionState = .disconnected {
        didSet {
            if oldValue.isConnected && !isConnected {
                clearMCPRequests()
                motionMesh = nil
                robotRevision = nil
                if !syncedHubRobotTags.isEmpty {
                    syncedHubRobotTags = []
                    rotateRobotTagSession()
                }
            }
        }
    }
    @ObservationIgnored var motionMesh: MotionMesh?
    private(set) var motion = false
    private(set) var paper = false
    private(set) var streaming = false
    private(set) var controls = false
    private(set) var agents: [ConnectedAgent] = []
    private(set) var approvalsEnabled = false
    private(set) var jobs: [SimulationJob]?
    private(set) var mcpRequests: [MCPRequest] = []
    private(set) var decidingRequest: String?
    private(set) var decisionNotice: String?
    private var approvalRevision = 0
    private(set) var batches: [HubBatch] = []
    private(set) var pairingNotice: String?
    private var pairings: HubPairing?
    var savedHubs: [URL] { pairings?.hubs.map(\.baseURL) ?? [] }
    var selectedHub: URL? { activeConfiguration?.baseURL }
    var phoneLabel: String? { pairings.map { "iPhone · \($0.cameraID.prefix(8))" } }
    private(set) var onlineHubs: Set<URL> = []
    private(set) var pausedHubs: Set<URL> = []
    @ObservationIgnored private var presence: [URL: Task<Void, Never>] = [:]
    private var restoredPairing = false
    private var pendingSave = false
    private(set) var sessions: [HubSession] = []
    private(set) var schemaVersion: Int?
    private(set) var lastStatusUpdatedAt: Date?
    private(set) var statusErrorMessage: String?

    // MARK: - Local Field Scan State (Works 100% Offline)

    private(set) var cameraAvailability: CameraAvailability = .availableNotDetermined
    private(set) var captureSupport: CameraCaptureSupport = .unprobed
    private(set) var isCameraStarting = false
    private(set) var cameraStatusNote: String?
    private(set) var liveFrame: LiveCameraFrame?
    private(set) var captureProfile: CameraCaptureProfile?
    private(set) var overlay = ScannerOverlayState()
    private(set) var isPreviewing = false
    private(set) var lastLocalizedAt: Date?
    private(set) var sendPoseState: SendPoseState = .idle
    private(set) var tripodState: TripodCalibrationState = .idle
    @ObservationIgnored var tripodCalibrator: TripodGPSCalibrator
    @ObservationIgnored var lockedAttitudeBaseline: CameraAttitude?
    @ObservationIgnored var tripodSessionGeneration: UInt64 = 0
    let motionMonitor: any CameraMotionMonitoring
    private(set) var localTags: [ChassisTagMount]
    private let robotFrames = RobotFrameCache()
    private(set) var robotRevision: UInt64? {
        didSet { if oldValue != robotRevision { robotFrames.clear() } }
    }
    private(set) var syncedHubRobotTags: [ChassisTagMount] = []
    private(set) var robotTagSessionID: UUID?
    private var referenceGate = RobotReferenceGate()
    private var isRecordingDiagnostics = false
    private let diagnosticsRecorder = ScannerDiagnosticsRecorder()
    private let companionDiagnostics: CompanionDiagnostics

    var selectedTheme: OztonTheme {
        didSet { defaults.set(selectedTheme.rawValue, forKey: Self.themeKey) }
    }
    var darkVariant: CatppuccinDark {
        didSet { defaults.set(darkVariant.rawValue, forKey: Self.variantKey) }
    }
    var showFieldBoundary: Bool {
        didSet { defaults.set(showFieldBoundary, forKey: Self.boundaryKey) }
    }
    var showTelemetryHUD: Bool {
        didSet { defaults.set(showTelemetryHUD, forKey: Self.telemetryKey) }
    }
    var detectRobotTags: Bool {
        didSet {
            defaults.set(detectRobotTags, forKey: Self.tagsKey)
            captureService.setDetectRobotTags(effectiveDetectRobotTags)
            if !effectiveDetectRobotTags {
                referenceGate.reset()
            }
            rotateRobotTagSessionIfNeeded()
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
    var capturePreference: CameraCapturePreference {
        didSet {
            capturePreference.save(to: defaults, key: Self.savedCaptureModeKey)
            guard capturePreference != oldValue else { return }
            handleTripodCaptureFormatChanged(profile: nil, reconfigured: true)
            captureService.setCapturePreference(capturePreference)
        }
    }

    let fieldGeometry: GPSField = .portable
    let publisher: CameraPublisher
    let captureService: CameraCaptureService

    private let client: CompanionClient
    private let poller: StatusPoller
    private let cameraAccess: any CameraAccessProviding
    private let captureSupportProvider: () -> CameraCaptureSupport
    private let defaults: UserDefaults
    private var activeConfiguration: CompanionConfiguration?
    private var connectionGeneration: UInt64 = 0
    private var captureGeneration: UInt64 = 0
    private var frameTask: Task<Void, Never>?
    private var publishRequestedAt = Date.distantFuture
    private(set) var isSceneActive = true

    init(
        client: CompanionClient = CompanionClient(),
        cameraAccess: any CameraAccessProviding = SystemCameraAccessProvider(),
        captureService: CameraCaptureService = CameraCaptureService(),
        captureSupportProvider: @escaping () -> CameraCaptureSupport = { CameraCaptureService.probeSupport() },
        motionMonitor: (any CameraMotionMonitoring)? = nil,
        calibrator: TripodGPSCalibrator = TripodGPSCalibrator(),
        defaults: UserDefaults = .standard,
        launchArguments: [String] = ProcessInfo.processInfo.arguments
    ) {
        self.client = client
        self.cameraAccess = cameraAccess
        self.captureService = captureService
        self.captureSupportProvider = captureSupportProvider
        self.motionMonitor = motionMonitor ?? SystemCameraMotionMonitor()
        self.tripodCalibrator = calibrator
        self.defaults = defaults
        self.poller = StatusPoller()
        self.publisher = CameraPublisher(transport: client)
        self.companionDiagnostics = CompanionDiagnostics(client: client)
        self.localTags = RobotTagMountStorage.load(from: defaults)
        self.hubURLInput = defaults.string(forKey: Self.savedHubURLKey) ?? ""
        self.selectedTheme = defaults.string(forKey: Self.themeKey).flatMap(OztonTheme.init(rawValue:)) ?? .ozton
        self.darkVariant = defaults.string(forKey: Self.variantKey).flatMap(CatppuccinDark.init(rawValue:)) ?? .mocha
        self.showFieldBoundary = defaults.object(forKey: Self.boundaryKey) as? Bool ?? true
        self.showTelemetryHUD = defaults.bool(forKey: Self.telemetryKey)
        self.detectRobotTags = defaults.bool(forKey: Self.tagsKey)
        self.selectedAccent = defaults.string(forKey: Self.savedAccentKey)
            .flatMap(OztonAccent.init(rawValue:)) ?? .gold
        self.selectedUnits = defaults.string(forKey: Self.savedUnitsKey)
            .flatMap(OztonUnits.init(rawValue:)) ?? .inches
        self.selectedAppearance = defaults.string(forKey: Self.savedAppearanceKey)
            .flatMap(OztonAppearance.init(rawValue:)) ?? .dark
        self.capturePreference = CameraCapturePreference.load(from: defaults, key: Self.savedCaptureModeKey)
        // Query authorization status without prompting at startup.
        self.cameraAvailability = cameraAccess.currentAvailability()
        self.pendingFieldScanLaunch = launchArguments.contains("--open-field-scan")
        #if DEBUG
        if launchArguments.contains("--record-diagnostics") {
            self.setDiagnosticsRecordingEnabled(true)
        }
        #endif
    }

    func presentPendingFieldScan(isSceneActive: Bool) {
        guard isSceneActive, pendingFieldScanLaunch else { return }
        pendingFieldScanLaunch = false
        isFieldScanPresented = true
    }

    private func setDiagnosticsRecordingEnabled(_ enabled: Bool) {
        guard enabled != isRecordingDiagnostics else { return }
        if enabled {
            let metalName = MTLCreateSystemDefaultDevice()?.name ?? "Unknown"
            _ = diagnosticsRecorder.startSession(metalDevice: metalName, fieldMap: fieldGeometry.identity)
            isRecordingDiagnostics = true
            captureService.setCollectDiagnostics(true)
        } else {
            captureService.setCollectDiagnostics(false)
            _ = diagnosticsRecorder.stopSession()
            isRecordingDiagnostics = false
        }
    }

    var isConnected: Bool { connectionState.isConnected }

    var connectedHostDisplay: String {
        activeConfiguration?.baseURL.host() ?? hubURLInput
    }

    var hasUsbSession: Bool {
        sessions.contains { $0.kind == .usb }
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
        return (0...0.5).contains(now.timeIntervalSince(frame.capturedAt))
    }

    /// Ozton Design Contract v2.1 `sendRequires`: ["connected", "valid", "fresh", "idle"].
    func canSendPose(now: Date = Date()) -> Bool {
        if case .calibrating = tripodState { return false }
        if case .invalidated = tripodState { return false }
        guard liveFrame?.analysis.pose?.fieldMap != nil,
              let exposure = liveFrame?.exposureUnixUs, exposure > (publisher.lastExposureUnixUs ?? 0) else { return false }
        return isConnected && !publisher.isPublishing
            && isCurrentPoseFresh(now: now)
            && sendPoseState != .sending
    }

    // MARK: - Hub Connection

    func connect(scanned code: CompanionPairingCode) async {
        hubURLInput = code.configuration.baseURL.absoluteString
        pairingTokenInput = code.configuration.token
        certificateFingerprintInput = code.fingerprint ?? ""
        await connect()
    }

    func connect() async {
        let configuration: CompanionConfiguration
        do {
            configuration = try CompanionConfiguration(
                rawBaseURL: hubURLInput,
                rawToken: pairingTokenInput,
                rawFingerprint: certificateFingerprintInput
            )
        } catch {
            pairingNotice = error.errorDescription ?? "Invalid Hub settings."
            return
        }

        clearSelection()
        pairingNotice = nil
        let generation = connectionGeneration
        hubURLInput = configuration.baseURL.absoluteString
        activeConfiguration = configuration
        pendingSave = true
        if configuration.tlsPin != nil { loadPairings() }
        pausedHubs.remove(configuration.baseURL)
        updatePresence()
        sendPoseState = .idle
        connectionState = .connecting
        statusErrorMessage = nil

        let succeeded = await refreshStatusOnce()
        if connectionGeneration == generation, isSceneActive, canRetry {
            startPolling()
            if succeeded { isHubSheetPresented = false }
        }
    }

    var canRetry: Bool {
        guard activeConfiguration != nil else { return false }
        if case .authorizationFailed = connectionState { return false }
        return true
    }

    private func loadPairings() {
        guard pairings == nil else { return }
        do {
            pairings = try HubPairing.load()
        } catch {
            pairingNotice = "Couldn’t read saved Hubs. Unlock your phone and try again."
        }
    }

    private func restoreHub() {
        loadPairings()
        let preferred = defaults.string(forKey: Self.savedHubURLKey)
        if let url = savedHubs.first(where: { $0.absoluteString == preferred }) ?? savedHubs.first {
            selectHub(url)
        }
    }

    func selectHub(_ url: URL) {
        guard let saved = pairings?.hubs.first(where: { $0.baseURL == url }) else { return }
        clearSelection(clearToken: true)
        pausedHubs.remove(url)
        pairingNotice = nil
        hubURLInput = url.absoluteString
        activeConfiguration = saved
        isHubSheetPresented = false
        connectionState = .connecting
        updatePresence()
        startPolling(immediate: true)
    }

    func forgetHub(_ url: URL) {
        guard var updated = pairings else { return }
        updated.forget(url)
        do {
            try updated.save()
            pairings = updated
            if selectedHub == url { clearSelection(clearToken: true) }
            if defaults.string(forKey: Self.savedHubURLKey) == url.absoluteString {
                defaults.removeObject(forKey: Self.savedHubURLKey)
            }
            if hubURLInput == url.absoluteString { hubURLInput = "" }
            pausedHubs.remove(url)
            updatePresence()
            Task { [client] in await client.release(url) }
            pairingNotice = nil
        } catch {
            pairingNotice = "Couldn’t remove the saved pairing. Unlock your phone and try again."
        }
    }

    private func updatePresence() {
        let idle = (pairings?.hubs ?? []).filter {
            isSceneActive && $0.baseURL != selectedHub && !pausedHubs.contains($0.baseURL)
        }
        let wanted = Set(idle.map(\.baseURL))
        for url in Set(presence.keys).subtracting(wanted) {
            presence.removeValue(forKey: url)?.cancel()
            onlineHubs.remove(url)
        }
        for hub in idle where presence[hub.baseURL] == nil {
            let url = hub.baseURL
            presence[url] = Task { [weak self, client] in
                var delay = 1
                while !Task.isCancelled, self != nil {
                    do {
                        let feed = try await client.packets(hub, view: nil, presenceOnly: true)
                        for try await _ in feed {
                            guard !Task.isCancelled, let self else { return }
                            if !self.onlineHubs.contains(url) { self.onlineHubs.insert(url) }
                            delay = 1
                        }
                    } catch let error as CompanionError where error.isAuthorizationFailure {
                        guard !Task.isCancelled else { return }
                        self?.onlineHubs.remove(url)
                        return
                    } catch {
                        // Retry offline Hubs independently without delaying the selected Hub.
                    }
                    guard !Task.isCancelled else { return }
                    self?.onlineHubs.remove(url)
                    try? await Task.sleep(for: .seconds(delay))
                    delay = min(delay * 2, 30)
                }
            }
        }
    }

    func monitor<T: Decodable & Sendable>(_ path: String) async throws -> T {
        guard isConnected, let configuration = activeConfiguration else { throw CancellationError() }
        let generation = connectionGeneration
        let value: T = try await client.monitor(configuration, path: path)
        guard isConnected, connectionGeneration == generation else { throw CancellationError() }
        return value
    }

    private func clearMCPRequests() {
        approvalRevision &+= 1
        controls = false
        agents = []
        approvalsEnabled = false
        mcpRequests = []
        decidingRequest = nil
        decisionNotice = nil
    }

    func decide(_ request: MCPRequest, allow: Bool) async {
        guard isSceneActive, isConnected, let configuration = activeConfiguration,
              configuration.tlsPin != nil, decidingRequest == nil,
              mcpRequests.contains(request) else { return }
        let revision = approvalRevision
        decidingRequest = request.id
        decisionNotice = nil
        let notice: String
        do {
            try await client.decide(configuration, id: request.id, allow: allow)
            notice = allow ? "Connection allowed." : "Connection denied."
        } catch CompanionError.staleSequence {
            notice = "Request expired or already answered."
        } catch {
            notice = "Hub didn’t confirm the decision. Check pending requests again."
        }
        guard revision == approvalRevision else { return }
        // Ignore status polls started before the acknowledgment. Never resend
        // an uncertain decision without another explicit user action.
        approvalRevision &+= 1
        mcpRequests.removeAll { $0.id == request.id }
        decidingRequest = nil
        decisionNotice = notice
    }

    func disconnectHub(_ url: URL) {
        pausedHubs.insert(url)
        if selectedHub == url { clearSelection(clearToken: true) }
        updatePresence()
    }

    func disconnect() {
        if let selectedHub { disconnectHub(selectedHub) }
    }

    private func clearSelection(clearToken: Bool = false) {
        stopStreamingToHub()
        poller.stop()
        companionDiagnostics.stop()
        connectionGeneration &+= 1
        activeConfiguration = nil
        motionMesh = nil
        motion = false
        paper = false
        streaming = false
        sessions = []
        jobs = nil
        batches = []
        pendingSave = false
        schemaVersion = nil
        lastStatusUpdatedAt = nil
        statusErrorMessage = nil
        sendPoseState = .idle
        connectionState = .disconnected
        if clearToken {
            pairingTokenInput = ""
            certificateFingerprintInput = ""
        }
    }

    func refreshCameraAvailability() {
        cameraAvailability = cameraAccess.currentAvailability()
    }

    func refreshCameraSupport() {
        captureSupport = captureSupportProvider()
    }

    func updateInterfaceOrientation(_ orientation: CGImagePropertyOrientation) {
        if overlay.orientation != orientation {
            overlay = ScannerOverlayState(orientation: orientation)
            handleTripodOrientationChanged(orientation)
        }
        captureService.setOrientation(orientation)
    }

    /// Effective robot tag mounts: prefers Hub-synced tags when connected and configured,
    /// falling back to the phone-local mount when offline or when Hub has no tags placed.
    var activeRobotTagMounts: [ChassisTagMount] {
        if isConnected, !syncedHubRobotTags.isEmpty {
            return syncedHubRobotTags
        }
        return localTags
    }

    var isUsingHubSyncedRobotTags: Bool {
        isConnected && !syncedHubRobotTags.isEmpty
    }

    func updateLocalTags(_ mounts: [ChassisTagMount]) {
        guard mounts != localTags, mounts.allSatisfy(\.isValid),
              Set(mounts.map(\.id)).count == mounts.count else { return }
        localTags = mounts
        RobotTagMountStorage.save(mounts, to: defaults)
        if !isUsingHubSyncedRobotTags { rotateRobotTagSession() }
    }

    func sendFeedback(_ feedback: ViewFeedback) async throws {
        guard isConnected, isSceneActive, feedback.view.revision == robotRevision,
              let configuration = activeConfiguration else { throw CancellationError() }
        try await client.send(configuration, path: "feedback", body: feedback)
    }

    func liveFrames(_ view: RobotViewRequest) async throws -> CompanionStream.Feed {
        guard isConnected, isSceneActive, view.revision == robotRevision, let configuration = activeConfiguration else {
            throw CancellationError()
        }
        return try await client.packets(configuration, view: view)
    }

    func control(_ command: FieldControl) async throws {
        guard isConnected, isSceneActive, controls, let configuration = activeConfiguration else {
            throw CancellationError()
        }
        let generation = connectionGeneration
        try await client.send(configuration, path: "control", body: command)
        guard generation == connectionGeneration else { throw CancellationError() }
    }

    func robotView(_ view: RobotViewRequest) async throws -> RobotReply {
        guard isConnected, view.revision == robotRevision, let configuration = activeConfiguration else {
            throw CancellationError()
        }
        if let cached = robotFrames.lookup(view) { return .frame(cached) }
        let generation = connectionGeneration
        let reply = try await client.robot(configuration, view: view)
        try Task.checkCancellation()
        guard isConnected, connectionGeneration == generation, view.revision == robotRevision else {
            throw CancellationError()
        }
        if case .frame(let frame) = reply { robotFrames.insert(frame) }
        return reply
    }

    private func rotateRobotTagSessionIfNeeded() {
        let mounts = activeRobotTagMounts
        let enabled = effectiveDetectRobotTags
        if enabled && !mounts.isEmpty {
            if robotTagSessionID == nil { rotateRobotTagSession() }
            captureService.setRobotTagMounts(mounts, sessionID: robotTagSessionID)
        } else {
            captureService.setRobotTagMounts(enabled ? mounts : [], sessionID: nil)
        }
    }

    private func rotateRobotTagSession() {
        referenceGate.reset()
        let mounts = activeRobotTagMounts
        if !mounts.isEmpty {
            let sessionID = UUID()
            robotTagSessionID = sessionID
            captureService.setRobotTagMounts(mounts, sessionID: sessionID)
        } else {
            robotTagSessionID = nil
            captureService.setRobotTagMounts([], sessionID: nil)
        }
    }

    private var eligibleRobotTagSession: UUID? {
        guard effectiveDetectRobotTags, isConnected, !activeRobotTagMounts.isEmpty else { return nil }
        return robotTagSessionID
    }

    private func takeRobotReference(_ reference: RobotReference?, exposure: Int64?) -> RobotReference? {
        let session = eligibleRobotTagSession
        return referenceGate.take(reference, exposure: exposure, sessionID: session)
    }

    private func isRobotReferenceEligible(_ lockID: String) -> Bool {
        eligibleRobotTagSession?.uuidString.lowercased() == lockID
    }

    // MARK: - Explicit Fresh Send Pose

    func sendCurrentPose() async {
        guard let configuration = activeConfiguration, canSendPose(),
              let frame = liveFrame, let pose = frame.analysis.pose, let exposure = frame.exposureUnixUs else { return }
        let generation = connectionGeneration
        let captureGeneration = self.captureGeneration
        let capturedAt = frame.capturedAt
        let reference = frame.robotReference
        sendPoseState = .sending

        do {
            try await publisher.sendManualPose(configuration: configuration) { [weak self] in
                guard let self, self.connectionGeneration == generation, self.captureGeneration == captureGeneration,
                      self.isConnected,
                      (0...0.5).contains(Date().timeIntervalSince(capturedAt)) else { return nil }
                guard let sequence = self.publisher.claimManualSequence(at: configuration.baseURL, exposure: exposure) else { return nil }
                return pose.asPoseObservation(
                    sequence: sequence, captureTimeUnixUs: exposure,
                    robotReference: self.takeRobotReference(reference, exposure: exposure)
                )
            }
            guard connectionGeneration == generation, self.captureGeneration == captureGeneration else { return }
            sendPoseState = .acknowledged(Date())
        } catch is CancellationError {
            guard connectionGeneration == generation, self.captureGeneration == captureGeneration else { return }
            sendPoseState = .idle
        } catch let error as CompanionError {
            guard connectionGeneration == generation, self.captureGeneration == captureGeneration else { return }
            let message = error.errorDescription ?? "Hub rejected pose upload."
            if error.isAuthorizationFailure {
                stopStreamingToHub(reason: message)
                poller.stop()
                companionDiagnostics.stop()
                connectionState = .authorizationFailed(message)
            }
            sendPoseState = .failed(message)
        } catch {
            guard connectionGeneration == generation, self.captureGeneration == captureGeneration else { return }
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

        captureService.setVisionMode(.gps)
        captureService.setDetectRobotTags(effectiveDetectRobotTags)
        rotateRobotTagSessionIfNeeded()
        captureService.setCollectDiagnostics(isRecordingDiagnostics)

        let (frames, continuation) = Self.cameraFrameStream()
        frameTask = Task { [weak self] in
            for await frame in frames {
                guard let self, self.captureGeneration == generation, !Task.isCancelled else { return }
                guard frame.id > (self.liveFrame?.id ?? 0) else { continue }
                self.processIncomingCameraFrame(frame)
            }
        }
        do {
            try await captureService.start(
                preference: capturePreference,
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
            companionDiagnostics.record(.info, .scanner, "Field scan started")
        } catch {
            stopCameraPreview(reason: error.localizedDescription)
        }
    }

    static func cameraFrameStream() -> (AsyncStream<LiveCameraFrame>, AsyncStream<LiveCameraFrame>.Continuation) {
        // These are completed analyses without camera buffers. Keep a bounded
        // burst so a UI stall can't replace a good tag fix with the next miss.
        AsyncStream.makeStream(
            of: LiveCameraFrame.self,
            bufferingPolicy: .bufferingNewest(CompanionProtocol.maxPosesPerBatch)
        )
    }

    func stopCameraPreview(reason: String? = nil) {
        if isPreviewing { companionDiagnostics.record(.info, .scanner, "Field scan stopped") }
        if reason == nil {
            resetTripodStateOnExit()
        } else if isTripodCalibrating || isTripodTrackingLocked {
            invalidateTripodCalibration(isSceneActive ? .captureStopped : .appBackgrounded)
        }
        referenceGate.reset()
        captureGeneration &+= 1
        stopStreamingToHub(reason: reason)
        captureService.stop()
        frameTask?.cancel()
        frameTask = nil
        liveFrame = nil
        captureProfile = nil
        overlay.clear()
        lastLocalizedAt = nil
        isPreviewing = false
        sendPoseState = .idle
        if isRecordingDiagnostics {
            setDiagnosticsRecordingEnabled(false)
        }
        cameraStatusNote = reason
    }

    func startCameraPublishing() async {
        guard activeConfiguration != nil, isConnected else { return }
        let generation = connectionGeneration
        if !isPreviewing {
            await startCameraPreview()
        }
        guard isPreviewing, isSceneActive, connectionGeneration == generation, isConnected else { return }
        startPoseStreamIfConnected()
    }

    func updateTripodState(_ state: TripodCalibrationState) {
        tripodState = state
    }

    func resetReferenceGate() {
        referenceGate.reset()
    }

    func resetSendPoseState() {
        sendPoseState = .idle
    }

    func clearTransientFrameState() {
        liveFrame = nil
        overlay.clear()
        lastLocalizedAt = nil
    }

    func applyLiveFrame(_ frame: LiveCameraFrame, updateOverlay: Bool) {
        liveFrame = frame
        guard updateOverlay else {
            overlay.clear()
            lastLocalizedAt = nil
            return
        }
        overlay.observe(frame, presentedAt: .now)
        if frame.analysis.pose != nil {
            lastLocalizedAt = frame.capturedAt
        }
    }

    func recordFrameDiagnosticsIfEnabled(_ frame: LiveCameraFrame) {
        guard isRecordingDiagnostics else { return }
        diagnosticsRecorder.record(
            frame: frame,
            showFieldBoundary: showFieldBoundary,
            isPoseFresh: isCurrentPoseFresh(now: frame.capturedAt)
        )
    }

    func submitLiveFrameIfPublishing(_ frame: LiveCameraFrame) {
        guard isConnected, publisher.isPublishing, frame.capturedAt >= publishRequestedAt else { return }
        let pose = frame.analysis.pose
        let reference = frame.robotReference
        let exposure = frame.exposureUnixUs
        let expectedCalibrationID = tripodCalibrationID
        let takeReference: @MainActor () -> RobotReference? = { [weak self] in
            guard let self, self.tripodCalibrationID == expectedCalibrationID else { return nil }
            return self.takeRobotReference(reference, exposure: exposure)
        }
        if let pose {
            publisher.submitPoseObservation(
                pose, capturedAt: frame.capturedAt, captureTimeUnixUs: exposure,
                takeRobotReference: takeReference
            )
        }
    }

    func startPoseStreamIfConnected() {
        guard isConnected, isSceneActive, let configuration = activeConfiguration else { return }
        publishRequestedAt = Date()
        _ = publisher.start(
            configuration: configuration,
            isRobotReferenceVerified: { [weak self] lockID in self?.isRobotReferenceEligible(lockID) == true }
        ) { [weak self] error in
            self?.handlePublisherAuthorizationFailure(error)
        }
    }

    func syncRobotTagSessionForCurrentState() {
        rotateRobotTagSessionIfNeeded()
    }

    func rotateRobotTagSessionForTripodChange() {
        rotateRobotTagSession()
    }

    func recordTripodDiagnostic(_ level: CameraDiagnosticEvent.Level, _ message: String) {
        companionDiagnostics.record(level, .scanner, message)
    }

    private func handlePublisherAuthorizationFailure(_ error: CompanionError) {
        poller.stop()
        companionDiagnostics.stop()
        connectionState = .authorizationFailed(
            error.errorDescription ?? "Hub rejected the pairing token."
        )
    }

    func stopStreamingToHub(reason: String? = nil) {
        publisher.stop(reason: reason)
    }

    func handleScenePhaseChange(isActive: Bool) {
        isSceneActive = isActive
        updatePresence()
        if isActive {
            refreshCameraAvailability()
            if !restoredPairing || (pairings == nil && activeConfiguration == nil) {
                restoredPairing = true
                if activeConfiguration == nil { restoreHub() }
            } else if canRetry {
                startPolling(immediate: true)
            }
        } else {
            motionMesh = nil
            poller.stop()
            clearMCPRequests()
            if isPreviewing || isCameraStarting {
                stopCameraPreview(reason: "Camera paused when Ozton left the foreground.")
            }
        }
    }

    // MARK: - Private Helpers

    private func apply(_ status: HubStatus, configuration: CompanionConfiguration, revision: Int) {
        let wasConnected = isConnected
        let previousHubTags = syncedHubRobotTags
        motion = status.motion == true && configuration.tlsPin != nil
        if !motion || robotRevision != status.robotRevision { motionMesh = nil }
        paper = status.paper == true
        streaming = status.streaming == true
        controls = status.controls == true && configuration.tlsPin != nil && isSceneActive
        approvalsEnabled = status.mcpRequests != nil && configuration.tlsPin != nil && isSceneActive
        agents = approvalsEnabled ? status.agents ?? [] : []
        schemaVersion = status.schemaVersion
        sessions = status.sessions
        jobs = status.jobs
        if revision == approvalRevision, isSceneActive, configuration.tlsPin != nil {
            mcpRequests = status.mcpRequests ?? []
        }
        batches = status.batches ?? []
        if pendingSave {
            pendingSave = false
            do {
                guard var updated = pairings else { throw CompanionError.invalidResponse }
                try updated.remember(configuration)
                try updated.save()
                pairings = updated
                pairingNotice = nil
            } catch {
                pairingNotice = "Connected for this session. To save a pairing, scan a pinned HTTPS code with your phone unlocked."
            }
            pairingTokenInput = ""
            certificateFingerprintInput = ""
            isHubSheetPresented = false
        }
        if robotRevision != status.robotRevision {
            robotRevision = status.robotRevision
        }
        syncedHubRobotTags = status.validRobotTags
        lastStatusUpdatedAt = Date()
        statusErrorMessage = nil
        if !wasConnected {
            defaults.set(configuration.baseURL.absoluteString, forKey: Self.savedHubURLKey)
        }
        if !companionDiagnostics.isPaired {
            companionDiagnostics.start(configuration: configuration, cameraID: publisher.cameraID)
            companionDiagnostics.record(.info, .connection, "Hub paired")
        }
        connectionState = .connected
        if syncedHubRobotTags != previousHubTags || (!wasConnected && !syncedHubRobotTags.isEmpty) {
            rotateRobotTagSession()
        }
    }

    private func followEvents() async {
        guard streaming, isConnected, let configuration = activeConfiguration else { return }
        let generation = connectionGeneration
        do {
            let stream = try await client.packets(configuration, view: nil)
            var revision = approvalRevision
            for try await packet in stream {
                guard !Task.isCancelled, generation == connectionGeneration, isSceneActive else { return }
                let status = try JSONDecoder().decode(HubStatus.self, from: packet.metadata)
                apply(status, configuration: configuration, revision: revision)
                revision = approvalRevision
            }
        } catch {
            // Revalidate with the regular status endpoint after any interrupted feed.
        }
        guard !Task.isCancelled, generation == connectionGeneration else { return }
        _ = await refreshStatusOnce()
    }

    private func startPolling(immediate: Bool = false) {
        poller.start(immediate: immediate || streaming) { [weak self] in
            guard let self else { return }
            if !self.streaming || !self.isConnected {
                _ = await self.refreshStatusOnce()
            }
            await self.followEvents()
        }
    }

    private func refreshStatusOnce() async -> Bool {
        guard let configuration = activeConfiguration else { return false }
        let generation = connectionGeneration
        let revision = approvalRevision
        do {
            let id = pairings?.cameraID ?? publisher.cameraID
            let status = try await client.fetchStatus(configuration: configuration, cameraID: id)
            guard !Task.isCancelled, connectionGeneration == generation else { return false }
            publisher.selectCamera(id, at: configuration.baseURL, lastSequence: status.cameraSequence)
            apply(status, configuration: configuration, revision: revision)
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
            stopStreamingToHub(reason: message)
            if error.stopsPublishing {
                poller.stop()
                companionDiagnostics.stop()
                connectionState = .authorizationFailed(message)
            } else {
                connectionState = .error(message)
            }
            return false
        } catch {
            guard connectionGeneration == generation else { return false }
            let message = "Unable to reach Hub."
            statusErrorMessage = message
            stopStreamingToHub(reason: message)
            connectionState = .error(message)
            return false
        }
    }

    private func handleCaptureEvent(_ event: CameraCaptureEvent) {
        switch event {
        case .interrupted(let reason):
            companionDiagnostics.record(.warning, .capture, "Capture interrupted")
            invalidateTripodCalibration(.captureInterrupted)
            stopCameraPreview(reason: reason)
        case .interruptionEnded:
            break
        case .formatSelected(let profile, _, let reconfigured):
            if reconfigured {
                referenceGate.reset()
                handleTripodCaptureFormatChanged(profile: profile, reconfigured: true)
            }
            captureProfile = profile
            cameraStatusNote = nil
            let detail = reconfigured ? " (reconfigured)" : ""
            companionDiagnostics.record(.info, .capture, "\(profile.label)\(detail)")
            liveFrame = nil
            overlay.clear()
            lastLocalizedAt = nil
        case .conditionChanged(let issue):
            if issue == .calibration, isTripodTrackingLocked {
                invalidateTripodCalibration(.intrinsicsUnavailable)
            }
            cameraStatusNote = issue?.rawValue
            let label = captureProfile?.label ?? "Capture"
            if let issue {
                companionDiagnostics.record(.warning, .capture, "\(label) (\(issue.rawValue))")
            } else {
                companionDiagnostics.record(.info, .capture, "\(label) (recovered)")
            }
        case .runtimeError(let message):
            companionDiagnostics.record(.error, .capture, "Capture failed")
            invalidateTripodCalibration(.captureInterrupted)
            stopCameraPreview(reason: message)
        case .scannerSummary(let summary):
            companionDiagnostics.record(.info, .scanner, summary)
        }
    }
}
