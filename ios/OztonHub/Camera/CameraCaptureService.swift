import AVFoundation
import Foundation
import ImageIO
import os

/// Lifecycle, error, and diagnostics events reported by `CameraCaptureService`.
enum CameraCaptureEvent: Sendable {
    case interrupted(reason: String)
    case interruptionEnded
    case runtimeError(String)
    case formatSelected(CameraCaptureProfile, preference: CameraCapturePreference, reconfigured: Bool)
    case rateChanged(CameraCaptureProfile)
    case conditionChanged(CameraCaptureIssue?)
    case scannerSummary(String)
}

/// Owns the live preview, calibrated capture, and bounded Metal analysis pipeline.
/// Capture dimensions stay fixed during a scan until deliberate reconfiguration.
final class CameraCaptureService: @unchecked Sendable {
    let session: AVCaptureSession
    private let delivery: CameraFrameDelivery

    private let sessionQueue = DispatchQueue(label: "best.eli.oztonhub.camera.session")
    private let logger = Logger(subsystem: "best.eli.oztonhub", category: "Capture")
    private let videoOutput = AVCaptureVideoDataOutput()

    private var device: AVCaptureDevice?
    private var formats: [CameraCaptureFormat] = [] // sessionQueue
    private var availableModes: [CameraCaptureMode] = [] // sessionQueue
    private var activePreference: CameraCapturePreference = .automatic // sessionQueue
    private var cadenceIssue: CameraCaptureIssue? // sessionQueue
    private var nominalDuration: CMTime = .invalid // sessionQueue
    private var recovery: (duration: CMTime, work: DispatchWorkItem)? // sessionQueue
    private var pressureLevel: AVCaptureDevice.SystemPressureState.Level = .nominal // sessionQueue
    private var activeCondition: CameraCaptureIssue? // sessionQueue
    private var notifications: [NSObjectProtocol] = []
    private var pressure: NSKeyValueObservation? // sessionQueue

    private var generation: UInt64 = 0 // sessionQueue

    private struct Handlers: Sendable {
        var frame: @Sendable (LiveCameraFrame) -> Void
        var event: @Sendable (CameraCaptureEvent) -> Void
    }

    private let handlers = OSAllocatedUnfairLock<Handlers?>(initialState: nil)

    init() {
        let session = AVCaptureSession()
        self.session = session
        self.delivery = CameraFrameDelivery(session: session)
    }

    deinit {
        removeObservers()
    }

    static func probeSupport() -> CameraCaptureSupport {
        guard let camera = AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back) else {
            return CameraCaptureSupport(
                isProbed: true,
                hasRearWideCamera: false,
                availableModes: [],
                unavailableReason: "No rear wide-angle camera is available on this device."
            )
        }
        let modes = CameraCaptureFormat.supportedModes(for: camera)
        return CameraCaptureSupport(
            isProbed: true,
            hasRearWideCamera: true,
            availableModes: modes,
            unavailableReason: modes.isEmpty ? "No supported capture modes were reported by the rear camera." : nil
        )
    }

    func setOrientation(_ orientation: CGImagePropertyOrientation) { delivery.setOrientation(orientation) }
    func setDetectRobotTags(_ enabled: Bool) { delivery.setDetectRobotTags(enabled) }
    func setCollectDiagnostics(_ enabled: Bool) { delivery.setCollectDiagnostics(enabled) }
    func setRobotTagMounts(_ mounts: [ChassisTagMount], sessionID: UUID?) {
        delivery.setRobotTagMounts(mounts, sessionID: sessionID)
    }
    func setVisionMode(_ mode: FieldVisionMode) {
        delivery.setVisionMode(mode)
    }

    /// Deliberately updates the desired capture mode. If a scan is actively running,
    /// the session is reconfigured cleanly rather than changing dimensions mid-stream.
    func setCapturePreference(_ preference: CameraCapturePreference) {
        sessionQueue.async { [weak self] in
            guard let self else { return }
            let changed = self.activePreference != preference
            self.activePreference = preference
            guard changed, self.session.isRunning, self.handlers.withLock({ $0 != nil }) else { return }
            do {
                try self.startConfiguredFormat(preference: preference, reconfigured: true)
            } catch {
                let report = self.handlers.withLock { $0?.event }
                self.stopOnSessionQueue()
                report?(.runtimeError(error.localizedDescription))
            }
        }
    }

    func start(
        preference: CameraCapturePreference = .automatic,
        onFrame: @escaping @Sendable (LiveCameraFrame) -> Void,
        onEvent: @escaping @Sendable (CameraCaptureEvent) -> Void
    ) async throws {
        try await withCheckedThrowingContinuation { (continuation: CheckedContinuation<Void, any Error>) in
            sessionQueue.async { [weak self] in
                guard let self else {
                    continuation.resume(
                        throwing: CompanionError.networkFailure("Camera service released.")
                    )
                    return
                }
                do {
                    try self.configureIfNeeded()
                    self.handlers.withLock { $0 = Handlers(frame: onFrame, event: onEvent) }
                    self.registerObserversIfNeeded()
                    let preferenceChanged = self.activePreference != preference
                    self.activePreference = preference
                    if !self.session.isRunning || preferenceChanged {
                        try self.startConfiguredFormat(
                            preference: preference,
                            reconfigured: self.session.isRunning
                        )
                    }
                    continuation.resume()
                } catch {
                    self.stopOnSessionQueue()
                    continuation.resume(throwing: error)
                }
            }
        }
    }

    func stop() {
        sessionQueue.async { [weak self] in self?.stopOnSessionQueue() }
    }

    private func stopOnSessionQueue() {
        delivery.setVisionMode(.gps)
        delivery.end()
        recovery?.work.cancel()
        recovery = nil
        handlers.withLock { $0 = nil }
        cadenceIssue = nil
        activeCondition = nil
        removeObservers()
        if session.isRunning { session.stopRunning() }
    }

    private func configureIfNeeded() throws {
        guard device == nil else { return }
        guard let camera = AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back) else {
            throw CaptureError.unavailable("No rear wide-angle camera is available.")
        }
        let input = try AVCaptureDeviceInput(device: camera)
        session.beginConfiguration()
        defer { session.commitConfiguration() }
        guard session.canAddInput(input) else {
            throw CaptureError.configurationFailed("Unable to attach camera input.")
        }
        session.addInput(input)
        guard session.canAddOutput(videoOutput) else {
            session.removeInput(input)
            throw CaptureError.configurationFailed("Unable to attach camera output.")
        }
        videoOutput.alwaysDiscardsLateVideoFrames = true
        videoOutput.automaticallyConfiguresOutputBufferDimensions = false
        videoOutput.deliversPreviewSizedOutputBuffers = false
        delivery.attach(to: videoOutput)
        session.addOutput(videoOutput)
        device = camera
        let candidates = CameraCaptureFormat.candidates(for: camera)
        formats = candidates
        availableModes = CameraCaptureFormat.supportedModes(in: candidates)
    }

    private func startConfiguredFormat(
        preference: CameraCapturePreference,
        reconfigured: Bool
    ) throws {
        guard let device else { throw CaptureError.unavailable("Camera is unavailable.") }
        let allowedModes = try preference.orderedModes(from: availableModes)

        delivery.setVisionMode(.gps)
        delivery.end()
        recovery?.work.cancel()
        recovery = nil
        if session.isRunning { session.stopRunning() }

        for mode in allowedModes {
            let matching = CameraCaptureFormat.candidates(matching: mode, in: formats)
            for candidate in matching {
                if var profile = try candidate.apply(to: device, session: session, output: videoOutput) {
                    profile.requestedFPS = mode.fps
                    nominalDuration = candidate.duration
                    beginDelivery(profile: profile, preference: preference, reconfigured: reconfigured)
                    return
                }
            }
        }

        switch preference {
        case .explicit(let requested):
            throw CaptureError.unavailable(
                "Requested \(requested.label) does not support calibrated camera frames on this device."
            )
        case .automatic:
            throw CaptureError.unavailable("No supported format delivers calibrated camera frames.")
        }
    }

    private func beginDelivery(
        profile: CameraCaptureProfile,
        preference: CameraCapturePreference,
        reconfigured: Bool
    ) {
        guard let handler = handlers.withLock({ $0 }) else { return }
        generation &+= 1
        cadenceIssue = nil
        pressureLevel = device?.systemPressureState.level ?? .nominal
        activeCondition = nil
        delivery.begin(
            generation: generation,
            profile: profile,
            resetCounters: true,
            onFrame: handler.frame,
            onSummary: { handler.event(.scannerSummary($0)) }
        ) { [weak self] issue, generation in
            self?.updateCadenceIssue(issue, generation: generation)
        }
        let reason = reconfigured ? "reconfigured" : "startup"
        logger.notice(
            "Selected \(profile.label, privacy: .public), pixel format \(profile.pixelFormat), preference: \(preference.storageKey, privacy: .public), reason: \(reason, privacy: .public)"
        )
        handler.event(.formatSelected(profile, preference: preference, reconfigured: reconfigured))
        publishEffectiveConditionIfChanged(handler: handler.event)
        refreshRate()
        session.startRunning()
    }

    private func updateCadenceIssue(_ issue: CameraCaptureIssue?, generation: UInt64) {
        sessionQueue.async { [weak self] in
            guard let self, self.delivery.activeGeneration == generation else { return }
            self.cadenceIssue = issue
            if let report = self.handlers.withLock({ $0?.event }) {
                self.publishEffectiveConditionIfChanged(handler: report)
            }
        }
    }

    private func scheduleRateUpdate() {
        sessionQueue.async { [weak self] in self?.refreshRate() }
    }

    private func refreshRate(recoveringTo approved: CMTime? = nil) {
        guard let device, var profile = delivery.activeProfile,
              let requested = profile.requestedFPS, let handler = handlers.withLock({ $0?.event }) else { return }
        pressureLevel = device.systemPressureState.level
        defer { publishEffectiveConditionIfChanged(handler: handler) }
        let process = ProcessInfo.processInfo
        let target = CameraRateLimit.target(
            requested: requested, thermal: process.thermalState,
            lowPower: process.isLowPowerModeEnabled, pressure: pressureLevel
        )
        let duration = target == requested ? nominalDuration : CameraRateLimit.duration(
            target: target, nominal: nominalDuration,
            ranges: device.activeFormat.videoSupportedFrameRateRanges.map { $0.minFrameDuration...$0.maxFrameDuration }
        )
        let current = device.activeVideoMinFrameDuration
        if duration < current && approved == nil && recovery?.duration == duration { return }
        recovery?.work.cancel()
        recovery = nil
        guard duration != current else { return }
        // Repeated pressure notifications must neither shorten nor extend the recovery window.
        if duration < current && approved != duration {
            let work = DispatchWorkItem { [weak self] in self?.refreshRate(recoveringTo: duration) }
            recovery = (duration, work)
            sessionQueue.asyncAfter(deadline: .now() + 20, execute: work)
            return
        }
        do {
            try device.lockForConfiguration()
            defer { device.unlockForConfiguration() }
            // Widen the fixed interval before narrowing it to avoid inverted bounds.
            if duration > current {
                device.activeVideoMaxFrameDuration = duration
                device.activeVideoMinFrameDuration = duration
            } else {
                device.activeVideoMinFrameDuration = duration
                device.activeVideoMaxFrameDuration = duration
            }
            let seconds = device.activeVideoMinFrameDuration.seconds
            guard seconds.isFinite, seconds > 0 else {
                logger.error("Camera reported an invalid frame duration")
                return
            }
            profile.fps = 1 / seconds
        } catch {
            logger.error("Cannot adjust camera frame rate: \(error.localizedDescription, privacy: .public)")
            return
        }
        delivery.updateProfile(profile)
        cadenceIssue = nil
        handler(.rateChanged(profile))
    }

    private func publishEffectiveConditionIfChanged(handler: @Sendable (CameraCaptureEvent) -> Void) {
        let pressureIssue: CameraCaptureIssue? = switch pressureLevel {
        case .serious: .pressure
        case .critical, .shutdown: .criticalPressure
        default: nil
        }
        let next = CameraCaptureIssue.effective(cadence: cadenceIssue, pressure: pressureIssue)
        guard next != activeCondition else { return }
        activeCondition = next
        if let next {
            logger.notice("Capture condition: \(next.rawValue, privacy: .public)")
        } else {
            logger.notice("Capture condition cleared")
        }
        handler(.conditionChanged(next))
    }

    private func registerObserversIfNeeded() {
        guard notifications.isEmpty else { return }
        let center = NotificationCenter.default

        let interrupted = center.addObserver(
            forName: AVCaptureSession.wasInterruptedNotification,
            object: session,
            queue: nil
        ) { [weak self] notification in
            let reasonDescription = Self.interruptionReason(from: notification)
            self?.handlers.withLock { $0?.event }?(.interrupted(reason: reasonDescription))
        }

        let interruptionEnded = center.addObserver(
            forName: AVCaptureSession.interruptionEndedNotification,
            object: session,
            queue: nil
        ) { [weak self] _ in
            self?.handlers.withLock { $0?.event }?(.interruptionEnded)
        }

        let runtimeError = center.addObserver(
            forName: AVCaptureSession.runtimeErrorNotification,
            object: session,
            queue: nil
        ) { [weak self] notification in
            let detail = (notification.userInfo?[AVCaptureSessionErrorKey] as? NSError)?.localizedDescription
            let message = detail.map { "Camera capture runtime error: \($0)" }
                ?? "Camera capture encountered a runtime error."
            self?.handlers.withLock { $0?.event }?(.runtimeError(message))
        }

        let thermal = center.addObserver(
            forName: ProcessInfo.thermalStateDidChangeNotification, object: nil, queue: nil
        ) { [weak self] _ in self?.scheduleRateUpdate() }
        let power = center.addObserver(
            forName: .NSProcessInfoPowerStateDidChange, object: nil, queue: nil
        ) { [weak self] _ in self?.scheduleRateUpdate() }
        notifications = [interrupted, interruptionEnded, runtimeError, thermal, power]
        pressure = device?.observe(\.systemPressureState, options: [.new]) { [weak self] _, _ in
            self?.scheduleRateUpdate()
        }
    }

    private func removeObservers() {
        let center = NotificationCenter.default
        for token in notifications {
            center.removeObserver(token)
        }
        notifications.removeAll()
        pressure = nil
    }

    private static func interruptionReason(from notification: Notification) -> String {
        guard let rawValue = notification.userInfo?[AVCaptureSessionInterruptionReasonKey] as? Int,
              let reason = AVCaptureSession.InterruptionReason(rawValue: rawValue)
        else {
            return "Camera session was interrupted."
        }
        switch reason {
        case .videoDeviceNotAvailableInBackground:
            return "Camera paused in background."
        case .videoDeviceNotAvailableWithMultipleForegroundApps:
            return "Camera unavailable while sharing the screen."
        case .videoDeviceInUseByAnotherClient:
            return "Camera is in use by another app."
        case .audioDeviceInUseByAnotherClient:
            return "Camera session interrupted by audio routing."
        case .videoDeviceNotAvailableDueToSystemPressure:
            return "Camera paused due to thermal or system pressure."
        default:
            return "Camera session was interrupted."
        }
    }

    enum CaptureError: LocalizedError {
        case unavailable(String)
        case configurationFailed(String)

        var errorDescription: String? {
            switch self {
            case .unavailable(let message), .configurationFailed(let message):
                message
            }
        }
    }
}
