import AVFoundation
import Foundation
import ImageIO
import os

/// Lifecycle, error, and diagnostics events reported by `CameraCaptureService`.
enum CameraCaptureEvent: Sendable {
    case interrupted(reason: String)
    case interruptionEnded
    case runtimeError(String)
    case formatChanged(CameraCaptureProfile, reason: CameraFallbackReason?)
    case scannerSummary(String)
}

/// Owns the live preview, calibrated capture, and bounded Metal analysis pipeline.
final class CameraCaptureService: @unchecked Sendable {
    let session: AVCaptureSession
    private let delivery: CameraFrameDelivery

    private let sessionQueue = DispatchQueue(label: "best.eli.oztonhub.camera.session")
    private let logger = Logger(subsystem: "best.eli.oztonhub", category: "Capture")
    private let videoOutput = AVCaptureVideoDataOutput()

    private var device: AVCaptureDevice?
    private var formats: [CameraCaptureFormat] = [] // sessionQueue
    private var formatIndex = 0 // sessionQueue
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

    func setOrientation(_ orientation: CGImagePropertyOrientation) { delivery.setOrientation(orientation) }
    func setDetectRobotTags(_ enabled: Bool) { delivery.setDetectRobotTags(enabled) }
    func setCollectDiagnostics(_ enabled: Bool) { delivery.setCollectDiagnostics(enabled) }
    func setTripod(_ request: TripodRequest?) { delivery.setTripod(request) }
    func setStreamingEnabled(_ enabled: Bool) { delivery.setStreamingEnabled(enabled) }

    func start(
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
                    if !self.session.isRunning {
                        try self.startBestFormat(startingAt: 0, reason: nil)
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
        delivery.end()
        handlers.withLock { $0 = nil }
        delivery.setStreamingEnabled(false)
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
        formats = CameraCaptureFormat.candidates(for: camera)
    }

    private func startBestFormat(startingAt first: Int, reason: CameraFallbackReason?) throws {
        guard let device else { throw CaptureError.unavailable("Camera is unavailable.") }
        let previousIndex = formatIndex
        let previous = formats.indices.contains(previousIndex) ? formats[previousIndex].profile : nil
        let ordered = formats.indices.dropFirst(first).filter { index in
            guard let previous, let reason else { return true }
            let candidate = formats[index].profile
            switch reason {
            case .analysisCadence: return candidate.width < previous.width
            case .captureCadence, .pressure:
                return candidate.width < previous.width || candidate.fps < previous.fps * 0.98
            case .calibration: return true
            }
        }
        guard !ordered.isEmpty else {
            if reason != nil { return }
            throw CaptureError.unavailable("No supported format delivers calibrated camera frames.")
        }

        delivery.end()
        if session.isRunning { session.stopRunning() }
        for index in ordered {
            if let profile = try formats[index].apply(to: device, session: session, output: videoOutput) {
                formatIndex = index
                beginDelivery(profile: profile, reason: reason)
                return
            }
        }
        if let reason, let profile = try formats[previousIndex].apply(to: device, session: session, output: videoOutput) {
            logger.notice("No further calibrated capture format is supported")
            beginDelivery(profile: profile, reason: reason, allowFallback: false)
            return
        }
        throw CaptureError.unavailable("No supported format delivers calibrated camera frames.")
    }

    private func beginDelivery(
        profile: CameraCaptureProfile, reason: CameraFallbackReason?, allowFallback: Bool = true
    ) {
        guard let handler = handlers.withLock({ $0 }) else { return }
        generation &+= 1
        delivery.begin(
            generation: generation, profile: profile, resetCounters: reason == nil,
            allowFallback: allowFallback, onFrame: handler.frame,
            onSummary: { handler.event(.scannerSummary($0)) }
        ) { [weak self] reason, generation in
            self?.requestFallback(reason, generation: generation)
        }
        logger.notice("Selected \(profile.label, privacy: .public), pixel format \(profile.pixelFormat), reason: \(reason?.rawValue ?? "startup", privacy: .public)")
        handler.event(.formatChanged(profile, reason: reason))
        session.startRunning()
    }

    private func requestFallback(_ reason: CameraFallbackReason, generation: UInt64) {
        sessionQueue.async { [weak self] in
            guard let self, self.delivery.activeGeneration == generation else { return }
            do {
                try self.startBestFormat(startingAt: self.formatIndex + 1, reason: reason)
            } catch {
                let report = self.handlers.withLock { $0?.event }
                self.stopOnSessionQueue()
                report?(.runtimeError(error.localizedDescription))
            }
        }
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
        ) { [weak self] _ in
            self?.handlers.withLock { $0?.event }?(.runtimeError("Camera capture encountered a runtime error."))
        }

        notifications = [interrupted, interruptionEnded, runtimeError]
        pressure = device?.observe(\.systemPressureState, options: [.new]) { [weak self] _, change in
            guard let self, let level = change.newValue?.level,
                  level == .serious || level == .critical,
                  let generation = self.delivery.activeGeneration else { return }
            self.requestFallback(.pressure, generation: generation)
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
