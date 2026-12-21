import AVFoundation
import CoreMedia
import CoreVideo
import Foundation
import ImageIO
import os
import simd

/// Lifecycle and error events reported by `CameraCaptureService`.
enum CameraCaptureEvent: Sendable {
    case interrupted(reason: String)
    case interruptionEnded
    case runtimeError(String)
}

/// Owns the `AVCaptureSession` for live Field Scanner preview, 30 FPS Metal analysis,
/// and live calibrated camera intrinsics across portrait and landscape orientations.
final class CameraCaptureService: NSObject, @unchecked Sendable {
    let session = AVCaptureSession()

    private let sessionQueue = DispatchQueue(label: "best.eli.oztonhub.camera.session")
    private let outputQueue = DispatchQueue(
        label: "best.eli.oztonhub.camera.output",
        qos: .userInteractive
    )
    private let videoOutput = AVCaptureVideoDataOutput()

    private var isConfigured = false
    private var notificationTokens: [NSObjectProtocol] = []

    private struct RuntimeConfig: Sendable {
        var orientation: CGImagePropertyOrientation = .right
        var detectRobotTags = false
        var encodeJPEGForStreaming = false
        var encodeSingleFrameOnce = false
        var collectDiagnostics = false
        var tripod: TripodRequest?
    }

    private struct Handlers: Sendable {
        var frame: @Sendable (LiveCameraFrame) -> Void
        var event: @Sendable (CameraCaptureEvent) -> Void
    }

    private let runtimeConfig = OSAllocatedUnfairLock(initialState: RuntimeConfig())
    private let handlers = OSAllocatedUnfairLock<Handlers?>(initialState: nil)
    private let clockOffsetUs = OSAllocatedUnfairLock<Int64?>(initialState: nil)
    private let processor = CameraFrameProcessor()
    private var exposureClock = CameraExposureClock() // outputQueue only

    deinit {
        removeObservers()
    }

    func setOrientation(_ orientation: CGImagePropertyOrientation) {
        runtimeConfig.withLock { $0.orientation = orientation }
    }

    func setDetectRobotTags(_ enabled: Bool) {
        runtimeConfig.withLock { $0.detectRobotTags = enabled }
    }

    func setCollectDiagnostics(_ enabled: Bool) {
        runtimeConfig.withLock { $0.collectDiagnostics = enabled }
    }

    func setTripod(_ request: TripodRequest?) {
        runtimeConfig.withLock { $0.tripod = request }
    }

    func setStreamingEnabled(_ enabled: Bool) {
        runtimeConfig.withLock { $0.encodeJPEGForStreaming = enabled }
    }

    /// Requests a single JPEG encode on the next analyzed frame for explicit one-shot `Send pose`.
    func requestSingleFrameJPEG() {
        runtimeConfig.withLock { $0.encodeSingleFrameOnce = true }
    }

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
                    self.outputQueue.async {
                        self.processor.resetSessionMetrics()
                        self.exposureClock = CameraExposureClock()
                    }
                    self.handlers.withLock { $0 = Handlers(frame: onFrame, event: onEvent) }
                    self.registerObserversIfNeeded()
                    if !self.session.isRunning {
                        self.session.startRunning()
                    }
                    continuation.resume()
                } catch {
                    continuation.resume(throwing: error)
                }
            }
        }
    }

    func stop() {
        sessionQueue.async { [weak self] in
            guard let self else { return }
            self.handlers.withLock { $0 = nil }
            self.runtimeConfig.withLock { $0.encodeJPEGForStreaming = false }
            self.removeObservers()
            if self.session.isRunning {
                self.session.stopRunning()
            }
        }
    }

    private func configureIfNeeded() throws {
        guard !isConfigured else { return }

        guard let device = AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back)
            ?? AVCaptureDevice.default(for: .video)
        else {
            throw CaptureError.unavailable("No compatible video camera was found on this device.")
        }

        let input = try AVCaptureDeviceInput(device: device)

        session.beginConfiguration()
        defer { session.commitConfiguration() }

        // 1080p delivers crisp full-field GPS strip resolution at sustained 30 FPS on iPhone 16 Pro
        // while keeping native Apple per-frame intrinsics active.
        if session.canSetSessionPreset(.hd1920x1080) {
            session.sessionPreset = .hd1920x1080
        } else if session.canSetSessionPreset(.hd1280x720) {
            session.sessionPreset = .hd1280x720
        } else if session.canSetSessionPreset(.vga640x480) {
            session.sessionPreset = .vga640x480
        }

        guard session.canAddInput(input) else {
            throw CaptureError.configurationFailed("Unable to attach camera input.")
        }
        session.addInput(input)

        // Target 30 FPS steady cadence when supported by the active format.
        let targetDuration = CMTime(value: 1, timescale: 30)
        let supports30FPS = device.activeFormat.videoSupportedFrameRateRanges.contains {
            $0.minFrameRate <= 30 && $0.maxFrameRate >= 30
        }
        if supports30FPS {
            try? device.lockForConfiguration()
            device.activeVideoMinFrameDuration = targetDuration
            device.activeVideoMaxFrameDuration = targetDuration
            device.unlockForConfiguration()
        }

        videoOutput.alwaysDiscardsLateVideoFrames = true
        videoOutput.videoSettings = [
            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA,
        ]
        videoOutput.setSampleBufferDelegate(self, queue: outputQueue)

        guard session.canAddOutput(videoOutput) else {
            session.removeInput(input)
            throw CaptureError.configurationFailed("Unable to attach video frame output.")
        }
        session.addOutput(videoOutput)

        if let connection = videoOutput.connection(with: .video) {
            // Keep raw unrotated sensor buffers (angle 0) so Apple's attached intrinsic matrix K
            // unambiguously matches raw pixel dimensions. Metal applies the exact quarter-turn
            // orientation matching the current interface orientation.
            if connection.isVideoRotationAngleSupported(0) {
                connection.videoRotationAngle = 0
            }
            if connection.isCameraIntrinsicMatrixDeliverySupported {
                connection.isCameraIntrinsicMatrixDeliveryEnabled = true
            }
        }

        isConfigured = true
    }

    private func registerObserversIfNeeded() {
        guard notificationTokens.isEmpty else { return }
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

        notificationTokens = [interrupted, interruptionEnded, runtimeError]
    }

    private func removeObservers() {
        let center = NotificationCenter.default
        for token in notificationTokens {
            center.removeObserver(token)
        }
        notificationTokens.removeAll()
    }

    private static func extractIntrinsics(
        from sampleBuffer: CMSampleBuffer,
        pixelBuffer: CVPixelBuffer,
        appliedRotationAngle: CGFloat,
        desiredOrientation: CGImagePropertyOrientation
    ) -> (orientation: CGImagePropertyOrientation, intrinsics: CameraIntrinsics?) {
        let effectiveOrientation: CGImagePropertyOrientation = (appliedRotationAngle == 0) ? desiredOrientation : .up

        guard let attachment = CMGetAttachment(
            sampleBuffer,
            key: kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix,
            attachmentModeOut: nil
        ) as? Data,
            attachment.count == MemoryLayout<matrix_float3x3>.size
        else {
            return (effectiveOrientation, nil)
        }

        let matrix = attachment.withUnsafeBytes { rawBuffer in
            rawBuffer.loadUnaligned(as: matrix_float3x3.self)
        }

        return resolveCaptureIntrinsics(
            rawMatrix: matrix,
            rawWidth: CVPixelBufferGetWidth(pixelBuffer),
            rawHeight: CVPixelBufferGetHeight(pixelBuffer),
            appliedRotationAngle: appliedRotationAngle,
            desiredOrientation: desiredOrientation
        )
    }

    /// Resolves output image orientation and `CameraIntrinsics` consistently across
    /// portrait and landscape orientations without double-rotating hardware-rotated buffers.
    static func resolveCaptureIntrinsics(
        rawMatrix: simd_float3x3,
        rawWidth: Int,
        rawHeight: Int,
        appliedRotationAngle: CGFloat,
        desiredOrientation: CGImagePropertyOrientation = .right
    ) -> (orientation: CGImagePropertyOrientation, intrinsics: CameraIntrinsics?) {
        let effectiveOrientation: CGImagePropertyOrientation = (appliedRotationAngle == 0) ? desiredOrientation : .up
        guard let rawIntrinsics = CameraIntrinsics.fromSampleBufferMatrix(
            rawMatrix,
            width: rawWidth,
            height: rawHeight
        ) else {
            return (effectiveOrientation, nil)
        }
        return (effectiveOrientation, rawIntrinsics.oriented(effectiveOrientation))
    }

    /// Maps the hardware exposure PTS on `CMSampleBuffer` to Unix microseconds using a
    /// single per-session monotonic offset so frame spacing has no wall-clock jitter.
    private static func captureTimestampUnixUs(
        from sampleBuffer: CMSampleBuffer,
        offsetLock: OSAllocatedUnfairLock<Int64?>
    ) -> UInt64 {
        let wallNowUs = Int64(Date().timeIntervalSince1970 * 1_000_000.0)
        let pts = CMSampleBufferGetPresentationTimeStamp(sampleBuffer)
        guard pts.isValid, !pts.isIndefinite, pts.seconds.isFinite else {
            return UInt64(max(1, wallNowUs))
        }
        let ptsUs = Int64((pts.seconds * 1_000_000.0).rounded())
        let offset = offsetLock.withLock { state -> Int64 in
            if let existing = state { return existing }
            let computed = wallNowUs - ptsUs
            state = computed
            return computed
        }
        return UInt64(max(1, ptsUs + offset))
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

extension CameraCaptureService: AVCaptureVideoDataOutputSampleBufferDelegate {
    func captureOutput(
        _ output: AVCaptureOutput,
        didOutput sampleBuffer: CMSampleBuffer,
        from connection: AVCaptureConnection
    ) {
        guard let handler = handlers.withLock({ $0?.frame }),
              let pixelBuffer = CMSampleBufferGetImageBuffer(sampleBuffer)
        else {
            return
        }
        let config = runtimeConfig.withLock { state -> RuntimeConfig in
            let current = state
            state.encodeSingleFrameOnce = false
            return current
        }
        let (orientation, intrinsics) = Self.extractIntrinsics(
            from: sampleBuffer,
            pixelBuffer: pixelBuffer,
            appliedRotationAngle: connection.videoRotationAngle,
            desiredOrientation: config.orientation
        )
        let exposureUnixUs: Int64?
        if config.tripod != nil, let sourceClock = session.synchronizationClock {
            let hostClock = CMClockGetHostTimeClock()
            let exposure = CMSyncConvertTime(
                sampleBuffer.presentationTimeStamp,
                from: sourceClock,
                to: hostClock
            )
            exposureUnixUs = exposureClock.unixMicroseconds(
                for: exposure,
                hostNow: CMClockGetTime(hostClock),
                wallNow: Date()
            )
        } else {
            exposureUnixUs = nil
        }
        let captureUnixUs = Self.captureTimestampUnixUs(
            from: sampleBuffer,
            offsetLock: clockOffsetUs
        )
        if let frame = processor.process(
            pixelBuffer,
            orientation: orientation,
            intrinsics: intrinsics,
            detectRobotTags: config.detectRobotTags,
            encodeJPEGForStreaming: config.encodeJPEGForStreaming || config.encodeSingleFrameOnce,
            captureUnixUs: captureUnixUs,
            collectDiagnostics: config.collectDiagnostics,
            tripodRequest: config.tripod,
            exposureUnixUs: exposureUnixUs
        ) {
            handler(frame)
        }
    }

    func captureOutput(
        _ output: AVCaptureOutput,
        didDrop sampleBuffer: CMSampleBuffer,
        from connection: AVCaptureConnection
    ) {
        processor.recordDroppedFrame()
    }
}
