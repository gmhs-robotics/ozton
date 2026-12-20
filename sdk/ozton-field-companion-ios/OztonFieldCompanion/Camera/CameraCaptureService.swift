import AVFoundation
import CoreMedia
import CoreVideo
import Foundation
import ImageIO
import simd
import os

/// Lifecycle and error events reported by `CameraCaptureService`.
enum CameraCaptureEvent: Sendable {
    case interrupted(reason: String)
    case interruptionEnded
    case runtimeError(String)
}

/// A single admitted capture owns both the upright JPEG and all of its analysis.
struct LiveCameraFrame: Sendable {
    let id: UInt64
    let capturedAt: Date
    let image: AnalyzedFieldImage
}

/// Owns the `AVCaptureSession` for opt-in preview, frame delivery, and live camera intrinsics.
///
/// All session mutation runs on `sessionQueue`. Sample buffers are delivered
/// on `outputQueue`. Only that queue accesses the processor and its Metal workspace.
final class CameraCaptureService: NSObject, @unchecked Sendable {
    private let session = AVCaptureSession()

    private let sessionQueue = DispatchQueue(label: "dev.ozton.fieldcompanion.camera.session")
    private let outputQueue = DispatchQueue(
        label: "dev.ozton.fieldcompanion.camera.output",
        qos: .userInitiated
    )
    private let videoOutput = AVCaptureVideoDataOutput()

    private var isConfigured = false
    private var notificationTokens: [NSObjectProtocol] = []
    private struct Handlers: Sendable {
        var frame: @Sendable (LiveCameraFrame) -> Void
        var event: @Sendable (CameraCaptureEvent) -> Void
    }
    private let handlers = OSAllocatedUnfairLock<Handlers?>(initialState: nil)
    private let processor = CameraFrameProcessor()

    deinit {
        removeObservers()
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

        if session.canSetSessionPreset(.hd4K3840x2160) {
            session.sessionPreset = .hd4K3840x2160
        } else if session.canSetSessionPreset(.hd1920x1080) {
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
            // Request unrotated sensor buffers (angle 0) so the attached intrinsic matrix K
            // matches raw pixel dimensions unambiguously. One shared `.right` transform is then
            // applied consistently to grayscale analysis, K, and the upright JPEG.
            if connection.isVideoRotationAngleSupported(0) {
                connection.videoRotationAngle = 0
            } else if connection.isVideoRotationAngleSupported(90) {
                connection.videoRotationAngle = 90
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

    /// Extracts camera intrinsics and applies the single shared portrait orientation transform.
    ///
    /// When `videoRotationAngle == 0`, both the pixel buffer and `K` are unrotated raw sensor
    /// frames, so we apply `.right` (90° CW) to pixels and `rotatedClockwise90()` to `K` once.
    private static func extractIntrinsics(
        from sampleBuffer: CMSampleBuffer,
        pixelBuffer: CVPixelBuffer,
        appliedRotationAngle: CGFloat
    ) -> (orientation: CGImagePropertyOrientation, intrinsics: CameraIntrinsics?) {
        let outputOrientation: CGImagePropertyOrientation = (appliedRotationAngle == 0) ? .right : .up

        guard let attachment = CMGetAttachment(
            sampleBuffer,
            key: kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix,
            attachmentModeOut: nil
        ) as? Data,
            attachment.count == MemoryLayout<matrix_float3x3>.size
        else {
            return (outputOrientation, nil)
        }

        let matrix = attachment.withUnsafeBytes { rawBuffer in
            rawBuffer.loadUnaligned(as: matrix_float3x3.self)
        }

        let rawWidth = CVPixelBufferGetWidth(pixelBuffer)
        let rawHeight = CVPixelBufferGetHeight(pixelBuffer)
        return resolveCaptureIntrinsics(
            rawMatrix: matrix,
            rawWidth: rawWidth,
            rawHeight: rawHeight,
            appliedRotationAngle: appliedRotationAngle
        )
    }

    /// Resolves output image orientation and `CameraIntrinsics` without guessing from dimensions
    /// or double-rotating hardware-rotated buffers.
    static func resolveCaptureIntrinsics(
        rawMatrix: simd_float3x3,
        rawWidth: Int,
        rawHeight: Int,
        appliedRotationAngle: CGFloat
    ) -> (orientation: CGImagePropertyOrientation, intrinsics: CameraIntrinsics?) {
        let outputOrientation: CGImagePropertyOrientation = (appliedRotationAngle == 0) ? .right : .up
        guard let rawIntrinsics = CameraIntrinsics.fromSampleBufferMatrix(
            rawMatrix,
            width: rawWidth,
            height: rawHeight
        ) else {
            return (outputOrientation, nil)
        }

        if appliedRotationAngle == 0 {
            return (.right, rawIntrinsics.rotatedClockwise90())
        }
        return (.up, rawIntrinsics)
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
        let (orientation, intrinsics) = Self.extractIntrinsics(
            from: sampleBuffer,
            pixelBuffer: pixelBuffer,
            appliedRotationAngle: connection.videoRotationAngle
        )
        if let frame = processor.process(pixelBuffer, orientation: orientation, intrinsics: intrinsics) {
            handler(frame)
        }
    }
}
