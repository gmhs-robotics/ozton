import AVFoundation
import CoreMedia
import CoreVideo
import Foundation
import ImageIO
import os
import simd

/// Keeps AVFoundation callbacks short and drops analysis work before retaining a second
/// camera buffer. Session lifecycle controls begin/end, while metrics and Metal live on
/// their own serial queues.
final class CameraFrameDelivery: NSObject, @unchecked Sendable {
    private let session: AVCaptureSession
    private let outputQueue = DispatchQueue(
        label: "best.eli.oztonhub.camera.output",
        qos: .userInitiated
    )
    private let analysisQueue = DispatchQueue(
        label: "best.eli.oztonhub.camera.analysis", qos: .userInitiated
    )
    private let analysisSlot = DispatchSemaphore(value: 1)
    private struct ActiveCapture: Sendable {
        let generation: UInt64
        let profile: CameraCaptureProfile
        let onFrame: @Sendable (LiveCameraFrame) -> Void
        let onSummary: @Sendable (String) -> Void
        let onCondition: @Sendable (CameraCaptureIssue?, UInt64) -> Void
    }

    // Format changes advance this token while stopped. An old in-flight result cannot
    // be published after a restart, even if its GPU command could not be cancelled.
    private let active = OSAllocatedUnfairLock<ActiveCapture?>(initialState: nil)
    private var cadence = CameraCadence() // outputQueue
    private var dropped = 0 // outputQueue
    private var skipped = 0 // outputQueue

    private struct RuntimeConfig: Sendable {
        var orientation: CGImagePropertyOrientation = .right
        var detectRobotTags = false
        var collectDiagnostics = false
        var robotTagMounts: [ChassisTagMount] = []
        var robotTagSessionID: UUID?
        var visionMode: FieldVisionMode = .gps
        var visionModeGeneration: UInt64 = 0
    }

    private let runtimeConfig = OSAllocatedUnfairLock(initialState: RuntimeConfig())
    private let processor = CameraFrameProcessor()
    private var scannerDiagnostics = ScannerDiagnosticWindow() // analysisQueue
    private var exposureClock = CameraExposureClock() // outputQueue only

    init(session: AVCaptureSession) {
        self.session = session
    }

    func attach(to output: AVCaptureVideoDataOutput) {
        output.setSampleBufferDelegate(self, queue: outputQueue)
    }

    var activeGeneration: UInt64? { active.withLock { $0?.generation } }

    func begin(
        generation: UInt64, profile: CameraCaptureProfile, resetCounters: Bool,
        onFrame: @escaping @Sendable (LiveCameraFrame) -> Void,
        onSummary: @escaping @Sendable (String) -> Void,
        onCondition: @escaping @Sendable (CameraCaptureIssue?, UInt64) -> Void
    ) {
        outputQueue.sync {
            cadence = CameraCadence()
            exposureClock = CameraExposureClock()
            if resetCounters {
                dropped = 0
                skipped = 0
            }
        }
        analysisQueue.async {
            self.processor.resetSessionMetrics()
            self.scannerDiagnostics = ScannerDiagnosticWindow()
        }
        active.withLock { $0 = ActiveCapture(
            generation: generation, profile: profile, onFrame: onFrame, onSummary: onSummary, onCondition: onCondition
        ) }
    }

    func end() { active.withLock { $0 = nil } }

    func setOrientation(_ orientation: CGImagePropertyOrientation) {
        runtimeConfig.withLock { $0.orientation = orientation }
    }

    func setDetectRobotTags(_ enabled: Bool) {
        runtimeConfig.withLock { $0.detectRobotTags = enabled }
    }

    func setCollectDiagnostics(_ enabled: Bool) {
        runtimeConfig.withLock { $0.collectDiagnostics = enabled }
    }

    func setRobotTagMounts(_ mounts: [ChassisTagMount], sessionID: UUID?) {
        runtimeConfig.withLock {
            $0.robotTagMounts = mounts
            $0.robotTagSessionID = sessionID
        }
    }

    func setVisionMode(_ mode: FieldVisionMode) {
        runtimeConfig.withLock {
            if $0.visionMode != mode {
                $0.visionMode = mode
                $0.visionModeGeneration &+= 1
            }
        }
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
}

extension CameraFrameDelivery: AVCaptureVideoDataOutputSampleBufferDelegate {
    func captureOutput(
        _ output: AVCaptureOutput,
        didOutput sampleBuffer: CMSampleBuffer,
        from connection: AVCaptureConnection
    ) {
        guard let capture = active.withLock({ $0 }),
              let pixelBuffer = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }
        let pts = sampleBuffer.presentationTimeStamp
        let accepted = analysisSlot.wait(timeout: .now()) == .success
        if !accepted {
            skipped += 1
            observeCadence(pts: pts, capture: capture, accepted: false, calibrated: false)
            return
        }

        let config = runtimeConfig.withLock { $0 }
        let (orientation, intrinsics) = Self.extractIntrinsics(
            from: sampleBuffer, pixelBuffer: pixelBuffer,
            appliedRotationAngle: connection.videoRotationAngle,
            desiredOrientation: config.orientation
        )
        observeCadence(pts: pts, capture: capture, accepted: true, calibrated: intrinsics != nil)
        let wallNow = Date()
        var exposureUnixUs: Int64?
        if let sourceClock = session.synchronizationClock {
            let hostClock = CMClockGetHostTimeClock()
            let exposure = CMSyncConvertTime(pts, from: sourceClock, to: hostClock)
            exposureUnixUs = exposureClock.unixMicroseconds(
                for: exposure, hostNow: CMClockGetTime(hostClock), wallNow: wallNow
            )
        }
        let timestamp = exposureUnixUs
        let timing = CameraDeliveryMetrics(
            profile: capture.profile, deliveredFPS: cadence.fps,
            droppedFrames: dropped, skippedFrames: skipped
        )
        let frameBuffer = ReadOnlyCaptureBuffer(value: pixelBuffer)
        analysisQueue.async { [self] in
            defer { analysisSlot.signal() }
            guard active.withLock({ $0?.generation }) == capture.generation else { return }
            let detectRobotTags = config.visionMode.calibrationID != nil ? true : config.detectRobotTags
            let frame = processor.process(
                frameBuffer.value, orientation: orientation, intrinsics: intrinsics,
                detectRobotTags: detectRobotTags,
                capturedAt: wallNow, collectDiagnostics: config.collectDiagnostics,
                robotTagMounts: config.robotTagMounts, robotTagSessionID: config.robotTagSessionID,
                exposureUnixUs: timestamp, delivery: timing,
                visionMode: config.visionMode
            )
            guard runtimeConfig.withLock({
                $0.orientation == config.orientation && $0.visionModeGeneration == config.visionModeGeneration
            }),
                  let frame else { return }
            let summaries = scannerDiagnostics.observe(
                mode: frame.calibrationID != nil ? .tripod : (frame.detectRobotTags ? .combined : .gps),
                fieldFix: frame.analysis.pose != nil,
                seesTag: frame.analysis.outlines.contains { $0.kind == .robotTag },
                robotFix: frame.robotReference != nil,
                delivery: timing,
                frameGPUTimeMs: frame.metrics.gpuTimeMs,
                analysisMs: frame.metrics.totalTimeMs,
                exposureAgeMs: frame.exposureUnixUs.map { Date().timeIntervalSince1970 * 1000 - Double($0) / 1000 }
            )
            active.withLock { current in
                guard current?.generation == capture.generation else { return }
                capture.onFrame(frame)
                for summary in summaries { capture.onSummary(summary) }
            }
        }
    }

    private func observeCadence(pts: CMTime, capture: ActiveCapture, accepted: Bool, calibrated: Bool) {
        if let update = cadence.record(
            pts: pts.seconds, accepted: accepted, calibrated: calibrated, targetFPS: capture.profile.fps
        ) {
            capture.onCondition(update.issue, capture.generation)
        }
    }

    func captureOutput(
        _ output: AVCaptureOutput,
        didDrop sampleBuffer: CMSampleBuffer,
        from connection: AVCaptureConnection
    ) {
        if active.withLock({ $0 != nil }) { dropped += 1 }
    }
}

/// Retains an immutable AVFoundation buffer for one analysis dispatch. Neither queue
/// writes its pixels, and the capture callback never waits on GPU work.
private struct ReadOnlyCaptureBuffer: @unchecked Sendable {
    let value: CVPixelBuffer
}

/// Keeps frame spacing on the capture clock while its wall-time mapping is valid.
struct CameraExposureClock {
    private var anchor: (host: CMTime, unix: Double)?
    private var last: (exposure: CMTime, unixUs: Int64)?

    mutating func unixMicroseconds(for exposure: CMTime, hostNow: CMTime, wallNow: Date) -> Int64? {
        let age = CMTimeSubtract(hostNow, exposure).seconds
        guard age.isFinite && (0...0.5).contains(age) else { return nil }
        if let last, CMTimeCompare(exposure, last.exposure) <= 0 { return nil }
        let wall = wallNow.timeIntervalSince1970
        var unix = wall - age
        if let anchor {
            let mapped = anchor.unix + CMTimeSubtract(exposure, anchor.host).seconds
            if (-0.001...0.5).contains(wall - mapped) {
                unix = mapped
            } else {
                // A clock adjustment would otherwise reject every remaining frame
                // until the scan restarts. Preserve the measured presentation age.
                self.anchor = nil
            }
        }
        let value = (unix * 1_000_000).rounded()
        guard value.isFinite, value > 0, value <= Double(1 << 53) else { return nil }
        if anchor == nil { anchor = (hostNow, wall) }
        let unixUs = Int64(value)
        guard unixUs > (last?.unixUs ?? 0) else { return nil }
        last = (exposure, unixUs)
        return unixUs
    }
}
