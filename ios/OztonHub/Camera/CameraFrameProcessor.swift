import CoreGraphics
import CoreVideo
import Foundation
import ImageIO

struct CameraDeliveryMetrics: Equatable, Sendable {
    let profile: CameraCaptureProfile
    let deliveredFPS: Double?
    let droppedFrames: Int
    let skippedFrames: Int
}

/// Real measured per-frame performance metrics from the Metal vision pipeline.
struct ScannerMetrics: Equatable, Sendable {
    let gpuTimeMs: Double
    let commandTimeMs: Double
    let totalTimeMs: Double
    let analyzedFPS: Double
    let droppedFrames: Int
    let frameWidth: Int
    let frameHeight: Int
    let orientation: CGImagePropertyOrientation
    let intrinsics: CameraIntrinsics?
    let capturedAt: Date
    var delivery: CameraDeliveryMetrics? = nil
}

/// One analyzed camera capture.
struct LiveCameraFrame: Sendable {
    let id: UInt64
    let capturedAt: Date
    let captureUnixUs: UInt64
    let exposureUnixUs: Int64?
    let analysis: FieldAnalysis
    let metrics: ScannerMetrics
    let robotReference: RobotReference?
    let detectRobotTags: Bool
    /// Non-nil when this frame was processed using a locked tripod GPS pose.
    let calibrationID: UUID?

    init(
        id: UInt64,
        capturedAt: Date,
        captureUnixUs: UInt64,
        analysis: FieldAnalysis,
        metrics: ScannerMetrics,
        robotReference: RobotReference? = nil,
        detectRobotTags: Bool = false,
        exposureUnixUs: Int64? = nil,
        calibrationID: UUID? = nil
    ) {
        self.id = id
        self.capturedAt = capturedAt
        self.captureUnixUs = captureUnixUs
        self.exposureUnixUs = exposureUnixUs
        self.analysis = analysis
        self.metrics = metrics
        self.robotReference = robotReference
        self.detectRobotTags = detectRobotTags
        self.calibrationID = calibrationID
    }
}

/// Runs on the serial analysis queue independently from camera delivery.
/// Keeps Metal pipelines and workspaces warm between captures.
final class CameraFrameProcessor {
    private lazy var vision = MetalFieldVision.make()
    private let clock = ContinuousClock()
    private var nextID: UInt64 = 0
    private var lastCaptureUnixUs: UInt64 = 0
    private var recentFrameInstants: [ContinuousClock.Instant] = []

    func resetSessionMetrics() {
        recentFrameInstants.removeAll(keepingCapacity: true)
    }

    func process(
        _ buffer: CVPixelBuffer,
        orientation: CGImagePropertyOrientation,
        intrinsics: CameraIntrinsics?,
        detectRobotTags: Bool,
        capturedAt callbackTime: Date = Date(),
        collectDiagnostics: Bool = false,
        robotTagMount: ChassisTagMount? = nil,
        robotTagMounts: [ChassisTagMount] = [],
        robotTagSessionID: UUID? = nil,
        exposureUnixUs: Int64? = nil,
        delivery: CameraDeliveryMetrics? = nil,
        visionMode: FieldVisionMode = .gps
    ) -> LiveCameraFrame? {
        let start = clock.now
        let capturedAt = exposureUnixUs.map {
            Date(timeIntervalSince1970: Double($0) / 1_000_000)
        } ?? callbackTime
        let rawUnixUs = UInt64(max(1.0, capturedAt.timeIntervalSince1970 * 1_000_000.0))
        let monotonicUnixUs = max(rawUnixUs, lastCaptureUnixUs &+ 1)
        lastCaptureUnixUs = monotonicUnixUs
        nextID &+= 1

        let effectiveMounts: [ChassisTagMount] = if !robotTagMounts.isEmpty {
            robotTagMounts
        } else if let mount = robotTagMount {
            [mount]
        } else {
            []
        }

        let effectiveDetectTags = visionMode.calibrationID != nil ? true : detectRobotTags
        let analysis = vision?.analyze(
            buffer,
            orientation: orientation,
            intrinsics: intrinsics,
            detectRobotTags: effectiveDetectTags,
            collectDiagnostics: collectDiagnostics,
            robotTagMounts: effectiveDetectTags ? effectiveMounts : [],
            visionMode: visionMode
        ) ?? .unavailable

        let robotReference: RobotReference?
        if effectiveDetectTags,
           let fit = analysis.robotFit,
           let sessionID = robotTagSessionID,
           let exposureUnixUs,
           exposureUnixUs > 0, exposureUnixUs <= (1 << 53) {
            robotReference = RobotReference(
                lockID: sessionID.uuidString.lowercased(),
                tagID: fit.tagID,
                captureUnixUs: exposureUnixUs,
                xM: fit.xM,
                yM: fit.yM,
                headingRad: fit.headingRad,
                confidence: fit.confidence,
                reprojectionRMSEPx: fit.reprojectionRMSEPx
            )
        } else {
            robotReference = nil
        }

        let gpuMs = (vision?.lastGPUTime ?? 0) * 1000.0
        let commandMs = (vision?.lastCommandTime ?? 0) * 1000.0

        let end = clock.now
        let totalDuration = start.duration(to: end)
        let totalMs = Double(totalDuration.components.seconds) * 1000.0
            + Double(totalDuration.components.attoseconds) / 1e15

        // Rolling 1-second analyzed FPS window.
        recentFrameInstants.append(end)
        let cutoff = end - .seconds(1)
        if let firstValid = recentFrameInstants.firstIndex(where: { $0 >= cutoff }) {
            if firstValid > 0 {
                recentFrameInstants.removeFirst(firstValid)
            }
        } else {
            recentFrameInstants.removeAll(keepingCapacity: true)
        }
        let fps: Double
        if recentFrameInstants.count >= 2,
           let first = recentFrameInstants.first,
           let last = recentFrameInstants.last {
            let span = first.duration(to: last)
            let spanSeconds = Double(span.components.seconds) + Double(span.components.attoseconds) / 1e18
            fps = spanSeconds > 0.05 ? Double(recentFrameInstants.count - 1) / spanSeconds : Double(recentFrameInstants.count)
        } else {
            fps = Double(recentFrameInstants.count)
        }

        let rawW = CVPixelBufferGetWidth(buffer)
        let rawH = CVPixelBufferGetHeight(buffer)
        let swaps = orientation == .right || orientation == .left
        let metrics = ScannerMetrics(
            gpuTimeMs: gpuMs,
            commandTimeMs: commandMs,
            totalTimeMs: totalMs,
            analyzedFPS: fps,
            droppedFrames: delivery?.droppedFrames ?? 0,
            frameWidth: swaps ? rawH : rawW,
            frameHeight: swaps ? rawW : rawH,
            orientation: orientation,
            intrinsics: intrinsics,
            capturedAt: capturedAt,
            delivery: delivery
        )
        return LiveCameraFrame(
            id: nextID,
            capturedAt: capturedAt,
            captureUnixUs: monotonicUnixUs,
            analysis: analysis,
            metrics: metrics,
            robotReference: robotReference,
            detectRobotTags: effectiveDetectTags,
            exposureUnixUs: exposureUnixUs,
            calibrationID: visionMode.calibrationID
        )
    }
}
