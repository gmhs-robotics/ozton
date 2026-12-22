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

/// A single analyzed camera capture. `jpeg` is only populated when live Hub streaming
/// is actively enabled and the transport cadence allows an upload.
struct LiveCameraFrame: Sendable {
    let id: UInt64
    let capturedAt: Date
    let captureUnixUs: UInt64
    let exposureUnixUs: Int64?
    let analysis: FieldAnalysis
    let rawAnalysis: FieldAnalysis
    let metrics: ScannerMetrics
    let jpeg: EncodedFrame?
    let robotReference: RobotReference?
    let detectRobotTags: Bool

    init(
        id: UInt64,
        capturedAt: Date,
        captureUnixUs: UInt64,
        analysis: FieldAnalysis,
        metrics: ScannerMetrics,
        jpeg: EncodedFrame?,
        robotReference: RobotReference? = nil,
        detectRobotTags: Bool = false,
        exposureUnixUs: Int64? = nil,
        rawAnalysis: FieldAnalysis? = nil
    ) {
        self.id = id
        self.capturedAt = capturedAt
        self.captureUnixUs = captureUnixUs
        self.exposureUnixUs = exposureUnixUs
        self.analysis = analysis
        self.rawAnalysis = rawAnalysis ?? analysis
        self.metrics = metrics
        self.jpeg = jpeg
        self.robotReference = robotReference
        self.detectRobotTags = detectRobotTags
    }
}

/// Runs on the serial analysis queue independently from camera delivery.
/// Keeps Metal pipelines and workspaces warm and never encodes JPEGs on the local-only path.
final class CameraFrameProcessor {
    private lazy var vision = MetalFieldVision.make()
    private let clock = ContinuousClock()
    private var poseTracker = CameraPoseTracker()
    private var trackingOrientation: CGImagePropertyOrientation?
    private var nextID: UInt64 = 0
    private var lastCaptureUnixUs: UInt64 = 0
    private var nextJPEGEncodeAt: ContinuousClock.Instant?
    private var recentFrameInstants: [ContinuousClock.Instant] = []

    func resetSessionMetrics() {
        poseTracker = CameraPoseTracker()
        trackingOrientation = nil
        nextJPEGEncodeAt = nil
        recentFrameInstants.removeAll(keepingCapacity: true)
    }

    func process(
        _ buffer: CVPixelBuffer,
        orientation: CGImagePropertyOrientation,
        intrinsics: CameraIntrinsics?,
        detectRobotTags: Bool,
        encodeJPEGForStreaming: Bool,
        capturedAt callbackTime: Date = Date(),
        collectDiagnostics: Bool = false,
        robotTagMount: ChassisTagMount? = nil,
        robotTagSessionID: UUID? = nil,
        exposureUnixUs: Int64? = nil,
        trackingTimeUs: UInt64? = nil,
        delivery: CameraDeliveryMetrics? = nil
    ) -> LiveCameraFrame? {
        let start = clock.now
        let capturedAt = exposureUnixUs.map {
            Date(timeIntervalSince1970: Double($0) / 1_000_000)
        } ?? callbackTime
        let rawUnixUs = UInt64(max(1.0, capturedAt.timeIntervalSince1970 * 1_000_000.0))
        let monotonicUnixUs = max(rawUnixUs, lastCaptureUnixUs &+ 1)
        lastCaptureUnixUs = monotonicUnixUs
        nextID &+= 1

        let rawAnalysis = vision?.analyze(
            buffer,
            orientation: orientation,
            intrinsics: intrinsics,
            detectRobotTags: detectRobotTags,
            collectDiagnostics: collectDiagnostics,
            robotTagMount: detectRobotTags ? robotTagMount : nil
        ) ?? .unavailable

        let robotReference: RobotReference?
        if detectRobotTags,
           let fit = rawAnalysis.robotFit,
           let mount = robotTagMount,
           let sessionID = robotTagSessionID,
           let exposureUnixUs,
           exposureUnixUs > 0, exposureUnixUs <= (1 << 53) {
            robotReference = RobotReference(
                lockID: sessionID.uuidString.lowercased(),
                tagID: mount.id,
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

        if trackingOrientation != orientation {
            poseTracker = CameraPoseTracker()
            trackingOrientation = orientation
        }
        // Tracking uses presentation time even if an exposure cannot be mapped to wall time.
        let trackedPose = trackingTimeUs.flatMap { poseTracker.observe(rawAnalysis.pose, at: $0) }
        let analysis = rawAnalysis.withTrackedPose(trackedPose)
        let gpuMs = (vision?.lastGPUTime ?? 0) * 1000.0
        let commandMs = (vision?.lastCommandTime ?? 0) * 1000.0

        // Only encode a network JPEG when Hub streaming is explicitly active and the
        // 5 FPS transport interval has elapsed, keeping local scanning zero-JPEG.
        var encodedJPEG: EncodedFrame?
        if encodeJPEGForStreaming {
            let now = clock.now
            if nextJPEGEncodeAt == nil || now >= nextJPEGEncodeAt! {
                nextJPEGEncodeAt = now + .milliseconds(200)
                encodedJPEG = try? FrameEncoder.encode(pixelBuffer: buffer, orientation: orientation)
            }
        } else {
            nextJPEGEncodeAt = nil
        }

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
            jpeg: encodedJPEG,
            robotReference: robotReference,
            detectRobotTags: detectRobotTags,
            exposureUnixUs: exposureUnixUs,
            rawAnalysis: rawAnalysis
        )
    }
}
