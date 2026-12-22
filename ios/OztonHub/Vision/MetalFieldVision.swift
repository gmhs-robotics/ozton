import CoreGraphics
import CoreVideo
import Foundation
import ImageIO
import Metal
import simd

struct FieldOutline: Equatable, Sendable {
    enum Kind: UInt32, Sendable { case gps = 1, robotTag = 4 }
    let kind: Kind
    let id: UInt32
    /// Coordinates relative to the full upright frame, in canonical landmark order.
    let corners: [CGPoint]
}

struct FieldAnalysis: Sendable {
    enum Status: String, Sendable {
        case localized = "Localized"
        case acquiring = "Acquiring GPS lock"
        case noSupport = "Insufficient or inconsistent geometry"
        case noCalibration = "Camera intrinsics unavailable"
        case ambiguous = "Ambiguous landmark geometry"
        case metalUnavailable = "Metal analysis unavailable"
    }

    enum DiagnosticReason: String, Sendable {
        case none = "OK"
        case inconsistentMotion = "Waiting for consistent GPS fixes"
        case noDecode = "No strip decoded"
        case geometryRejected = "Insufficient geometry"
        case residualRejected = "Strip geometry disagrees with the fit"
        case ambiguous = "Ambiguous strip or camera pose"
        case missingIntrinsics = "No intrinsics"
        case metalUnavailable = "Metal unavailable"
    }

    let outlines: [FieldOutline]
    let pose: GpsPoseEstimate?
    let status: Status
    let diagnosticReason: DiagnosticReason
    let diagnostics: FieldDiagnosticsSnapshot?
    let robotFit: RobotTagFit?

    init(
        outlines: [FieldOutline],
        pose: GpsPoseEstimate?,
        status: Status,
        diagnosticReason: DiagnosticReason = .none,
        diagnostics: FieldDiagnosticsSnapshot? = nil,
        robotFit: RobotTagFit? = nil
    ) {
        self.outlines = outlines
        self.pose = pose
        self.status = status
        self.diagnosticReason = diagnosticReason
        self.diagnostics = diagnostics
        self.robotFit = robotFit
    }

    static let unavailable = Self(
        outlines: [],
        pose: nil,
        status: .metalUnavailable,
        diagnosticReason: .metalUnavailable
    )

    func withTrackedPose(_ trackedPose: GpsPoseEstimate?) -> Self {
        guard pose != nil else { return self }
        return Self(
            outlines: outlines,
            pose: trackedPose,
            status: trackedPose == nil ? .acquiring : status,
            diagnosticReason: trackedPose == nil ? .inconsistentMotion : diagnosticReason,
            diagnostics: diagnostics,
            robotFit: robotFit
        )
    }
}

/// Lives exclusively on the serial AVFoundation output queue for the duration of a capture session.
/// Coordinates shared upright luminance preparation, the independent GPS pipeline, the lazily
/// initialized independent AprilTag pipeline (standby by default), and post-detection CPU robot
/// pose composition.
final class MetalFieldVision {
    private let context: MetalVisionContext
    private let gpsPipeline: MetalGPSPipeline
    private var aprilTagPipeline: MetalAprilTagPipeline?
    let field: GPSField

    var deviceName: String { context.device.name }
    var isAprilTagPipelineLoaded: Bool { aprilTagPipeline != nil }
    private(set) var lastGPUTime: TimeInterval?
    private(set) var lastCommandTime: TimeInterval?
    private(set) var lastLumaConverted = false

    init(device: any MTLDevice, field: GPSField = .portable) throws {
        self.field = field
        context = try MetalVisionContext(device: device)
        gpsPipeline = try MetalGPSPipeline(context: context, field: field)
    }

    static func make() -> MetalFieldVision? {
        guard let device = MTLCreateSystemDefaultDevice() else { return nil }
        return try? MetalFieldVision(device: device, field: .portable)
    }

    func analyze(
        _ buffer: CVPixelBuffer,
        orientation: CGImagePropertyOrientation,
        intrinsics: CameraIntrinsics?,
        detectRobotTags: Bool = false,
        collectDiagnostics: Bool = false,
        robotTagMount: ChassisTagMount? = nil
    ) -> FieldAnalysis {
        lastGPUTime = nil
        lastCommandTime = nil
        lastLumaConverted = false
        do {
            guard let quarterTurns = Self.quarterTurns(for: orientation) else { return .unavailable }
            let (source, retained, lumaFormat) = try context.sourceTexture(from: buffer)
            defer { withExtendedLifetime(retained) {} }

            let (luma, converted) = try context.prepareLuma(
                source: source, quarterTurns: quarterTurns, lumaFormat: lumaFormat
            )
            lastLumaConverted = converted

            let gpsResult = try gpsPipeline.analyze(
                source: source,
                luma: luma,
                needsLumaConversion: converted,
                quarterTurns: quarterTurns,
                lumaFormat: lumaFormat,
                intrinsics: intrinsics,
                collectDiagnostics: collectDiagnostics
            )

            var totalGPU = gpsResult.gpuTime
            var totalCmd = gpsResult.commandTime
            var outlines = gpsResult.outlines
            var tagOutlines: [FieldOutline] = []

            if detectRobotTags {
                let tagPipeline = try loadedAprilTagPipeline()
                let tagResult = try tagPipeline.detect(luma: luma)
                totalGPU += tagResult.gpuTime
                totalCmd += tagResult.commandTime
                tagOutlines = tagResult.outlines
                outlines.append(contentsOf: tagOutlines)
            }

            lastGPUTime = totalGPU
            lastCommandTime = totalCmd

            // Compose robot pose strictly *after* independent GPS and AprilTag detection complete
            // on the same exposure. Never feeds back into camera pose localization.
            let robotFit: RobotTagFit? = if detectRobotTags,
                                            let cameraPose = gpsResult.pose,
                                            let mount = robotTagMount,
                                            let k = cameraPose.intrinsics {
                RobotPoseComposer.fit(
                    cameraPose: cameraPose,
                    tagOutlines: tagOutlines,
                    intrinsics: k,
                    mount: mount
                )
            } else {
                nil
            }

            return FieldAnalysis(
                outlines: outlines,
                pose: gpsResult.pose,
                status: gpsResult.status,
                diagnosticReason: gpsResult.diagnosticReason,
                diagnostics: gpsResult.diagnostics,
                robotFit: robotFit
            )
        } catch {
            return .unavailable
        }
    }

    /// Runs the AprilTag pipeline independently without initializing or executing GPS kernels.
    func detectAprilTagsOnly(
        _ buffer: CVPixelBuffer,
        orientation: CGImagePropertyOrientation
    ) throws -> [FieldOutline] {
        guard let quarterTurns = Self.quarterTurns(for: orientation) else {
            throw MetalVisionContext.Failure.pixelBuffer
        }
        let (source, retained, lumaFormat) = try context.sourceTexture(from: buffer)
        defer { withExtendedLifetime(retained) {} }
        let luma: any MTLTexture
        if quarterTurns == 0 && lumaFormat == 2 {
            luma = source
            lastLumaConverted = false
        } else {
            guard let command = context.queue.makeCommandBuffer() else {
                throw MetalVisionContext.Failure.command
            }
            let prepared = try context.prepareLuma(
                source: source, quarterTurns: quarterTurns, lumaFormat: lumaFormat, commandBuffer: command
            )
            command.commit()
            command.waitUntilCompleted()
            guard command.status == .completed else {
                throw command.error ?? MetalVisionContext.Failure.command
            }
            luma = prepared.luma
            lastLumaConverted = true
        }
        let result = try loadedAprilTagPipeline().detect(luma: luma)
        lastGPUTime = result.gpuTime
        lastCommandTime = result.commandTime
        return result.outlines
    }

    private func loadedAprilTagPipeline() throws -> MetalAprilTagPipeline {
        if let existing = aprilTagPipeline { return existing }
        let created = try MetalAprilTagPipeline(context: context)
        aprilTagPipeline = created
        return created
    }

    private static func quarterTurns(for orientation: CGImagePropertyOrientation) -> UInt32? {
        switch orientation {
        case .up: 0
        case .right: 1
        case .down: 2
        case .left: 3
        default: nil
        }
    }
}
