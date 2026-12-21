import CoreGraphics
import CoreVideo
import Foundation
import ImageIO
import Metal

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
/// All per-frame localization and correspondence selection run in the Metal command buffer.
final class MetalFieldVision {
    private let engine: MetalFieldEngine
    let map: FieldLandmarkMap
    private let strips: any MTLBuffer
    private let tags: any MTLBuffer
    private let cells: any MTLBuffer
    private let code: any MTLBuffer
    private let robotTagCount: Int
    private var workspace: FieldWorkspace?

    var deviceName: String { engine.device.name }
    private(set) var lastGPUTime: TimeInterval?
    private(set) var lastCommandTime: TimeInterval?

    init(device: any MTLDevice, map: FieldLandmarkMap) throws {
        self.map = map
        engine = try MetalFieldEngine(device: device)
        func point(_ values: [Float]) -> SIMD4<Float> { SIMD4(values[0], values[1], values[2], 0) }
        strips = try engine.buffer(map.gps.strips.map { strip in
            MetalStrip(
                origin: point(strip.startTopCornerM),
                column: point(strip.columnTangent) * map.gps.columnWidth,
                down: SIMD4(0, 0, -map.gps.rowHeightM, 0),
                identity: SIMD4(strip.id, UInt32(strip.phase), UInt32(map.gps.columnsPerStrip), 0)
            )
        })
        let declaredRobotIDs = map.apriltag.robotIdRange
        let robotIDs = declaredRobotIDs[0]...declaredRobotIDs[1]
        let robotTags = RobotTagCodes.codes.enumerated().compactMap { index, code -> MetalTag? in
            let id = RobotTagCodes.firstID + UInt32(index)
            guard robotIDs.contains(id) else { return nil }
            return MetalTag(world: (.zero, .zero, .zero, .zero),
                            identity: SIMD4(id, UInt32(truncatingIfNeeded: code), UInt32(code >> 32), 0))
        }
        robotTagCount = robotTags.count
        tags = try engine.buffer(robotTags)
        cells = try engine.buffer(map.apriltag.bitCells.map { SIMD2($0[0], $0[1]) })
        code = try engine.buffer(map.gps.pattern)
    }

    static func make() -> MetalFieldVision? {
        guard let device = MTLCreateSystemDefaultDevice(), let map = try? FieldLandmarkMap.load() else { return nil }
        return try? MetalFieldVision(device: device, map: map)
    }

    func analyze(
        _ buffer: CVPixelBuffer,
        orientation: CGImagePropertyOrientation,
        intrinsics: CameraIntrinsics?,
        detectRobotTags: Bool = false,
        collectDiagnostics: Bool = false,
        tripod: TripodAnchor? = nil
    ) -> FieldAnalysis {
        lastGPUTime = nil
        lastCommandTime = nil
        do {
            let quarterTurns: UInt32
            switch orientation {
            case .up: quarterTurns = 0
            case .right: quarterTurns = 1
            case .down: quarterTurns = 2
            case .left: quarterTurns = 3
            default: return .unavailable
            }
            let swapsAxes = quarterTurns == 1 || quarterTurns == 3
            let (source, retained) = try engine.texture(from: buffer)
            defer { withExtendedLifetime(retained) {} }
            let width = swapsAxes ? source.height : source.width
            let height = swapsAxes ? source.width : source.height
            let gpsSlotCount = map.gps.strips.count * FieldWorkspace.gpsSlotsPerStrip
            let count = gpsSlotCount + robotTagCount
            if workspace?.width != width || workspace?.height != height {
                workspace = try FieldWorkspace(device: engine.device, width: width, height: height, count: count)
            }
            guard let work = workspace else { return .unavailable }
            let calibration = intrinsics.flatMap { k in
                k.isValid && k.width == width && k.height == height ? k : nil
            }
            let robotFit = calibration.flatMap { _ in tripod }.map { input in
                let pose = input.pose
                let mount = input.request.mount
                return MetalRobotFitInput(
                    eye: SIMD4(Float(pose.xM), Float(pose.yM), Float(pose.zM), 0),
                    forward: SIMD4(SIMD3<Float>(pose.forwardVector), 0),
                    up: SIMD4(SIMD3<Float>(pose.upVector), 0),
                    mount: SIMD4(Float(mount.sizeM), Float(mount.heightM), Float(mount.rightM), Float(mount.forwardM)),
                    mountYaw: SIMD4(Float(mount.topYawRad), 0, 0, 0),
                    identity: SIMD4(mount.id, UInt32(work.count), 0, 0)
                )
            }
            let scanTags = detectRobotTags || robotFit != nil
            let lumaFormat: UInt32 = switch CVPixelBufferGetPixelFormatType(buffer) {
            case kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange: 1
            case kCVPixelFormatType_420YpCbCr8BiPlanarFullRange: 2
            default: 0
            }
            let parameters = MetalFrame(
                intrinsics: calibration.map { SIMD4(Float($0.fx), Float($0.fy), Float($0.cx), Float($0.cy)) } ?? .zero,
                counts: SIMD4(
                    quarterTurns,
                    lumaFormat,
                    UInt32(map.gps.strips.count),
                    UInt32(robotTagCount)
                )
            )
            let timing = try engine.run(
                source: source,
                work: work,
                frame: parameters,
                strips: strips,
                tags: tags,
                cells: cells,
                code: code,
                detectRobotTags: scanTags,
                robotFit: robotFit
            )
            lastGPUTime = timing.gpuTime
            lastCommandTime = timing.commandTime
            return read(
                work: work,
                intrinsics: calibration,
                detectRobotTags: scanTags,
                collectDiagnostics: collectDiagnostics,
                fittedRobot: robotFit != nil
            )
        } catch {
            return .unavailable
        }
    }

    private func read(
        work: FieldWorkspace,
        intrinsics: CameraIntrinsics?,
        detectRobotTags: Bool,
        collectDiagnostics: Bool,
        fittedRobot: Bool
    ) -> FieldAnalysis {
        let gpsSlotCount = map.gps.strips.count * FieldWorkspace.gpsSlotsPerStrip
        let activeCount = detectRobotTags ? work.count : gpsSlotCount
        let observations = work.selected.contents().bindMemory(to: MetalObservation.self, capacity: work.count)
        let result = work.result.contents().load(as: MetalPose.self)
        let valid = (0..<activeCount).filter { FieldOutline.Kind(rawValue: observations[$0].identity.x) != nil }

        func makeOutline(_ i: Int) -> FieldOutline? {
            let obs = observations[i]
            guard let kind = FieldOutline.Kind(rawValue: obs.identity.x) else { return nil }
            let points = [obs.image.0, obs.image.1, obs.image.2, obs.image.3].map {
                CGPoint(x: (Double($0.x) + 0.5) / Double(work.width),
                        y: (Double($0.y) + 0.5) / Double(work.height))
            }
            return FieldOutline(kind: kind, id: obs.identity.z, corners: points)
        }

        func buildDiagnostics(localized: Bool, mask: UInt64, fallbackReason: String?) -> FieldDiagnosticsSnapshot? {
            guard collectDiagnostics else { return nil }
            let counters = work.counters.contents().bindMemory(to: UInt32.self, capacity: 4)
            var slots: [StripSlotDiagnostic] = []
            for i in 0..<gpsSlotCount {
                let obs = observations[i]
                guard obs.identity.x == 1 else { continue }
                let accepted = localized && ((mask & (1 << i)) != 0)
                let reason: String? = accepted
                    ? nil
                    : (localized ? "excluded_outlier_from_pose_fit" : fallbackReason)
                slots.append(StripSlotDiagnostic(
                    slot: i,
                    stripID: obs.identity.z,
                    column: Int(obs.world.0.w.rounded()),
                    bits: Int(obs.world.1.w.rounded()),
                    quality: obs.identity.w,
                    acceptedInlier: accepted,
                    rejectionReason: reason
                ))
            }
            return FieldDiagnosticsSnapshot(
                activeTiles: counters[0],
                activeTileCap: UInt32(FieldWorkspace.maxActiveGPSTiles),
                rawObservations: counters[1],
                observationCap: UInt32(FieldWorkspace.maxGPSObservations),
                ambiguousCount: counters[2],
                geometryRejectedCount: counters[3],
                poseStatusCode: result.details.x,
                gpsSlots: slots
            )
        }

        guard result.details.x == 1, let intrinsics else {
            let outlines = valid.compactMap(makeOutline)
            let counters = work.counters.contents().bindMemory(to: UInt32.self, capacity: 4)
            let sawAmbiguous = counters[2] > 0
            let hasGPSOutline = outlines.contains { $0.kind == .gps }
            let status: FieldAnalysis.Status
            let reason: FieldAnalysis.DiagnosticReason
            if intrinsics == nil {
                status = .noCalibration
                reason = .missingIntrinsics
            } else if result.details.x == 3 || (!hasGPSOutline && sawAmbiguous) {
                status = .ambiguous
                reason = .ambiguous
            } else {
                status = .noSupport
                if result.details.x == 5 {
                    reason = .residualRejected
                } else if hasGPSOutline || counters[3] > 0 {
                    reason = .geometryRejected
                } else {
                    reason = .noDecode
                }
            }
            return FieldAnalysis(
                outlines: outlines,
                pose: nil,
                status: status,
                diagnosticReason: reason,
                diagnostics: buildDiagnostics(localized: false, mask: 0, fallbackReason: reason.rawValue)
            )
        }
        let mask = UInt64(result.details.z) | (UInt64(result.details.w) << 32)
        // When localized, emit only geometrically consistent inlier GPS outlines (plus any robot
        // tags) so rejected stray partials do not flicker onto the live overlay.
        let outlines = valid.compactMap { i -> FieldOutline? in
            let obs = observations[i]
            if obs.identity.x == 1 && (mask & (1 << i)) == 0 { return nil }
            return makeOutline(i)
        }
        let strips = Array(Set(valid.filter { mask & (1 << $0) != 0 && observations[$0].identity.x == 1 }
            .map { Int(observations[$0].identity.z) })).sorted()
        let pose = GpsPoseEstimate(
            xM: Double(result.center.x), yM: Double(result.center.y), zM: Double(result.center.z),
            headingRad: Double(result.center.w), reprojectionRMSEPx: Double(result.forward.w),
            inlierRatio: Double(result.up.w), pointCount: Int(result.details.y), stripIDs: strips,
            intrinsicsSource: intrinsics.source, forwardVector: vector(result.forward), upVector: vector(result.up),
            intrinsics: intrinsics, fieldMap: FieldMapIdentity(id: map.id, revision: map.revision)
        )
        let robot = fittedRobot ? work.robotResult.contents().load(as: MetalRobotFitOutput.self) : nil
        let fit = robot.flatMap { result -> RobotTagFit? in
            guard result.residual.y == 1 else { return nil }
            return RobotTagFit(
                xM: Double(result.pose.x), yM: Double(result.pose.y), headingRad: Double(result.pose.z),
                confidence: Double(result.pose.w), reprojectionRMSEPx: Double(result.residual.x)
            )
        }
        return FieldAnalysis(
            outlines: outlines,
            pose: pose,
            status: .localized,
            diagnostics: buildDiagnostics(localized: true, mask: mask, fallbackReason: nil),
            robotFit: fit
        )
    }

    private func vector(_ point: SIMD4<Float>) -> SIMD3<Double> {
        SIMD3(Double(point.x), Double(point.y), Double(point.z))
    }
}
