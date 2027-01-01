import CoreGraphics
import Foundation
import Metal
import simd

/// Independent Metal pipeline for stock VEX GPS strip detection, pose fitting,
/// local contrast-adaptive verification, and junction refinement.
/// Contains zero AprilTag kernels, buffers, or family constants.
final class MetalGPSPipeline {
    private let context: MetalVisionContext
    let field: GPSField
    private let stripsBuffer: any MTLBuffer
    private let codeBuffer: any MTLBuffer
    private let wordBuffer: any MTLBuffer
    private let coarsePipeline: any MTLComputePipelineState
    private let decodePipeline: any MTLComputePipelineState
    private let selectPipeline: any MTLComputePipelineState
    private let posePipeline: any MTLComputePipelineState
    private let choosePipeline: any MTLComputePipelineState
    private let projectedPipeline: any MTLComputePipelineState
    private let refineJunctionsPipeline: any MTLComputePipelineState
    private var workspace: GPSWorkspace?

    init(context: MetalVisionContext, field: GPSField = .portable) throws {
        self.context = context
        self.field = field
        coarsePipeline = try context.pipeline("gpsCoarse")
        decodePipeline = try context.pipeline("gpsDecode")
        selectPipeline = try context.pipeline("gpsSelect")
        posePipeline = try context.pipeline("gpsPoseCandidates")
        choosePipeline = try context.pipeline("gpsPoseSelect")
        projectedPipeline = try context.pipeline("gpsProjected")
        refineJunctionsPipeline = try context.pipeline("gpsPoseRefineJunctions")

        let pattern = field.pattern
        // Thirty columns give the stock strips distance six, enough to recover
        // either two wrong bits plus one erasure or five erasures.
        let correctionLength: UInt32 = 30
        let distance = field.minimumCodeDistance(length: Int(correctionLength), pattern: pattern)
        let correction = correctionLength | (distance << 16)
        stripsBuffer = try context.buffer(field.strips.map { strip in
            MetalStrip(
                origin: SIMD4(strip.startTopCornerM, 0),
                column: SIMD4(strip.columnTangent * field.columnWidth, 0),
                down: SIMD4(0, 0, -field.rowHeightM, 0),
                identity: SIMD4(strip.id, UInt32(strip.phase), UInt32(field.columnsPerStrip), correction)
            )
        })
        codeBuffer = try context.buffer(pattern)
        // A shorter observed span uses the low bits of the same phase word.
        wordBuffer = try context.buffer(pattern.indices.map { phase in
            var word: UInt32 = 0
            for bit in 0..<UInt32.bitWidth {
                word |= UInt32(pattern[(phase + bit) % pattern.count]) << bit
            }
            return word
        })
    }

    /// Runs the GPS pipeline on an upright `.r8Unorm` luma texture.
    /// When the source needs rotation or range conversion, `fieldLuma`
    /// is encoded inside the same command buffer before `gpsCoarse`.
    func analyze(
        source: any MTLTexture,
        luma: any MTLTexture,
        needsLumaConversion: Bool,
        quarterTurns: UInt32,
        lumaFormat: UInt32,
        intrinsics: CameraIntrinsics?,
        collectDiagnostics: Bool
    ) throws -> GPSPipelineResult {
        let cmdStart = ContinuousClock.now
        let width = luma.width
        let height = luma.height
        if workspace?.width != width || workspace?.height != height {
            workspace = try GPSWorkspace(
                device: context.device,
                width: width,
                height: height,
                stripCount: field.strips.count,
                columnsPerStrip: field.columnsPerStrip
            )
        }
        guard let work = workspace else { throw MetalVisionContext.Failure.resource }
        let calibration = intrinsics.flatMap { k in
            k.isValid && k.width == width && k.height == height ? k : nil
        }

        guard let command = context.queue.makeCommandBuffer() else {
            throw MetalVisionContext.Failure.command
        }
        command.label = "Ozton GPS detection and SE(3) pose fit"

        var frame = MetalFrame(
            intrinsics: calibration.map { SIMD4(Float($0.fx), Float($0.fy), Float($0.cx), Float($0.cy)) } ?? .zero,
            counts: SIMD4(quarterTurns, lumaFormat, UInt32(field.strips.count), 0)
        )

        guard let blit = command.makeBlitCommandEncoder() else { throw MetalVisionContext.Failure.command }
        blit.fill(buffer: work.counters, range: 0..<work.counters.length, value: 0)
        blit.endEncoding()

        if needsLumaConversion {
            guard let encoder = command.makeComputeCommandEncoder() else {
                throw MetalVisionContext.Failure.command
            }
            encoder.label = "fieldLuma"
            context.encodeLuma(encoder: encoder, source: source, target: luma, frame: &frame)
            encoder.endEncoding()
        }

        try MetalVisionContext.encodeCompute(command, pipeline: coarsePipeline, grid: work.coarseGrid, label: "gpsCoarse") {
            $0.setTexture(luma, index: 0)
            $0.setBuffer(work.activeTiles, offset: 0, index: 0)
            $0.setBuffer(work.counters, offset: 0, index: 1)
        }

        guard let decode = command.makeComputeCommandEncoder() else { throw MetalVisionContext.Failure.command }
        decode.label = "gpsDecode"
        decode.setComputePipelineState(decodePipeline)
        decode.setBytes(&frame, length: MemoryLayout<MetalFrame>.stride, index: 0)
        decode.setTexture(luma, index: 0)
        decode.setBuffer(stripsBuffer, offset: 0, index: 1)
        decode.setBuffer(codeBuffer, offset: 0, index: 2)
        decode.setBuffer(work.activeTiles, offset: 0, index: 3)
        decode.setBuffer(work.counters, offset: 0, index: 4)
        decode.setBuffer(work.gpsObservations, offset: 0, index: 5)
        decode.setBuffer(wordBuffer, offset: 0, index: 6)
        decode.dispatchThreadgroups(
            MTLSize(width: GPSWorkspace.maxActiveGPSTiles, height: 1, depth: 1),
            threadsPerThreadgroup: MTLSize(width: 18, height: 1, depth: 1)
        )
        decode.endEncoding()

        try MetalVisionContext.encodeCompute(
            command,
            pipeline: selectPipeline,
            grid: MTLSize(width: work.slotCount, height: 1, depth: 1),
            label: "gpsSelect"
        ) {
            $0.setBuffer(work.gpsObservations, offset: 0, index: 0)
            $0.setBuffer(work.counters, offset: 0, index: 1)
            $0.setBuffer(work.selected, offset: 0, index: 2)
        }

        try MetalVisionContext.encodeCompute(
            command,
            pipeline: posePipeline,
            grid: MTLSize(width: GPSWorkspace.poseHypothesisCount(gpsSlots: work.slotCount), height: 1, depth: 1),
            label: "gpsPoseCandidates"
        ) {
            $0.setBytes(&frame, length: MemoryLayout<MetalFrame>.stride, index: 0)
            $0.setBuffer(work.selected, offset: 0, index: 1)
            $0.setBuffer(work.hypotheses, offset: 0, index: 2)
        }

        try MetalVisionContext.encodeCompute(
            command,
            pipeline: choosePipeline,
            grid: MTLSize(width: 1, height: 1, depth: 1),
            label: "gpsPoseSelect"
        ) {
            $0.setBytes(&frame, length: MemoryLayout<MetalFrame>.stride, index: 0)
            $0.setBuffer(work.selected, offset: 0, index: 1)
            $0.setBuffer(work.hypotheses, offset: 0, index: 2)
            $0.setBuffer(work.result, offset: 0, index: 3)
        }

        if frame.intrinsics.x > 0 {
            func projectGPS(writeOutlines: Bool) throws {
                var output: UInt32 = writeOutlines ? 1 : 0
                try MetalVisionContext.encodeCompute(
                    command,
                    pipeline: projectedPipeline,
                    grid: MTLSize(width: field.strips.count, height: 1, depth: 1),
                    label: writeOutlines ? "gpsProjectedOutlines" : "gpsProjectedJunctions"
                ) {
                    $0.setBytes(&frame, length: MemoryLayout<MetalFrame>.stride, index: 0)
                    $0.setTexture(luma, index: 0)
                    $0.setBuffer(stripsBuffer, offset: 0, index: 1)
                    $0.setBuffer(codeBuffer, offset: 0, index: 2)
                    $0.setBuffer(work.result, offset: 0, index: 3)
                    $0.setBuffer(work.verifiedStrips, offset: 0, index: 4)
                    $0.setBuffer(work.gpsJunctions, offset: 0, index: 5)
                    $0.setBuffer(work.gpsJunctionCounts, offset: 0, index: 6)
                    $0.setBytes(&output, length: MemoryLayout<UInt32>.stride, index: 7)
                }
            }
            try projectGPS(writeOutlines: false)
            try MetalVisionContext.encodeCompute(
                command,
                pipeline: refineJunctionsPipeline,
                grid: MTLSize(width: 1, height: 1, depth: 1),
                label: "gpsPoseRefineJunctions"
            ) {
                $0.setBytes(&frame, length: MemoryLayout<MetalFrame>.stride, index: 0)
                $0.setBuffer(work.selected, offset: 0, index: 1)
                $0.setBuffer(stripsBuffer, offset: 0, index: 2)
                $0.setBuffer(work.gpsJunctions, offset: 0, index: 3)
                $0.setBuffer(work.gpsJunctionCounts, offset: 0, index: 4)
                $0.setBuffer(work.result, offset: 0, index: 5)
            }
            try projectGPS(writeOutlines: true)
        }

        command.commit()
        command.waitUntilCompleted()
        let cmdDuration = cmdStart.duration(to: ContinuousClock.now)
        let commandTime = Double(cmdDuration.components.seconds) + Double(cmdDuration.components.attoseconds) / 1e18
        guard command.status == .completed else {
            throw command.error ?? MetalVisionContext.Failure.command
        }
        return GPSPipelineResult.read(
            field: field,
            work: work,
            intrinsics: calibration,
            collectDiagnostics: collectDiagnostics,
            gpuTime: command.gpuEndTime - command.gpuStartTime,
            commandTime: commandTime
        )
    }
}

/// Mirrors `StripLandmark` in `GPS/GPSVision.h`.
struct MetalStrip {
    var origin, column, down: SIMD4<Float>
    var identity: SIMD4<UInt32>
}

/// Mirrors `ActiveGPSTile` in `GPS/GPSVision.h`.
struct MetalActiveGPSTile {
    var origin: SIMD2<Float>
    var tangent: SIMD2<Float>
}

/// Mirrors `PoseResult` in `GPS/GPSVision.h`.
struct MetalPose {
    var center, forward, up: SIMD4<Float>
    var details: SIMD4<UInt32>
    var junctionCounts: SIMD4<UInt32>
}

/// Mirrors `VerifiedStrip` in `GPS/GPSVision.h`.
struct MetalVerifiedStrip {
    var image: (SIMD2<Float>, SIMD2<Float>, SIMD2<Float>, SIMD2<Float>)
    var span: SIMD4<UInt32>
}

/// Mirrors `GPSJunction` in `GPS/GPSVision.h`.
struct MetalGPSJunction {
    var world: SIMD4<Float>
    var image: SIMD2<Float>
}

final class GPSWorkspace {
    static let maxActiveGPSTiles = 16384
    static let maxGPSObservations = 8192
    static let gpsSlotsPerStrip = 2

    static func poseHypothesisCount(gpsSlots: Int) -> Int { 2 * gpsSlots * gpsSlots }

    let width, height, slotCount: Int
    let coarseGrid: MTLSize
    let counters: any MTLBuffer
    let activeTiles: any MTLBuffer
    let gpsObservations: any MTLBuffer
    let selected: any MTLBuffer
    let hypotheses: any MTLBuffer
    let result: any MTLBuffer
    let verifiedStrips: any MTLBuffer
    let gpsJunctions: any MTLBuffer
    let gpsJunctionCounts: any MTLBuffer

    init(device: any MTLDevice, width: Int, height: Int, stripCount: Int, columnsPerStrip: Int) throws {
        self.width = width
        self.height = height
        slotCount = stripCount * Self.gpsSlotsPerStrip
        coarseGrid = MTLSize(width: (width + 15) / 16, height: (height + 7) / 8, depth: 1)

        guard let counters = device.makeBuffer(length: MemoryLayout<UInt32>.stride * 4, options: .storageModeShared),
              let activeTiles = device.makeBuffer(
                  length: Self.maxActiveGPSTiles * MemoryLayout<MetalActiveGPSTile>.stride,
                  options: .storageModePrivate
              ),
              let gpsObservations = device.makeBuffer(
                  length: Self.maxGPSObservations * MemoryLayout<MetalObservation>.stride,
                  options: .storageModePrivate
              ),
              let selected = device.makeBuffer(
                  length: slotCount * MemoryLayout<MetalObservation>.stride,
                  options: .storageModeShared
              ),
              let hypotheses = device.makeBuffer(
                  length: Self.poseHypothesisCount(gpsSlots: slotCount) * MemoryLayout<MetalPose>.stride,
                  options: .storageModePrivate
              ),
              let result = device.makeBuffer(
                  length: MemoryLayout<MetalPose>.stride,
                  options: .storageModeShared
              ),
              let verifiedStrips = device.makeBuffer(
                  length: slotCount * MemoryLayout<MetalVerifiedStrip>.stride,
                  options: .storageModeShared
              ),
              let gpsJunctions = device.makeBuffer(
                  length: stripCount * columnsPerStrip * MemoryLayout<MetalGPSJunction>.stride,
                  options: .storageModePrivate
              ),
              let gpsJunctionCounts = device.makeBuffer(
                  length: stripCount * MemoryLayout<UInt32>.stride,
                  options: .storageModePrivate
              )
        else { throw MetalVisionContext.Failure.resource }

        self.counters = counters
        self.activeTiles = activeTiles
        self.gpsObservations = gpsObservations
        self.selected = selected
        self.hypotheses = hypotheses
        self.result = result
        self.verifiedStrips = verifiedStrips
        self.gpsJunctions = gpsJunctions
        self.gpsJunctionCounts = gpsJunctionCounts
    }
}

struct GPSPipelineResult: Sendable {
    let outlines: [FieldOutline]
    let pose: GpsPoseEstimate?
    let status: FieldAnalysis.Status
    let diagnosticReason: FieldAnalysis.DiagnosticReason
    let diagnostics: FieldDiagnosticsSnapshot?
    let gpuTime: TimeInterval
    let commandTime: TimeInterval

    static func read(
        field: GPSField,
        work: GPSWorkspace,
        intrinsics: CameraIntrinsics?,
        collectDiagnostics: Bool,
        gpuTime: TimeInterval,
        commandTime: TimeInterval
    ) -> GPSPipelineResult {
        let observations = work.selected.contents().bindMemory(to: MetalObservation.self, capacity: work.slotCount)
        let result = work.result.contents().load(as: MetalPose.self)
        let valid = (0..<work.slotCount).filter { observations[$0].identity.x == 1 }

        func outline(id: UInt32, image: [SIMD2<Float>]) -> FieldOutline {
            let points = image.map {
                CGPoint(
                    x: (Double($0.x) + 0.5) / Double(work.width),
                    y: (Double($0.y) + 0.5) / Double(work.height)
                )
            }
            return FieldOutline(kind: .gps, id: id, corners: points)
        }

        func makeOutline(_ i: Int) -> FieldOutline {
            let obs = observations[i]
            return outline(id: obs.identity.z, image: [obs.image.0, obs.image.1, obs.image.2, obs.image.3])
        }

        func buildDiagnostics(
            localized: Bool,
            mask: UInt64,
            fallbackReason: String?,
            verifiedStrips: [MetalVerifiedStrip] = [],
            junctionInliers: [GPSJunctionDiagnostic] = []
        ) -> FieldDiagnosticsSnapshot? {
            guard collectDiagnostics else { return nil }
            let counters = work.counters.contents().bindMemory(to: UInt32.self, capacity: 4)
            var slots: [StripSlotDiagnostic] = []
            for i in 0..<work.slotCount {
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
                    rejectionReason: reason,
                    reprojectionRMSEPx: localized ? intrinsics.flatMap {
                        Self.reprojectionError(obs, pose: result, intrinsics: $0)
                    } : nil
                ))
            }
            return FieldDiagnosticsSnapshot(
                activeTiles: counters[0],
                activeTileCap: UInt32(GPSWorkspace.maxActiveGPSTiles),
                rawObservations: counters[1],
                observationCap: UInt32(GPSWorkspace.maxGPSObservations),
                ambiguousCount: counters[2],
                geometryRejectedCount: counters[3],
                poseStatusCode: result.details.x,
                gpsSlots: slots,
                gpsJunctionInliers: junctionInliers,
                verifiedGPSOutlines: verifiedStrips.map {
                    VerifiedGPSOutlineDiagnostic(stripID: $0.span.x, column: $0.span.y, bits: $0.span.z)
                }
            )
        }

        guard result.details.x == 1, let intrinsics else {
            let outlines = valid.map(makeOutline)
            let counters = work.counters.contents().bindMemory(to: UInt32.self, capacity: 4)
            let sawAmbiguous = counters[2] > 0
            let hasGPSOutline = !outlines.isEmpty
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
            return GPSPipelineResult(
                outlines: outlines,
                pose: nil,
                status: status,
                diagnosticReason: reason,
                diagnostics: buildDiagnostics(localized: false, mask: 0, fallbackReason: reason.rawValue),
                gpuTime: gpuTime,
                commandTime: commandTime
            )
        }

        let mask = UInt64(result.details.z) | (UInt64(result.details.w) << 32)
        let verified = work.verifiedStrips.contents().bindMemory(to: MetalVerifiedStrip.self, capacity: work.slotCount)
        let verifiedStrips = UnsafeBufferPointer(start: verified, count: work.slotCount).filter { $0.span.x != 0 }
        let fittedOutlines = valid.compactMap { i -> FieldOutline? in
            let obs = observations[i]
            guard (mask & (1 << i)) != 0 else { return nil }
            let begin = UInt32(obs.world.0.w)
            let end = begin + UInt32(obs.world.1.w)
            // Preserve a disjoint decoded span when projection cannot verify it.
            if verifiedStrips.contains(where: {
                $0.span.x == obs.identity.z && $0.span.y < end && begin < $0.span.y + $0.span.z
            }) { return nil }
            return makeOutline(i)
        }
        let verifiedOutlines = verifiedStrips.map { strip in
            outline(id: strip.span.x, image: [strip.image.0, strip.image.1, strip.image.2, strip.image.3])
        }
        let junctionInliers = field.strips.enumerated().compactMap { index, strip -> GPSJunctionDiagnostic? in
            let points = result.junctionCounts[index]
            return points > 0 ? GPSJunctionDiagnostic(stripID: strip.id, points: points) : nil
        }
        let fittedStrips = valid.filter { mask & (1 << $0) != 0 }.map { Int(observations[$0].identity.z) }
        let strips = Set(fittedStrips + junctionInliers.map { Int($0.stripID) }).sorted()
        let pose = GpsPoseEstimate(
            xM: Double(result.center.x), yM: Double(result.center.y), zM: Double(result.center.z),
            headingRad: Double(result.center.w), reprojectionRMSEPx: Double(result.forward.w),
            inlierRatio: Double(result.up.w), pointCount: Int(result.details.y), stripIDs: strips,
            intrinsicsSource: intrinsics.source,
            forwardVector: SIMD3(Double(result.forward.x), Double(result.forward.y), Double(result.forward.z)),
            upVector: SIMD3(Double(result.up.x), Double(result.up.y), Double(result.up.z)),
            intrinsics: intrinsics,
            fieldMap: field.identity
        )
        return GPSPipelineResult(
            outlines: fittedOutlines + verifiedOutlines,
            pose: pose,
            status: .localized,
            diagnosticReason: .none,
            diagnostics: buildDiagnostics(
                localized: true, mask: mask, fallbackReason: nil, verifiedStrips: verifiedStrips,
                junctionInliers: junctionInliers
            ),
            gpuTime: gpuTime,
            commandTime: commandTime
        )
    }

    private static func reprojectionError(
        _ observation: MetalObservation, pose: MetalPose, intrinsics: CameraIntrinsics
    ) -> Float? {
        func xyz(_ p: SIMD4<Float>) -> SIMD3<Float> { SIMD3(p.x, p.y, p.z) }
        let forward = xyz(pose.forward)
        let up = xyz(pose.up)
        let worldToCamera = simd_transpose(simd_float3x3(simd_cross(forward, up), -up, forward))
        let eye = xyz(pose.center)
        let focal = SIMD2(Float(intrinsics.fx), Float(intrinsics.fy))
        let center = SIMD2(Float(intrinsics.cx), Float(intrinsics.cy))
        let points = [observation.world.0, observation.world.1, observation.world.2, observation.world.3]
        let pixels = [observation.image.0, observation.image.1, observation.image.2, observation.image.3]
        var squaredError: Float = 0
        for (world, pixel) in zip(points, pixels) {
            let p = worldToCamera * (xyz(world) - eye)
            guard p.z > 0 else { return nil }
            let reprojection = focal * SIMD2(p.x, p.y) / p.z + center
            squaredError += simd_length_squared(reprojection - pixel)
        }
        return squaredError.isFinite ? sqrt(squaredError / 4) : nil
    }
}
