import Foundation
import Metal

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
