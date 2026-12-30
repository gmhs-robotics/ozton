import CoreGraphics
import Foundation
import Metal

/// Mirrors `TagLandmark` in `AprilTag/AprilTagVision.h`.
struct MetalTagLandmark {
    var identity: SIMD4<UInt32>
}

/// Independent Metal AprilTag (`tag36h11` IDs 200–255) detection pipeline.
/// Constructed lazily only when tag detection is explicitly enabled so standby GPS scanning
/// incurs zero tag shader compilation, buffer allocation, or GPU dispatch.
final class MetalAprilTagPipeline {
    private let context: MetalVisionContext
    private let seedPipeline: any MTLComputePipelineState
    private let detectPipeline: any MTLComputePipelineState
    private let selectPipeline: any MTLComputePipelineState
    private let tagsBuffer: any MTLBuffer
    private let cellsBuffer: any MTLBuffer
    private let tagCount: Int
    private let tileCountBuffer: any MTLBuffer
    private let candidateCountBuffer: any MTLBuffer
    private var workspace: (width: Int, height: Int, tiles: any MTLBuffer, candidates: any MTLBuffer, selected: any MTLBuffer)?

    init(context: MetalVisionContext) throws {
        self.context = context
        seedPipeline = try context.pipeline("aprilTagSeeds")
        detectPipeline = try context.pipeline("aprilTagDetect")
        selectPipeline = try context.pipeline("aprilTagSelect")
        let landmarks = RobotTagFamily.codes.enumerated().map { index, code in
            let id = RobotTagFamily.firstID + UInt32(index)
            return MetalTagLandmark(
                identity: SIMD4(id, UInt32(truncatingIfNeeded: code), UInt32(code >> 32), 0)
            )
        }
        tagCount = landmarks.count
        tagsBuffer = try context.buffer(landmarks)
        tileCountBuffer = try context.buffer([UInt32(0)])
        candidateCountBuffer = try context.buffer([UInt32(0)])
        cellsBuffer = try context.buffer(RobotTagFamily.bitCells)
    }

    /// Detects unique robot AprilTags directly from an upright `.r8Unorm` luminance texture.
    /// When GPS is skipped (locked tripod mode) and the source buffer requires rotation or range
    /// conversion, `fieldLuma` is encoded inside this same command buffer before `aprilTagDetect`.
    func detect(
        luma: any MTLTexture,
        source: (any MTLTexture)? = nil,
        needsLumaConversion: Bool = false,
        quarterTurns: UInt32 = 0,
        lumaFormat: UInt32 = 2
    ) throws -> (outlines: [FieldOutline], gpuTime: TimeInterval, commandTime: TimeInterval) {
        let cmdStart = ContinuousClock.now
        let grid = MTLSize(width: (luma.width + 11) / 12, height: (luma.height + 7) / 8, depth: 1)
        let candidateCount = grid.width * grid.height
        let work = try ensureWorkspace(width: luma.width, height: luma.height, candidateCount: candidateCount)

        guard let command = context.queue.makeCommandBuffer() else {
            throw MetalVisionContext.Failure.command
        }
        command.label = "Ozton AprilTag detection"

        if needsLumaConversion, let source {
            var frame = MetalFrame(
                intrinsics: .zero,
                counts: SIMD4(quarterTurns, lumaFormat, 0, 0)
            )
            guard let encoder = command.makeComputeCommandEncoder() else {
                throw MetalVisionContext.Failure.command
            }
            encoder.label = "fieldLuma"
            context.encodeLuma(encoder: encoder, source: source, target: luma, frame: &frame)
            encoder.endEncoding()
        }

        // The serial analysis queue waits for selection before reusing these shared counters.
        tileCountBuffer.contents().storeBytes(of: UInt32(0), as: UInt32.self)
        try MetalVisionContext.encodeCompute(command, pipeline: seedPipeline, grid: grid, label: "aprilTagSeeds") {
            $0.setTexture(luma, index: 0)
            $0.setBuffer(work.tiles, offset: 0, index: 0)
            $0.setBuffer(tileCountBuffer, offset: 0, index: 1)
        }

        candidateCountBuffer.contents().storeBytes(of: UInt32(0), as: UInt32.self)
        var count = UInt32(tagCount)
        try MetalVisionContext.encodeCompute(
            command, pipeline: detectPipeline,
            grid: MTLSize(width: candidateCount, height: 1, depth: 1), label: "aprilTagDetect"
        ) {
            $0.setTexture(luma, index: 0)
            $0.setBytes(&count, length: MemoryLayout<UInt32>.stride, index: 0)
            $0.setBuffer(tagsBuffer, offset: 0, index: 1)
            $0.setBuffer(cellsBuffer, offset: 0, index: 2)
            $0.setBuffer(work.candidates, offset: 0, index: 3)
            $0.setBuffer(candidateCountBuffer, offset: 0, index: 4)
            $0.setBuffer(work.tiles, offset: 0, index: 5)
            $0.setBuffer(tileCountBuffer, offset: 0, index: 6)
        }

        try MetalVisionContext.encodeCompute(
            command,
            pipeline: selectPipeline,
            grid: MTLSize(width: tagCount, height: 1, depth: 1),
            label: "aprilTagSelect"
        ) {
            $0.setBuffer(work.candidates, offset: 0, index: 0)
            $0.setBuffer(candidateCountBuffer, offset: 0, index: 1)
            $0.setBuffer(work.selected, offset: 0, index: 2)
        }

        command.commit()
        command.waitUntilCompleted()
        let duration = cmdStart.duration(to: ContinuousClock.now)
        let commandTime = Double(duration.components.seconds) + Double(duration.components.attoseconds) / 1e18
        guard command.status == .completed else {
            throw command.error ?? MetalVisionContext.Failure.command
        }

        let selectedPtr = work.selected.contents().bindMemory(to: MetalObservation.self, capacity: tagCount)
        var outlines: [FieldOutline] = []
        for i in 0..<tagCount {
            let obs = selectedPtr[i]
            guard obs.identity.x == 4 else { continue }
            let corners = [obs.image.0, obs.image.1, obs.image.2, obs.image.3].map {
                CGPoint(
                    x: (Double($0.x) + 0.5) / Double(luma.width),
                    y: (Double($0.y) + 0.5) / Double(luma.height)
                )
            }
            outlines.append(FieldOutline(kind: .robotTag, id: obs.identity.z, corners: corners))
        }
        return (outlines, command.gpuEndTime - command.gpuStartTime, commandTime)
    }

    private func ensureWorkspace(
        width: Int, height: Int, candidateCount: Int
    ) throws -> (width: Int, height: Int, tiles: any MTLBuffer, candidates: any MTLBuffer, selected: any MTLBuffer) {
        if let existing = workspace, existing.width == width, existing.height == height {
            return existing
        }
        guard let tiles = context.device.makeBuffer(
                  length: candidateCount * MemoryLayout<SIMD4<UInt16>>.stride,
                  options: .storageModePrivate
              ),
              let candidates = context.device.makeBuffer(
                  length: candidateCount * MemoryLayout<MetalObservation>.stride,
                  options: .storageModePrivate
              ),
              let selected = context.device.makeBuffer(
                  length: tagCount * MemoryLayout<MetalObservation>.stride,
                  options: .storageModeShared
              )
        else { throw MetalVisionContext.Failure.resource }
        let created = (width, height, tiles, candidates, selected)
        workspace = created
        return created
    }
}
