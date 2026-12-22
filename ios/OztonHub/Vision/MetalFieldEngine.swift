import CoreVideo
import Foundation
import Metal

// Mirror FieldVision.h. The buffer ABI uses only fixed-width SIMD vectors and arrays.
struct MetalFrame {
    var intrinsics: SIMD4<Float>
    var counts: SIMD4<UInt32>
}

struct MetalStrip {
    var origin, column, down: SIMD4<Float>
    var identity: SIMD4<UInt32>
}

struct MetalTag {
    var world: (SIMD4<Float>, SIMD4<Float>, SIMD4<Float>, SIMD4<Float>)
    var identity: SIMD4<UInt32>
}

struct MetalActiveGPSTile {
    var origin: SIMD2<Float>
    var tangent: SIMD2<Float>
}

struct MetalObservation {
    var image: (SIMD2<Float>, SIMD2<Float>, SIMD2<Float>, SIMD2<Float>)
    var world: (SIMD4<Float>, SIMD4<Float>, SIMD4<Float>, SIMD4<Float>)
    var identity: SIMD4<UInt32>
}

struct MetalPose {
    var center, forward, up: SIMD4<Float>
    var details: SIMD4<UInt32>
    var junctionCounts: SIMD4<UInt32>
}

struct MetalVerifiedStrip {
    var image: (SIMD2<Float>, SIMD2<Float>, SIMD2<Float>, SIMD2<Float>)
    var span: SIMD4<UInt32>
}

struct MetalGPSJunction {
    var world: SIMD4<Float>
    var image: SIMD2<Float>
}

struct MetalRobotFitInput {
    var eye, forward, up, mount, mountYaw: SIMD4<Float>
    var identity: SIMD4<UInt32>
}

struct MetalRobotFitOutput {
    var pose, residual: SIMD4<Float>
}

/// Opt-in per-pass GPU timings collected only when a caller requests stage profiling.
struct MetalStageTimings: Equatable, Sendable {
    var blit: TimeInterval = 0
    var luma: TimeInterval = 0
    var gpsCoarse: TimeInterval = 0
    var gpsDecode: TimeInterval = 0
    var tags: TimeInterval = 0
    var select: TimeInterval = 0
    var pose: TimeInterval = 0
    var choose: TimeInterval = 0
    var gpsProjected: TimeInterval = 0
    var refineJunctions: TimeInterval = 0
    var tripodRobot: TimeInterval = 0

    var totalGPU: TimeInterval {
        blit + luma + gpsCoarse + gpsDecode + tags + select + pose + choose
            + gpsProjected + refineJunctions + tripodRobot
    }
}

final class FieldWorkspace {
    static let maxActiveGPSTiles = 16384
    static let maxGPSObservations = 8192
    static let gpsSlotsPerStrip = 2

    static func poseHypothesisCount(gpsSlots: Int) -> Int { 2 * gpsSlots * gpsSlots }

    let width, height, count: Int
    let coarseGrid, tagGrid: MTLSize
    let luma: any MTLTexture
    let counters: any MTLBuffer
    let activeTiles: any MTLBuffer
    let gpsObservations: any MTLBuffer
    let emptyTags: any MTLBuffer
    private var tagsBuffer: (any MTLBuffer)?
    let selected, hypotheses, result, verifiedStrips, robotResult: any MTLBuffer
    let gpsJunctions, gpsJunctionCounts: any MTLBuffer
    private let device: any MTLDevice

    init(device: any MTLDevice, width: Int, height: Int, count: Int, stripCount: Int, columnsPerStrip: Int) throws {
        self.device = device
        self.width = width
        self.height = height
        self.count = count
        coarseGrid = MTLSize(width: (width + 15) / 16, height: (height + 7) / 8, depth: 1)
        tagGrid = MTLSize(width: (width + 11) / 12, height: (height + 7) / 8, depth: 1)

        let descriptor = MTLTextureDescriptor.texture2DDescriptor(
            pixelFormat: .r16Float, width: width, height: height, mipmapped: false
        )
        descriptor.storageMode = .private
        descriptor.usage = [.shaderRead, .shaderWrite]

        guard let luma = device.makeTexture(descriptor: descriptor),
              let counters = device.makeBuffer(length: MemoryLayout<UInt32>.stride * 4, options: .storageModeShared),
              let activeTiles = device.makeBuffer(
                  length: Self.maxActiveGPSTiles * MemoryLayout<MetalActiveGPSTile>.stride,
                  options: .storageModePrivate
              ),
              let gpsObservations = device.makeBuffer(
                  length: Self.maxGPSObservations * MemoryLayout<MetalObservation>.stride,
                  options: .storageModePrivate
              ),
              let emptyTags = device.makeBuffer(
                  length: MemoryLayout<MetalObservation>.stride,
                  options: .storageModePrivate
              ),
              let selected = device.makeBuffer(
                  length: count * MemoryLayout<MetalObservation>.stride,
                  options: .storageModeShared
              ),
              let hypotheses = device.makeBuffer(
                  length: Self.poseHypothesisCount(gpsSlots: 4 * Self.gpsSlotsPerStrip) * MemoryLayout<MetalPose>.stride,
                  options: .storageModePrivate
              ),
              let result = device.makeBuffer(
                  length: MemoryLayout<MetalPose>.stride,
                  options: .storageModeShared
              ),
              let verifiedStrips = device.makeBuffer(
                  length: stripCount * Self.gpsSlotsPerStrip * MemoryLayout<MetalVerifiedStrip>.stride,
                  options: .storageModeShared
              ),
              let gpsJunctions = device.makeBuffer(
                  length: stripCount * columnsPerStrip * MemoryLayout<MetalGPSJunction>.stride,
                  options: .storageModePrivate
              ),
              let gpsJunctionCounts = device.makeBuffer(
                  length: stripCount * MemoryLayout<UInt32>.stride,
                  options: .storageModePrivate
              ),
              let robotResult = device.makeBuffer(
                  length: MemoryLayout<MetalRobotFitOutput>.stride,
                  options: .storageModeShared
              )
        else { throw MetalFieldEngine.Failure.resource }

        self.luma = luma
        self.counters = counters
        self.activeTiles = activeTiles
        self.gpsObservations = gpsObservations
        self.emptyTags = emptyTags
        self.selected = selected
        self.hypotheses = hypotheses
        self.result = result
        self.verifiedStrips = verifiedStrips
        self.gpsJunctions = gpsJunctions
        self.gpsJunctionCounts = gpsJunctionCounts
        self.robotResult = robotResult
    }

    /// Lazily allocates the dense robot-tag candidate buffer only when robot tag scanning is requested.
    func tagCandidatesBuffer() throws -> any MTLBuffer {
        if let existing = tagsBuffer { return existing }
        guard let buffer = device.makeBuffer(
            length: tagGrid.width * tagGrid.height * MemoryLayout<MetalObservation>.stride,
            options: .storageModePrivate
        ) else { throw MetalFieldEngine.Failure.resource }
        tagsBuffer = buffer
        return buffer
    }
}

final class MetalFieldEngine {
    enum Failure: Error { case resource, function(String), command, pixelBuffer }

    let device: any MTLDevice
    private let queue: any MTLCommandQueue
    private let cache: CVMetalTextureCache
    private let luma, gpsCoarse, gpsDecode, tags, select, pose, choose: any MTLComputePipelineState
    private let gpsProjected, refineJunctions, tripodRobot: any MTLComputePipelineState

    init(device: any MTLDevice) throws {
        self.device = device
        var cache: CVMetalTextureCache?
        guard CVMetalTextureCacheCreate(nil, nil, device, nil, &cache) == kCVReturnSuccess,
              let cache, let queue = device.makeCommandQueue() else { throw Failure.resource }
        self.cache = cache
        self.queue = queue
        let library = try device.makeDefaultLibrary(bundle: .main)
        func pipeline(_ name: String) throws -> any MTLComputePipelineState {
            guard let function = library.makeFunction(name: name) else { throw Failure.function(name) }
            return try device.makeComputePipelineState(function: function)
        }
        luma = try pipeline("fieldLuma")
        gpsCoarse = try pipeline("fieldGPSCoarse")
        gpsDecode = try pipeline("fieldGPSDecode")
        gpsProjected = try pipeline("fieldGPSProjected")
        refineJunctions = try pipeline("fieldPoseRefineJunctions")
        tags = try pipeline("fieldTags")
        select = try pipeline("fieldSelect")
        pose = try pipeline("fieldPoseCandidates")
        choose = try pipeline("fieldPoseSelect")
        tripodRobot = try pipeline("tripodRobotPose")
    }

    func buffer<T>(_ values: [T]) throws -> any MTLBuffer {
        guard let buffer = values.withUnsafeBytes({ bytes -> (any MTLBuffer)? in
            guard let address = bytes.baseAddress else { return nil }
            return device.makeBuffer(bytes: address, length: bytes.count, options: .storageModeShared)
        }) else { throw Failure.resource }
        return buffer
    }

    func texture(from buffer: CVPixelBuffer) throws -> (any MTLTexture, CVMetalTexture) {
        let pixelFormat: MTLPixelFormat
        let width: Int
        let height: Int
        switch CVPixelBufferGetPixelFormatType(buffer) {
        case kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange:
            guard CVPixelBufferGetPlaneCount(buffer) == 2 else { throw Failure.pixelBuffer }
            pixelFormat = .r8Unorm
            width = CVPixelBufferGetWidthOfPlane(buffer, 0)
            height = CVPixelBufferGetHeightOfPlane(buffer, 0)
        case kCVPixelFormatType_32BGRA:
            pixelFormat = .bgra8Unorm
            width = CVPixelBufferGetWidth(buffer)
            height = CVPixelBufferGetHeight(buffer)
        default:
            throw Failure.pixelBuffer
        }
        var image: CVMetalTexture?
        let code = CVMetalTextureCacheCreateTextureFromImage(
            nil, cache, buffer, nil, pixelFormat, width, height, 0, &image
        )
        guard code == kCVReturnSuccess, let image, let texture = CVMetalTextureGetTexture(image) else {
            throw Failure.pixelBuffer
        }
        return (texture, image)
    }

    func run(source: any MTLTexture, work: FieldWorkspace, frame: MetalFrame,
             strips: any MTLBuffer, tags tagMap: any MTLBuffer, cells: any MTLBuffer,
             code: any MTLBuffer, detectRobotTags: Bool,
             robotFit: MetalRobotFitInput?,
             stageTimings: UnsafeMutablePointer<MetalStageTimings>? = nil) throws -> (gpuTime: TimeInterval, commandTime: TimeInterval) {
        let cmdStart = ContinuousClock.now
        let measureStages = stageTimings != nil
        var sharedCommand: (any MTLCommandBuffer)?
        var stageCommands: [(WritableKeyPath<MetalStageTimings, TimeInterval>, any MTLCommandBuffer)] = []
        if !measureStages {
            guard let command = queue.makeCommandBuffer() else { throw Failure.command }
            command.label = "Ozton GPS detection and SE(3) pose fit"
            sharedCommand = command
        }

        func commandBuffer(for stage: WritableKeyPath<MetalStageTimings, TimeInterval>, label: String) throws -> any MTLCommandBuffer {
            if let sharedCommand { return sharedCommand }
            guard let command = queue.makeCommandBuffer() else { throw Failure.command }
            command.label = label
            stageCommands.append((stage, command))
            return command
        }
        func finishStage(_ command: any MTLCommandBuffer) {
            if measureStages { command.commit() }
        }

        let blitCommand = try commandBuffer(for: \.blit, label: "Ozton GPS counters blit")
        guard let blit = blitCommand.makeBlitCommandEncoder() else { throw Failure.command }
        blit.fill(buffer: work.counters, range: 0..<work.counters.length, value: 0)
        blit.endEncoding()
        finishStage(blitCommand)

        var parameters = frame
        func encode(_ pipeline: any MTLComputePipelineState, _ grid: MTLSize,
                    stage: WritableKeyPath<MetalStageTimings, TimeInterval>, label: String,
                    _ body: (any MTLComputeCommandEncoder) -> Void) throws {
            let command = try commandBuffer(for: stage, label: label)
            guard let encoder = command.makeComputeCommandEncoder() else { throw Failure.command }
            encoder.setComputePipelineState(pipeline)
            body(encoder)
            let executionWidth = min(pipeline.threadExecutionWidth, grid.width)
            let threadgroupHeight = grid.height > 1 ? min(max(1, pipeline.maxTotalThreadsPerThreadgroup / executionWidth), min(8, grid.height)) : 1
            encoder.dispatchThreads(
                grid,
                threadsPerThreadgroup: MTLSize(width: executionWidth, height: threadgroupHeight, depth: 1)
            )
            encoder.endEncoding()
            finishStage(command)
        }
        func bindFrame(_ encoder: any MTLComputeCommandEncoder) {
            encoder.setBytes(&parameters, length: MemoryLayout<MetalFrame>.stride, index: 0)
        }

        try encode(luma, MTLSize(width: work.width, height: work.height, depth: 1),
                   stage: \.luma, label: "Ozton fieldLuma") {
            bindFrame($0)
            $0.setTexture(source, index: 0)
            $0.setTexture(work.luma, index: 1)
        }
        try encode(gpsCoarse, work.coarseGrid,
                   stage: \.gpsCoarse, label: "Ozton fieldGPSCoarse") {
            $0.setTexture(work.luma, index: 0)
            $0.setBuffer(work.activeTiles, offset: 0, index: 0)
            $0.setBuffer(work.counters, offset: 0, index: 1)
        }
        try encode(gpsDecode, MTLSize(width: FieldWorkspace.maxActiveGPSTiles, height: 1, depth: 1),
                   stage: \.gpsDecode, label: "Ozton fieldGPSDecode") {
            bindFrame($0)
            $0.setTexture(work.luma, index: 0)
            $0.setBuffer(strips, offset: 0, index: 1)
            $0.setBuffer(code, offset: 0, index: 2)
            $0.setBuffer(work.activeTiles, offset: 0, index: 3)
            $0.setBuffer(work.counters, offset: 0, index: 4)
            $0.setBuffer(work.gpsObservations, offset: 0, index: 5)
        }

        let tagBuffer: any MTLBuffer
        if detectRobotTags {
            let allocated = try work.tagCandidatesBuffer()
            try encode(tags, work.tagGrid, stage: \.tags, label: "Ozton fieldTags") {
                bindFrame($0)
                $0.setTexture(work.luma, index: 0)
                $0.setBuffer(tagMap, offset: 0, index: 1)
                $0.setBuffer(cells, offset: 0, index: 2)
                $0.setBuffer(allocated, offset: 0, index: 3)
            }
            tagBuffer = allocated
        } else {
            tagBuffer = work.emptyTags
        }

        let gpsSlotCount = Int(frame.counts.z) * FieldWorkspace.gpsSlotsPerStrip
        let selectWidth = detectRobotTags ? work.count : gpsSlotCount
        try encode(select, MTLSize(width: selectWidth, height: 1, depth: 1),
                   stage: \.select, label: "Ozton fieldSelect") {
            var counts = SIMD4<UInt32>(
                0,
                detectRobotTags ? UInt32(work.tagGrid.width * work.tagGrid.height) : 0,
                frame.counts.z,
                detectRobotTags ? 1 : 0
            )
            $0.setBuffer(work.gpsObservations, offset: 0, index: 0)
            $0.setBuffer(tagBuffer, offset: 0, index: 1)
            $0.setBuffer(work.counters, offset: 0, index: 2)
            $0.setBytes(&counts, length: MemoryLayout.size(ofValue: counts), index: 3)
            $0.setBuffer(work.selected, offset: 0, index: 4)
        }

        try encode(pose, MTLSize(width: FieldWorkspace.poseHypothesisCount(gpsSlots: gpsSlotCount), height: 1, depth: 1),
                   stage: \.pose, label: "Ozton fieldPoseCandidates") {
            bindFrame($0)
            $0.setBuffer(work.selected, offset: 0, index: 1)
            $0.setBuffer(work.hypotheses, offset: 0, index: 2)
        }
        try encode(choose, MTLSize(width: 1, height: 1, depth: 1),
                   stage: \.choose, label: "Ozton fieldPoseSelect") {
            bindFrame($0)
            $0.setBuffer(work.selected, offset: 0, index: 1)
            $0.setBuffer(work.hypotheses, offset: 0, index: 2)
            $0.setBuffer(work.result, offset: 0, index: 3)
        }
        if frame.intrinsics.x > 0 {
            try encode(gpsProjected, MTLSize(width: Int(frame.counts.z), height: 1, depth: 1),
                       stage: \.gpsProjected, label: "Ozton fieldGPSProjected") {
                bindFrame($0)
                $0.setTexture(work.luma, index: 0)
                $0.setBuffer(strips, offset: 0, index: 1)
                $0.setBuffer(code, offset: 0, index: 2)
                $0.setBuffer(work.result, offset: 0, index: 3)
                $0.setBuffer(work.verifiedStrips, offset: 0, index: 4)
                $0.setBuffer(work.gpsJunctions, offset: 0, index: 5)
                $0.setBuffer(work.gpsJunctionCounts, offset: 0, index: 6)
            }
            try encode(refineJunctions, MTLSize(width: 1, height: 1, depth: 1),
                       stage: \.refineJunctions, label: "Ozton fieldPoseRefineJunctions") {
                bindFrame($0)
                $0.setBuffer(work.selected, offset: 0, index: 1)
                $0.setBuffer(strips, offset: 0, index: 2)
                $0.setBuffer(work.gpsJunctions, offset: 0, index: 3)
                $0.setBuffer(work.gpsJunctionCounts, offset: 0, index: 4)
                $0.setBuffer(work.result, offset: 0, index: 5)
            }
        }

        if var robotFit {
            try encode(tripodRobot, MTLSize(width: 1, height: 1, depth: 1),
                       stage: \.tripodRobot, label: "Ozton tripodRobotPose") {
                bindFrame($0)
                $0.setBytes(&robotFit, length: MemoryLayout<MetalRobotFitInput>.stride, index: 1)
                $0.setBuffer(work.selected, offset: 0, index: 2)
                $0.setBuffer(work.robotResult, offset: 0, index: 3)
            }
        }

        if let sharedCommand {
            sharedCommand.commit()
            sharedCommand.waitUntilCompleted()
            let cmdDuration = cmdStart.duration(to: ContinuousClock.now)
            let commandTime = Double(cmdDuration.components.seconds)
                + Double(cmdDuration.components.attoseconds) / 1e18
            guard sharedCommand.status == .completed else { throw sharedCommand.error ?? Failure.command }
            return (sharedCommand.gpuEndTime - sharedCommand.gpuStartTime, commandTime)
        }

        var timings = MetalStageTimings()
        for (stage, command) in stageCommands {
            command.waitUntilCompleted()
            guard command.status == .completed else { throw command.error ?? Failure.command }
            timings[keyPath: stage] += max(0, command.gpuEndTime - command.gpuStartTime)
        }
        let cmdDuration = cmdStart.duration(to: ContinuousClock.now)
        let commandTime = Double(cmdDuration.components.seconds)
            + Double(cmdDuration.components.attoseconds) / 1e18
        stageTimings?.pointee = timings
        return (timings.totalGPU, commandTime)
    }
}
