import Foundation
import CoreVideo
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

struct MetalObservation {
    var image: (SIMD2<Float>, SIMD2<Float>, SIMD2<Float>, SIMD2<Float>)
    var world: (SIMD4<Float>, SIMD4<Float>, SIMD4<Float>, SIMD4<Float>)
    var identity: SIMD4<UInt32>
}

struct MetalPose {
    var center, forward, up: SIMD4<Float>
    var details: SIMD4<UInt32>
}

struct FieldWorkspace {
    let width, height, count: Int
    let gpsGrid, tagGrid: MTLSize
    let luma: any MTLTexture
    let gps, tags, selected, hypotheses, result: any MTLBuffer

    init(device: any MTLDevice, width: Int, height: Int, count: Int) throws {
        self.width = width
        self.height = height
        self.count = count
        gpsGrid = MTLSize(width: (width + 11) / 12, height: (height + 5) / 6, depth: 1)
        tagGrid = MTLSize(width: (width + 11) / 12, height: (height + 7) / 8, depth: 1)
        let descriptor = MTLTextureDescriptor.texture2DDescriptor(
            pixelFormat: .r16Float, width: width, height: height, mipmapped: false
        )
        descriptor.storageMode = .private
        descriptor.usage = [.shaderRead, .shaderWrite]
        guard let luma = device.makeTexture(descriptor: descriptor),
              let gps = device.makeBuffer(length: gpsGrid.width * gpsGrid.height * MemoryLayout<MetalObservation>.stride,
                                         options: .storageModePrivate),
              let tags = device.makeBuffer(length: tagGrid.width * tagGrid.height * MemoryLayout<MetalObservation>.stride,
                                          options: .storageModePrivate),
              let selected = device.makeBuffer(length: count * MemoryLayout<MetalObservation>.stride,
                                              options: .storageModeShared),
              let hypotheses = device.makeBuffer(length: count * MemoryLayout<MetalPose>.stride,
                                                options: .storageModePrivate),
              let result = device.makeBuffer(length: MemoryLayout<MetalPose>.stride, options: .storageModeShared)
        else { throw MetalFieldEngine.Failure.resource }
        self.luma = luma
        self.gps = gps
        self.tags = tags
        self.selected = selected
        self.hypotheses = hypotheses
        self.result = result
    }
}

final class MetalFieldEngine {
    enum Failure: Error { case resource, function(String), command, pixelBuffer }

    let device: any MTLDevice
    private let queue: any MTLCommandQueue
    private let cache: CVMetalTextureCache
    private let luma, gps, tags, select, pose, choose: any MTLComputePipelineState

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
        gps = try pipeline("fieldGPS")
        tags = try pipeline("fieldTags")
        select = try pipeline("fieldSelect")
        pose = try pipeline("fieldPoseCandidates")
        choose = try pipeline("fieldPoseSelect")
    }

    func buffer<T>(_ values: [T]) throws -> any MTLBuffer {
        guard let buffer = values.withUnsafeBytes({ bytes -> (any MTLBuffer)? in
            guard let address = bytes.baseAddress else { return nil }
            return device.makeBuffer(bytes: address, length: bytes.count, options: .storageModeShared)
        }) else { throw Failure.resource }
        return buffer
    }

    func texture(from buffer: CVPixelBuffer) throws -> (any MTLTexture, CVMetalTexture) {
        guard CVPixelBufferGetPixelFormatType(buffer) == kCVPixelFormatType_32BGRA else { throw Failure.pixelBuffer }
        var image: CVMetalTexture?
        let code = CVMetalTextureCacheCreateTextureFromImage(
            nil, cache, buffer, nil, .bgra8Unorm, CVPixelBufferGetWidth(buffer), CVPixelBufferGetHeight(buffer), 0, &image
        )
        guard code == kCVReturnSuccess, let image, let texture = CVMetalTextureGetTexture(image) else {
            throw Failure.pixelBuffer
        }
        return (texture, image)
    }

    func run(source: any MTLTexture, work: FieldWorkspace, frame: MetalFrame,
             strips: any MTLBuffer, tags tagMap: any MTLBuffer, cells: any MTLBuffer,
             code: any MTLBuffer) throws -> TimeInterval {
        guard let command = queue.makeCommandBuffer() else { throw Failure.command }
        command.label = "Field landmark detection and SE(3) fit"
        var parameters = frame
        func encode(_ pipeline: any MTLComputePipelineState, _ grid: MTLSize,
                    _ body: (any MTLComputeCommandEncoder) -> Void) throws {
            guard let encoder = command.makeComputeCommandEncoder() else { throw Failure.command }
            encoder.label = pipeline.label
            encoder.setComputePipelineState(pipeline)
            body(encoder)
            let executionWidth = min(pipeline.threadExecutionWidth, grid.width)
            encoder.dispatchThreads(grid, threadsPerThreadgroup: MTLSize(width: executionWidth, height: 1, depth: 1))
            encoder.endEncoding()
        }
        func bindFrame(_ encoder: any MTLComputeCommandEncoder) {
            encoder.setBytes(&parameters, length: MemoryLayout<MetalFrame>.stride, index: 0)
        }
        try encode(luma, MTLSize(width: work.width, height: work.height, depth: 1)) {
            bindFrame($0)
            $0.setTexture(source, index: 0)
            $0.setTexture(work.luma, index: 1)
        }
        try encode(gps, work.gpsGrid) {
            bindFrame($0)
            $0.setTexture(work.luma, index: 0)
            $0.setBuffer(strips, offset: 0, index: 1)
            $0.setBuffer(code, offset: 0, index: 2)
            $0.setBuffer(work.gps, offset: 0, index: 3)
        }
        try encode(tags, work.tagGrid) {
            bindFrame($0)
            $0.setTexture(work.luma, index: 0)
            $0.setBuffer(tagMap, offset: 0, index: 1)
            $0.setBuffer(cells, offset: 0, index: 2)
            $0.setBuffer(work.tags, offset: 0, index: 3)
        }
        let landmarkGrid = MTLSize(width: work.count, height: 1, depth: 1)
        try encode(select, landmarkGrid) {
            var counts = SIMD4(UInt32(work.gpsGrid.width * work.gpsGrid.height),
                               UInt32(work.tagGrid.width * work.tagGrid.height), frame.counts.z, 0)
            $0.setBuffer(work.gps, offset: 0, index: 0)
            $0.setBuffer(work.tags, offset: 0, index: 1)
            $0.setBytes(&counts, length: MemoryLayout.size(ofValue: counts), index: 2)
            $0.setBuffer(work.selected, offset: 0, index: 3)
        }
        let fixedGrid = MTLSize(width: Int(frame.counts.y + frame.counts.z), height: 1, depth: 1)
        try encode(pose, fixedGrid) {
            bindFrame($0)
            $0.setBuffer(work.selected, offset: 0, index: 1)
            $0.setBuffer(work.hypotheses, offset: 0, index: 2)
        }
        try encode(choose, MTLSize(width: 1, height: 1, depth: 1)) {
            bindFrame($0)
            $0.setBuffer(work.selected, offset: 0, index: 1)
            $0.setBuffer(work.hypotheses, offset: 0, index: 2)
            $0.setBuffer(work.result, offset: 0, index: 3)
        }
        command.commit()
        command.waitUntilCompleted()
        guard command.status == .completed else { throw command.error ?? Failure.command }
        return command.gpuEndTime - command.gpuStartTime
    }
}
