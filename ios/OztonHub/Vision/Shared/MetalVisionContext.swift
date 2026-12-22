import CoreVideo
import Foundation
import Metal

/// Mirrors `FrameParameters` in `Shared/FieldVision.h`.
struct MetalFrame {
    var intrinsics: SIMD4<Float>
    var counts: SIMD4<UInt32>
}

/// Mirrors `LandmarkObservation` in `Shared/FieldVision.h`.
struct MetalObservation {
    var image: (SIMD2<Float>, SIMD2<Float>, SIMD2<Float>, SIMD2<Float>)
    var world: (SIMD4<Float>, SIMD4<Float>, SIMD4<Float>, SIMD4<Float>)
    var identity: SIMD4<UInt32>
}

/// Shared Metal context and upright luminance preparation for independent vision pipelines.
/// Stores converted luma as `.r8Unorm` (half the bandwidth of `.r16Float`) and passes upright
/// full-range `420f` plane-0 textures straight through without any GPU copy.
final class MetalVisionContext {
    enum Failure: Error { case resource, function(String), command, pixelBuffer }

    let device: any MTLDevice
    let queue: any MTLCommandQueue
    let library: any MTLLibrary
    private let cache: CVMetalTextureCache
    private let lumaPipeline: any MTLComputePipelineState
    private var lumaTexture: (any MTLTexture)?

    init(device: any MTLDevice) throws {
        self.device = device
        var cache: CVMetalTextureCache?
        guard CVMetalTextureCacheCreate(nil, nil, device, nil, &cache) == kCVReturnSuccess,
              let cache, let queue = device.makeCommandQueue() else { throw Failure.resource }
        self.cache = cache
        self.queue = queue
        library = try device.makeDefaultLibrary(bundle: .main)
        guard let function = library.makeFunction(name: "fieldLuma") else {
            throw Failure.function("fieldLuma")
        }
        lumaPipeline = try device.makeComputePipelineState(function: function)
    }

    func pipeline(_ name: String) throws -> any MTLComputePipelineState {
        guard let function = library.makeFunction(name: name) else { throw Failure.function(name) }
        return try device.makeComputePipelineState(function: function)
    }

    func buffer<T>(_ values: [T]) throws -> any MTLBuffer {
        guard let buffer = values.withUnsafeBytes({ bytes -> (any MTLBuffer)? in
            guard let address = bytes.baseAddress else { return nil }
            return device.makeBuffer(bytes: address, length: bytes.count, options: .storageModeShared)
        }) else { throw Failure.resource }
        return buffer
    }

    func sourceTexture(from buffer: CVPixelBuffer) throws -> (texture: any MTLTexture, retained: CVMetalTexture, lumaFormat: UInt32) {
        let pixelFormat: MTLPixelFormat
        let width: Int
        let height: Int
        let lumaFormat: UInt32
        switch CVPixelBufferGetPixelFormatType(buffer) {
        case kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange:
            guard CVPixelBufferGetPlaneCount(buffer) == 2 else { throw Failure.pixelBuffer }
            pixelFormat = .r8Unorm
            width = CVPixelBufferGetWidthOfPlane(buffer, 0)
            height = CVPixelBufferGetHeightOfPlane(buffer, 0)
            lumaFormat = 1
        case kCVPixelFormatType_420YpCbCr8BiPlanarFullRange:
            guard CVPixelBufferGetPlaneCount(buffer) == 2 else { throw Failure.pixelBuffer }
            pixelFormat = .r8Unorm
            width = CVPixelBufferGetWidthOfPlane(buffer, 0)
            height = CVPixelBufferGetHeightOfPlane(buffer, 0)
            lumaFormat = 2
        case kCVPixelFormatType_32BGRA:
            pixelFormat = .bgra8Unorm
            width = CVPixelBufferGetWidth(buffer)
            height = CVPixelBufferGetHeight(buffer)
            lumaFormat = 0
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
        return (texture, image, lumaFormat)
    }

    /// Returns an upright `.r8Unorm` texture suitable for `access::sample`.
    /// When the camera buffer is already upright full-range `420f`, returns `source` directly
    /// with `needsConversion == false` so callers skip the `fieldLuma` dispatch entirely.
    func prepareLuma(
        source: any MTLTexture,
        quarterTurns: UInt32,
        lumaFormat: UInt32,
        commandBuffer: (any MTLCommandBuffer)? = nil
    ) throws -> (luma: any MTLTexture, converted: Bool) {
        if quarterTurns == 0 && lumaFormat == 2 {
            return (source, false)
        }
        let swapsAxes = quarterTurns == 1 || quarterTurns == 3
        let width = swapsAxes ? source.height : source.width
        let height = swapsAxes ? source.width : source.height
        let target: any MTLTexture
        if let existing = lumaTexture, existing.width == width, existing.height == height {
            target = existing
        } else {
            let descriptor = MTLTextureDescriptor.texture2DDescriptor(
                pixelFormat: .r8Unorm, width: width, height: height, mipmapped: false
            )
            descriptor.storageMode = .private
            descriptor.usage = [.shaderRead, .shaderWrite]
            guard let created = device.makeTexture(descriptor: descriptor) else { throw Failure.resource }
            lumaTexture = created
            target = created
        }
        if let commandBuffer {
            var params = MetalFrame(intrinsics: .zero, counts: SIMD4(quarterTurns, lumaFormat, 0, 0))
            guard let encoder = commandBuffer.makeComputeCommandEncoder() else { throw Failure.command }
            encodeLuma(encoder: encoder, source: source, target: target, frame: &params)
            encoder.endEncoding()
        }
        return (target, true)
    }

    func encodeLuma(
        encoder: any MTLComputeCommandEncoder,
        source: any MTLTexture,
        target: any MTLTexture,
        frame: inout MetalFrame
    ) {
        encoder.setComputePipelineState(lumaPipeline)
        encoder.setBytes(&frame, length: MemoryLayout<MetalFrame>.stride, index: 0)
        encoder.setTexture(source, index: 0)
        encoder.setTexture(target, index: 1)
        let grid = MTLSize(width: target.width, height: target.height, depth: 1)
        let executionWidth = min(lumaPipeline.threadExecutionWidth, grid.width)
        let threadgroupHeight = grid.height > 1
            ? min(max(1, lumaPipeline.maxTotalThreadsPerThreadgroup / executionWidth), min(8, grid.height))
            : 1
        encoder.dispatchThreads(
            grid,
            threadsPerThreadgroup: MTLSize(width: executionWidth, height: threadgroupHeight, depth: 1)
        )
    }

    static func encodeCompute(
        _ command: any MTLCommandBuffer,
        pipeline: any MTLComputePipelineState,
        grid: MTLSize,
        label: String? = nil,
        _ body: (any MTLComputeCommandEncoder) -> Void
    ) throws {
        guard let encoder = command.makeComputeCommandEncoder() else { throw Failure.command }
        if let label { encoder.label = label }
        encoder.setComputePipelineState(pipeline)
        body(encoder)
        let executionWidth = min(pipeline.threadExecutionWidth, max(1, grid.width))
        let threadgroupHeight = grid.height > 1
            ? min(max(1, pipeline.maxTotalThreadsPerThreadgroup / executionWidth), min(8, grid.height))
            : 1
        encoder.dispatchThreads(
            grid,
            threadsPerThreadgroup: MTLSize(width: executionWidth, height: threadgroupHeight, depth: 1)
        )
        encoder.endEncoding()
    }
}
