import MetalKit
import SwiftUI

struct MotionView: UIViewRepresentable {
    let renderer: MotionRenderer
    let camera: RobotCamera
    let follow: Bool

    func makeUIView(context: Context) -> MTKView {
        let view = MTKView(frame: .zero, device: renderer.device)
        view.clearColor = MTLClearColorMake(0.07, 0.08, 0.09, 1)
        view.depthStencilPixelFormat = .depth32Float
        view.preferredFramesPerSecond = 60
        view.delegate = renderer
        return view
    }

    func updateUIView(_ view: MTKView, context: Context) {
        view.delegate = renderer
        renderer.camera = camera
        renderer.follow = follow
    }

    static func dismantleUIView(_ view: MTKView, coordinator: ()) {
        view.isPaused = true
        view.delegate = nil
    }
}

@MainActor
final class MotionRenderer: NSObject, MTKViewDelegate {
    let device: MTLDevice
    private let queue: MTLCommandQueue
    private let pipeline: MTLRenderPipelineState
    private let opaque: MTLDepthStencilState
    private let transparent: MTLDepthStencilState
    private let mesh: MTLBuffer
    private let batches: [MotionBatch]
    private var previous: [MotionPose]
    private var current: MotionPacket
    private var received = CACurrentMediaTime()
    private var duration: Double = 0
    private let inFlight = DispatchSemaphore(value: 2)
    var camera = RobotCamera()
    var follow = false

    init(packet: MotionPacket, data: Data) throws {
        guard let device = MTLCreateSystemDefaultDevice(), let queue = device.makeCommandQueue(),
              let library = device.makeDefaultLibrary(),
              let mesh = data.withUnsafeBytes({ raw in
                  device.makeBuffer(bytes: raw.baseAddress!, length: raw.count, options: .storageModeShared)
              }) else { throw CompanionError.invalidResponse }
        self.device = device
        self.queue = queue
        self.mesh = mesh
        batches = packet.batches
        previous = packet.poses
        current = packet
        let descriptor = MTLRenderPipelineDescriptor()
        descriptor.vertexFunction = library.makeFunction(name: "motionVertex")
        descriptor.fragmentFunction = library.makeFunction(name: "motionFragment")
        descriptor.colorAttachments[0].pixelFormat = .bgra8Unorm
        descriptor.colorAttachments[0].isBlendingEnabled = true
        descriptor.colorAttachments[0].sourceRGBBlendFactor = .sourceAlpha
        descriptor.colorAttachments[0].destinationRGBBlendFactor = .oneMinusSourceAlpha
        descriptor.depthAttachmentPixelFormat = .depth32Float
        pipeline = try device.makeRenderPipelineState(descriptor: descriptor)
        let depth = MTLDepthStencilDescriptor()
        depth.depthCompareFunction = .less
        depth.isDepthWriteEnabled = true
        guard let solid = device.makeDepthStencilState(descriptor: depth) else { throw CompanionError.invalidResponse }
        opaque = solid
        depth.isDepthWriteEnabled = false
        guard let clear = device.makeDepthStencilState(descriptor: depth) else { throw CompanionError.invalidResponse }
        transparent = clear
        super.init()
    }

    func update(_ next: MotionPacket) throws {
        guard next.poses.count == current.poses.count, next.info.stream == current.info.stream,
              next.info.sequence > current.info.sequence else { throw CompanionError.invalidResponse }
        let now = CACurrentMediaTime()
        let delta = next.info.frame.seconds - current.info.frame.seconds
        // Blend for at most three display ticks. Snap on seeks, resets and stalls.
        duration = (0...0.1).contains(delta) && now - received < 0.1 ? min(now - received, 3.0 / 60) : 0
        previous = current.poses
        current = next
        received = now
    }

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) {}

    func draw(in view: MTKView) {
        guard inFlight.wait(timeout: .now()) == .success else { return }
        var submitted = false
        defer { if !submitted { inFlight.signal() } }
        let fraction = duration > 0 ? Float(min(1, (CACurrentMediaTime() - received) / duration)) : 1
        let poses = zip(previous, current.poses).map { $1.matrix(from: $0, fraction: fraction) }
        var projection = matrix(chassis: poses[1])
        guard let buffer = poses.withUnsafeBytes({ raw in
            device.makeBuffer(bytes: raw.baseAddress!, length: raw.count, options: .storageModeShared)
        }), let command = queue.makeCommandBuffer(), let pass = view.currentRenderPassDescriptor,
              let drawable = view.currentDrawable, let encoder = command.makeRenderCommandEncoder(descriptor: pass) else { return }
        encoder.setRenderPipelineState(pipeline)
        encoder.setVertexBuffer(buffer, offset: 0, index: 2)
        encoder.setVertexBytes(&projection, length: MemoryLayout<simd_float4x4>.stride, index: 3)
        for batch in batches {
            encoder.setDepthStencilState(batch.translucent ? transparent : opaque)
            encoder.setVertexBuffer(mesh, offset: batch.vertices, index: 0)
            encoder.setVertexBuffer(mesh, offset: batch.instances, index: 1)
            encoder.drawIndexedPrimitives(type: .triangle, indexCount: batch.indexCount, indexType: .uint32,
                                          indexBuffer: mesh, indexBufferOffset: batch.indices, instanceCount: batch.instanceCount)
        }
        encoder.endEncoding()
        command.present(drawable)
        command.addCompletedHandler { [inFlight] _ in inFlight.signal() }
        command.commit()
        submitted = true
    }

    private func matrix(chassis: simd_float4x4) -> simd_float4x4 {
        let info = current.info
        let close = follow && info.frame.pose != nil
        let target = close ? chassis * SIMD4(info.center, 1) : SIMD4<Float>(0, 0, 0, 1)
        let radius = close ? max(0.05, info.radius) : info.fieldRadius
        let halfFOV = Float.pi / 8
        let distance = radius / sin(halfFOV) / camera.zoom
        let near = min(0.08, 0.01 * distance)
        let far = max(35, distance + 2 * info.fieldRadius)
        let rotation = simd_quatf(angle: camera.yaw, axis: [0, 1, 0]) * simd_quatf(angle: -camera.pitch, axis: [1, 0, 0])
        var eye = simd_float4x4(rotation)
        eye.columns.3 = target + distance * eye.columns.2
        let scale = 1 / tan(halfFOV)
        let z = far / (near - far)
        let projection = simd_float4x4(SIMD4(scale, 0, 0, 0), SIMD4(0, scale, 0, 0),
                                       SIMD4(0, 0, z, -1), SIMD4(0, 0, near * z, 0))
        return projection * eye.inverse
    }
}
