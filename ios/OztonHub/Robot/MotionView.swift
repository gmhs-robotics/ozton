import Foundation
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
        renderer.invalidate()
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

/// One immutable display mesh per foreground connection. Playback state,
/// camera and GPU submissions belong to a single viewer.
@MainActor
struct MotionMesh {
    let key: String?
    let poseCount: Int
    let buffer: MTLBuffer
    let batches: [MotionBatch]

    init(packet: MotionPacket, data: Data) throws {
        guard let device = MTLCreateSystemDefaultDevice(), !packet.batches.isEmpty,
              let buffer = data.withUnsafeBytes({ raw in
                  device.makeBuffer(bytes: raw.baseAddress!, length: raw.count, options: .storageModeShared)
              }) else { throw CompanionError.invalidResponse }
        self.buffer = buffer
        key = packet.info.mesh
        poseCount = packet.poses.count
        batches = packet.batches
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
    private static let bufferCount = 2
    private let inFlight = DispatchSemaphore(value: MotionRenderer.bufferCount)
    var camera = RobotCamera() { didSet { if camera != oldValue { settled = false } } }
    var follow = false { didSet { if follow != oldValue { settled = false } } }

    private let poseBuffers: [MTLBuffer]
    private var slot = 0
    private var settled = false

    init(packet: MotionPacket, mesh: MotionMesh) throws {
        let device = mesh.buffer.device
        guard let queue = device.makeCommandQueue(), let library = device.makeDefaultLibrary() else {
            throw CompanionError.invalidResponse
        }
        self.device = device
        self.queue = queue
        self.mesh = mesh.buffer
        batches = mesh.batches
        poseBuffers = try (0..<Self.bufferCount).map { _ in
            guard let buffer = device.makeBuffer(length: mesh.poseCount * MemoryLayout<simd_float4x4>.stride,
                                                 options: .storageModeShared) else { throw CompanionError.invalidResponse }
            return buffer
        }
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

    func invalidate() { settled = false }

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
        settled = false
    }

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) { settled = false }

    func draw(in view: MTKView) {
        guard !settled, inFlight.wait(timeout: .now()) == .success else { return }
        var submitted = false
        defer { if !submitted { inFlight.signal() } }
        let fraction = duration > 0 ? Float(min(1, (CACurrentMediaTime() - received) / duration)) : 1
        let buffer = poseBuffers[slot]
        let poses = buffer.contents().bindMemory(to: simd_float4x4.self, capacity: current.poses.count)
        for i in current.poses.indices {
            poses[i] = current.poses[i].matrix(from: previous[i], fraction: fraction)
        }
        var projection = matrix(chassis: poses[1])
        guard let command = queue.makeCommandBuffer(), let pass = view.currentRenderPassDescriptor,
              let drawable = view.currentDrawable, let encoder = command.makeRenderCommandEncoder(descriptor: pass) else { return }
        encoder.setRenderPipelineState(pipeline)
        encoder.setVertexBuffer(buffer, offset: 0, index: 2)
        encoder.setVertexBytes(&projection, length: MemoryLayout<simd_float4x4>.stride, index: 3)
        var translucent: Bool?
        for batch in batches {
            if translucent != batch.translucent {
                encoder.setDepthStencilState(batch.translucent ? transparent : opaque)
                translucent = batch.translucent
            }
            encoder.setVertexBuffer(mesh, offset: batch.vertices, index: 0)
            encoder.setVertexBuffer(mesh, offset: batch.instances, index: 1)
            encoder.drawIndexedPrimitives(type: .triangle, indexCount: batch.indexCount, indexType: .uint32,
                                          indexBuffer: mesh, indexBufferOffset: batch.indices, instanceCount: batch.instanceCount)
        }
        encoder.endEncoding()
        command.present(drawable)
        command.addCompletedHandler { [inFlight] _ in inFlight.signal() }
        command.commit()
        slot = (slot + 1) % poseBuffers.count
        settled = fraction >= 1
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

@MainActor
enum MotionFeed {
    static func watch(store: CompanionStore, request: RobotViewRequest,
                      install: (MotionRenderer) -> Void, sample: (FieldSnapshot) -> Void) async throws {
        var view = request
        view.motion = true
        view.compact = true
        var cached = store.motionMesh
        view.reuse = cached?.key
        let packets = try await store.liveFrames(view)
        view.reuse = nil
        var renderer: MotionRenderer?
        var installedKey: String?
        // A separate sender keeps receipt independent of network round trips.
        let (acks, output) = AsyncStream.makeStream(of: ViewFeedback.self, bufferingPolicy: .bufferingNewest(1))
        let sender = Task {
            for await ack in acks {
                try? await store.sendFeedback(ack)
            }
        }
        defer {
            output.finish()
            sender.cancel()
        }
        let clock = ContinuousClock()
        var nextReadout = clock.now
        var nextAck = clock.now
        for try await raw in packets {
            try Task.checkCancellation()
            let packet = try await MotionPacket.decode(raw)
            try Task.checkCancellation()
            guard store.motion, store.isConnected, store.robotRevision == view.revision else { return }
            let info = packet.info
            let installing = info.geometry || renderer == nil
            if installing {
                let mesh: MotionMesh
                if info.geometry {
                    mesh = try MotionMesh(packet: packet, data: raw.image)
                } else if let cached, cached.key != nil, cached.key == info.mesh,
                          cached.poseCount == packet.poses.count {
                    mesh = cached
                } else {
                    throw CompanionError.invalidResponse
                }
                cached = nil
                let scene = try MotionRenderer(packet: packet, mesh: mesh)
                store.motionMesh = mesh.key == nil ? nil : mesh
                installedKey = mesh.key
                renderer = scene
                install(scene)
            } else if let renderer {
                guard info.ozlog == nil || info.mesh == installedKey else { throw CompanionError.invalidResponse }
                try renderer.update(packet)
            } else {
                throw CompanionError.invalidResponse
            }
            if installing || clock.now >= nextAck {
                output.yield(ViewFeedback(stream: info.stream, sequence: info.sequence, view: view))
                nextAck = clock.now.advanced(by: .milliseconds(40))
            }
            // Keep SwiftUI list layout independent of the Metal display clock.
            if installing || clock.now >= nextReadout {
                sample(info.frame)
                nextReadout = clock.now.advanced(by: .milliseconds(100))
            }
        }
    }
}
