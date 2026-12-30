import Foundation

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
