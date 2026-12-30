import Foundation

@MainActor
enum MotionFeed {
    static func watch(store: CompanionStore, request: RobotViewRequest,
                      install: (MotionRenderer) -> Void, sample: (FieldSnapshot) -> Void) async throws {
        var view = request
        view.motion = true
        let packets = try await store.liveFrames(view)
        var renderer: MotionRenderer?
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
            let info = packet.info
            if info.geometry {
                let scene = try MotionRenderer(packet: packet, data: raw.image)
                renderer = scene
                install(scene)
            } else if let renderer {
                try renderer.update(packet)
            } else {
                throw CompanionError.invalidResponse
            }
            if info.geometry || clock.now >= nextAck {
                output.yield(ViewFeedback(stream: info.stream, sequence: info.sequence, view: view))
                nextAck = clock.now.advanced(by: .milliseconds(40))
            }
            // Keep SwiftUI list layout independent of the Metal display clock.
            if info.geometry || clock.now >= nextReadout {
                sample(info.frame)
                nextReadout = clock.now.advanced(by: .milliseconds(100))
            }
        }
    }
}
