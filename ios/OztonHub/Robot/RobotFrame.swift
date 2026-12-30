import Foundation

struct RobotViewRequest: Hashable, Encodable, Sendable {
    let revision: UInt64
    var yaw: Float
    var pitch: Float
    var zoom: Float
    var pose: [Double]?
    var follow: Bool
    var pick: [Float]?
    var job: String?
    var worker: Int?
    var session: UInt64?
    var motion: Bool = false
    var compact: Bool?
    var reuse: String?
}

enum RobotReply: Sendable {
    case frame(RobotFrame)
    case point(SIMD3<Float>?)
}

struct RobotFrame: Sendable {
    let view: RobotViewRequest
    let jpeg: Data
    let projection: [Float]
}

/// Retain compressed inspection frames only. Live poses and pick responses never enter the cache.
@MainActor
final class RobotFrameCache {
    private let capacity = 6 * 1024 * 1024
    private var recent: [RobotFrame] = []
    private var bytes = 0

    func lookup(_ view: RobotViewRequest) -> RobotFrame? {
        guard view.session == nil, view.job == nil, view.pose == nil, view.pick == nil,
              let index = recent.firstIndex(where: { $0.view == view }) else { return nil }
        let frame = recent.remove(at: index)
        recent.append(frame)
        return frame
    }

    func insert(_ frame: RobotFrame) {
        guard frame.view.session == nil, frame.view.job == nil, frame.view.pose == nil, frame.jpeg.count <= capacity, lookup(frame.view) == nil else { return }
        while recent.count >= 48 || bytes + frame.jpeg.count > capacity {
            bytes -= recent.removeFirst().jpeg.count
        }
        recent.append(frame)
        bytes += frame.jpeg.count
    }

    func clear() {
        recent.removeAll()
        bytes = 0
    }
}
