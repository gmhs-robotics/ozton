import Foundation
import SwiftUI
import simd

struct RobotCamera: Equatable {
    enum Preset: String, CaseIterable {
        case perspective = "Perspective", top = "Top", front = "Front", side = "Right"

        var angles: (Float, Float) {
            switch self {
            case .perspective: (0.65, 0.65)
            case .top: (0, 1.569)
            case .front: (.pi, 0)
            case .side: (.pi / 2, 0)
            }
        }
    }

    var yaw: Float = 0.65
    var pitch: Float = 0.65
    var zoom: Float = 1

    mutating func reset(_ preset: Preset) {
        (yaw, pitch) = preset.angles
        zoom = 1
    }
}

struct RobotViewport: View {
    @Environment(\.oztonPalette) private var palette
    @Binding var camera: RobotCamera
    let frame: RobotFrame
    let image: UIImage
    let tags: [ChassisTagMount]
    let points: [SIMD3<Float>]
    let pick: ((RobotViewRequest) -> Void)?

    var body: some View {
        GeometryReader { proxy in
            Image(uiImage: image)
                .resizable()
                .overlay {
                    RobotOverlay(frame: frame, tags: tags, points: points, accent: palette.accent)
                }
                .contentShape(Rectangle())
                .modifier(CameraGestures(camera: $camera))
                .onTapGesture { point in
                    guard let pick, proxy.size.width > 0, proxy.size.height > 0 else { return }
                    var request = frame.view
                    request.pick = [Float(2 * point.x / proxy.size.width - 1),
                                    Float(1 - 2 * point.y / proxy.size.height)]
                    pick(request)
                }
        }
        .aspectRatio(1, contentMode: .fit)
        .accessibilityLabel("3D robot, \(tags.count) mounted tags")
    }

}

struct CameraGestures: ViewModifier {
    @Binding var camera: RobotCamera
    @State private var orbitStart: RobotCamera?
    @State private var zoomStart: Float?

    func body(content: Content) -> some View {
        content.gesture(orbit).simultaneousGesture(magnify)
    }

    private var orbit: some Gesture {
        DragGesture(minimumDistance: 5)
            .onChanged { value in
                let start = orbitStart ?? camera
                orbitStart = start
                camera.yaw = start.yaw - Float(value.translation.width) * 0.01
                camera.pitch = max(-1.569, min(1.569, start.pitch + Float(value.translation.height) * 0.01))
            }
            .onEnded { _ in orbitStart = nil }
    }

    private var magnify: some Gesture {
        MagnifyGesture()
            .onChanged { value in
                let start = zoomStart ?? camera.zoom
                zoomStart = start
                camera.zoom = max(0.5, min(5, start * Float(value.magnification)))
            }
            .onEnded { _ in zoomStart = nil }
    }
}

/// Project local annotations against the exact Hub frame, even while the next camera view loads.
struct RobotOverlay: View {
    let frame: RobotFrame
    let tags: [ChassisTagMount]
    let points: [SIMD3<Float>]
    let accent: Color

    var body: some View {
        Canvas { context, size in
            let m = frame.projection
            func column(_ i: Int) -> SIMD4<Float> { SIMD4(m[i], m[i+1], m[i+2], m[i+3]) }
            let matrix = simd_float4x4(columns: (column(0), column(4), column(8), column(12)))
            func project(_ point: SIMD3<Float>) -> CGPoint? {
                let clip = matrix * SIMD4(point, 1)
                guard clip.w > 0, abs(clip.z) <= clip.w else { return nil }
                return CGPoint(x: size.width * CGFloat(1 + clip.x / clip.w) / 2,
                               y: size.height * CGFloat(1 - clip.y / clip.w) / 2)
            }
            for tag in tags {
                let yaw = Float(tag.topYawRad)
                let center = SIMD3(Float(tag.rightM), Float(tag.heightM), -Float(tag.forwardM))
                let right = SIMD3(cos(yaw), 0, -sin(yaw)) * Float(tag.printWidthM)
                let down = (tag.sideMount == true ? SIMD3(0, -1, 0) : SIMD3(sin(yaw), 0, cos(yaw))) * Float(tag.printWidthM)
                func polygon(_ vertices: [(Float, Float)], _ color: Color) {
                    let corners = vertices.compactMap { x, y in project(center + right * x + down * y) }
                    guard corners.count == vertices.count else { return }
                    var path = Path()
                    path.addLines(corners)
                    path.closeSubpath()
                    context.fill(path, with: .color(color))
                }
                func square(_ x: Float, _ y: Float, _ width: Float, _ color: Color) {
                    polygon([(x,y), (x+width,y), (x+width,y+width), (x,y+width)], color)
                }
                square(-0.5, -0.5, 1, .white)
                let step = 1 / Float(RobotTagFamily.totalWidth)
                let edge = Float(RobotTagFamily.widthAtBorder) * step
                square(-edge/2, -edge/2, edge, .black)
                for cell in tag.whiteCells {
                    square(Float(cell.x)*step - edge/2, Float(cell.y)*step - edge/2, step, .white)
                }
                polygon([(-0.12,-0.53), (0,-0.72), (0.12,-0.53)], accent)
            }
            let hits = points.compactMap(project)
            if hits.count == 2 {
                var line = Path()
                line.addLines(hits)
                context.stroke(line, with: .color(.black), lineWidth: 4)
                context.stroke(line, with: .color(accent), lineWidth: 2)
            }
            for hit in hits {
                context.fill(Path(ellipseIn: CGRect(x: hit.x - 5, y: hit.y - 5, width: 10, height: 10)),
                             with: .color(accent))
            }
        }
        .allowsHitTesting(false)
    }
}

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
