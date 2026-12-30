import SwiftUI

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
