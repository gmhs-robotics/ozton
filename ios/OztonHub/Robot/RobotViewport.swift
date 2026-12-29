import SceneKit
import SwiftUI

struct RobotViewport: UIViewRepresentable {
    let mesh: RobotMesh
    let tags: [ChassisTagMount]
    let pose: [Double]?
    let accent: Color
    let camera: RobotCamera
    let points: [SIMD3<Float>]
    let follow: Bool
    let overlay: Bool
    let onPick: ((SIMD3<Float>) -> Void)?

    func makeCoordinator() -> Coordinator { Coordinator() }

    func makeUIView(context: Context) -> SCNView {
        let view = FittedSceneView()
        view.backgroundColor = .clear
        view.antialiasingMode = .multisampling4X
        context.coordinator.setup(view, input: self)
        return view
    }

    func updateUIView(_ view: SCNView, context: Context) {
        context.coordinator.update(self)
    }

    @MainActor
    final class Coordinator: NSObject {
        private let robot = SCNNode()
        private let eye = SCNNode()
        private var markers = SCNNode()
        private var pins = SCNNode()
        private var points: [SIMD3<Float>] = []
        private var overlay = false
        private var mounts: [ChassisTagMount] = []
        private var pick: ((SIMD3<Float>) -> Void)?
        private var selected: RobotCamera?
        private var center = SIMD3<Float>.zero
        private var radius: Float = 1
        private var field = false
        private var tracking = false
        private var yaw: Float = 0
        private var pitch: Float = 0
        private var zoom: Float = 1
        private var assembly = SCNNode()

        func setup(_ view: SCNView, input: RobotViewport) {
            let scene = SCNScene()
            let stage = scene.rootNode
            assembly = RobotScene.assembly(input.mesh)
            robot.addChildNode(assembly)
            stage.addChildNode(robot)
            let bounds = assembly.boundingSphere
            field = input.pose != nil
            let half = Float(GPSField.portable.innerWallM)
            radius = field ? half * sqrt(2) : max(bounds.radius, 0.05)
            if !field { center = SIMD3<Float>(bounds.center) }
            stage.addChildNode(RobotScene.floor(span: CGFloat(field ? 2 * half : 1.65 * radius),
                                                divisions: field ? 6 : 10, accent: UIColor(input.accent)))
            let camera = SCNCamera()
            camera.zNear = 0.001
            camera.zFar = 100
            camera.fieldOfView = 42
            eye.camera = camera
            stage.addChildNode(eye)
            for (type, intensity) in [(SCNLight.LightType.ambient, 550), (.directional, 900)] {
                let lamp = SCNNode()
                let light = SCNLight()
                light.type = type
                light.intensity = CGFloat(intensity)
                lamp.light = light
                lamp.eulerAngles = SCNVector3(-0.6, -0.5, 0)
                eye.addChildNode(lamp)
            }
            view.scene = scene
            view.pointOfView = eye
            view.addGestureRecognizer(UIPanGestureRecognizer(target: self, action: #selector(orbit)))
            view.addGestureRecognizer(UIPinchGestureRecognizer(target: self, action: #selector(scale)))
            view.addGestureRecognizer(UITapGestureRecognizer(target: self, action: #selector(place)))
        }

        func update(_ input: RobotViewport) {
            pick = input.onPick
            if selected != input.camera {
                selected = input.camera
                (yaw, pitch) = input.camera.preset.angles
                zoom = 1
                positionCamera()
            }
            if input.tags != mounts || input.overlay != overlay {
                overlay = input.overlay
                mounts = input.tags
                markers.removeFromParentNode()
                markers = RobotScene.markers(mounts, overlay: overlay, accent: UIColor(input.accent))
                robot.addChildNode(markers)
            }
            if points != input.points {
                points = input.points
                pins.removeFromParentNode()
                pins = RobotScene.measurement(points, radius: radius, accent: UIColor(input.accent))
                robot.addChildNode(pins)
            }
            if let p = input.pose, p.count == 3 {
                robot.simdPosition = SIMD3(Float(p[0]), 0, -Float(p[1]))
                robot.eulerAngles.y = Float(p[2])
                if input.follow || tracking {
                    tracking = input.follow
                    let bounds = assembly.boundingSphere
                    let half = Float(GPSField.portable.innerWallM)
                    radius = tracking ? max(bounds.radius, 0.05) : half * sqrt(2)
                    center = tracking ? robot.simdConvertPosition(SIMD3<Float>(bounds.center), to: nil) : .zero
                    positionCamera()
                }
            }
        }

        private func positionCamera() {
            let direction = SIMD3(sin(yaw) * cos(pitch), sin(pitch), cos(yaw) * cos(pitch))
            eye.simdPosition = center + direction * (radius * (field && !tracking ? 3.1 : 2.65) / zoom)
            eye.simdLook(at: center)
        }

        @objc private func orbit(_ gesture: UIPanGestureRecognizer) {
            let delta = gesture.translation(in: gesture.view)
            gesture.setTranslation(.zero, in: gesture.view)
            yaw -= Float(delta.x) * 0.01
            pitch = max(-1.55, min(1.569, pitch + Float(delta.y) * 0.01))
            positionCamera()
        }

        @objc private func scale(_ gesture: UIPinchGestureRecognizer) {
            zoom = max(0.5, min(5, zoom * Float(gesture.scale)))
            gesture.scale = 1
            positionCamera()
        }

        @objc private func place(_ gesture: UITapGestureRecognizer) {
            guard let pick, let view = gesture.view as? SCNView else { return }
            let hits = view.hitTest(gesture.location(in: view), options: [.rootNode: assembly, .backFaceCulling: false])
            guard let hit = hits.first else { return }
            pick(SIMD3<Float>(hit.worldCoordinates))
        }
    }
}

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

    let preset: Preset
    private let request = UUID()
}

private final class FittedSceneView: SCNView {
    override func layoutSubviews() {
        super.layoutSubviews()
        let direction: SCNCameraProjectionDirection = bounds.width < bounds.height ? .horizontal : .vertical
        if let camera = pointOfView?.camera, camera.projectionDirection != direction {
            camera.projectionDirection = direction
            camera.fieldOfView = 42
        }
    }
}
