import SceneKit

@MainActor
enum RobotScene {
    static func assembly(_ mesh: RobotMesh) -> SCNNode {
        let root = SCNNode()
        for part in mesh.parts {
            func source(_ semantic: SCNGeometrySource.Semantic, offset: Int) -> SCNGeometrySource {
                let color = semantic == .color
                return SCNGeometrySource(
                    data: part.vertices, semantic: semantic, vectorCount: part.vertices.count / 40,
                    usesFloatComponents: true, componentsPerVector: color ? 4 : 3,
                    bytesPerComponent: 4, dataOffset: offset, dataStride: 40
                )
            }
            let faces = SCNGeometryElement(data: part.indices, primitiveType: .triangles,
                                           primitiveCount: part.indices.count / 12, bytesPerIndex: 4)
            let geometry = SCNGeometry(sources: [
                source(.vertex, offset: 0), source(.normal, offset: 12), source(.color, offset: 24)
            ], elements: [faces])
            let material = SCNMaterial()
            material.isDoubleSided = true
            material.lightingModel = .lambert
            geometry.materials = [material]
            for transform in part.transforms {
                let node = SCNNode(geometry: geometry)
                node.simdTransform = transform
                root.addChildNode(node)
            }
        }
        return root
    }

    static func markers(_ tags: [ChassisTagMount], overlay: Bool, accent: UIColor) -> SCNNode {
        let root = SCNNode()
        for tag in tags {
            let side = tag.printWidthM
            let surface = SCNPlane(width: side, height: side)
            let material = SCNMaterial()
            material.lightingModel = .constant
            material.diffuse.contents = tag.markerImage()
            material.readsFromDepthBuffer = !overlay
            material.writesToDepthBuffer = !overlay
            surface.materials = [material]
            let tile = SCNNode(geometry: surface)
            tile.renderingOrder = overlay ? 1 : 0
            tile.eulerAngles.x = -.pi / 2
            let mount = SCNNode()
            mount.eulerAngles.y = Float(tag.topYawRad)
            // Lift only the drawing slightly to avoid coplanar depth flicker.
            mount.simdPosition = SIMD3(Float(tag.rightM), Float(tag.heightM) + 0.0005, -Float(tag.forwardM))
            mount.addChildNode(tile)
            if overlay {
                let pointer = SCNNode(geometry: SCNCone(topRadius: 0, bottomRadius: side * 0.10, height: side * 0.15))
                let ink = SCNMaterial()
                ink.lightingModel = .constant
                ink.diffuse.contents = accent
                ink.readsFromDepthBuffer = false
                ink.writesToDepthBuffer = false
                pointer.geometry?.materials = [ink]
                pointer.eulerAngles.x = -.pi / 2
                pointer.position.z = -Float(side * 0.60)
                pointer.renderingOrder = 1
                mount.addChildNode(pointer)
            }
            root.addChildNode(mount)
        }
        return root
    }

    static func measurement(_ points: [SIMD3<Float>], radius: Float, accent: UIColor) -> SCNNode {
        let root = SCNNode()
        let material = SCNMaterial()
        material.lightingModel = .constant
        material.diffuse.contents = accent
        material.readsFromDepthBuffer = false
        for point in points {
            let pin = SCNNode(geometry: SCNSphere(radius: CGFloat(radius * 0.025)))
            pin.geometry?.materials = [material]
            pin.simdPosition = point
            pin.renderingOrder = 2
            root.addChildNode(pin)
        }
        if points.count == 2 {
            let vector = points[1] - points[0]
            let length = simd_length(vector)
            if length > 0 {
                let line = SCNNode(geometry: SCNCylinder(radius: CGFloat(radius * 0.006), height: CGFloat(length)))
                line.geometry?.materials = [material]
                line.simdPosition = (points[0] + points[1]) / 2
                line.simdOrientation = simd_quatf(from: SIMD3(0, 1, 0), to: vector / length)
                line.renderingOrder = 1
                root.addChildNode(line)
            }
        }
        return root
    }

    static func floor(span: CGFloat, divisions: Int, accent: UIColor) -> SCNNode {
        let root = SCNNode()
        let size = CGSize(width: 1024, height: 1024)
        let image = UIGraphicsImageRenderer(size: size).image { renderer in
            let context = renderer.cgContext
            context.setStrokeColor(UIColor.systemGray.withAlphaComponent(0.4).cgColor)
            context.setLineWidth(2)
            for index in 0...divisions {
                let d = size.width * CGFloat(index) / CGFloat(divisions)
                context.move(to: CGPoint(x: 0, y: d))
                context.addLine(to: CGPoint(x: size.width, y: d))
                context.move(to: CGPoint(x: d, y: 0))
                context.addLine(to: CGPoint(x: d, y: size.height))
            }
            context.strokePath()
            context.setStrokeColor(accent.cgColor)
            context.setLineWidth(8)
            context.stroke(CGRect(origin: .zero, size: size))
            context.move(to: CGPoint(x: 475, y: 66))
            context.addLine(to: CGPoint(x: 512, y: 29))
            context.addLine(to: CGPoint(x: 549, y: 66))
            context.strokePath()
        }
        let plane = SCNPlane(width: span, height: span)
        let material = SCNMaterial()
        material.diffuse.contents = image
        material.lightingModel = .constant
        plane.materials = [material]
        root.geometry = plane
        root.eulerAngles.x = -.pi / 2
        return root
    }
}
