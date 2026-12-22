import CoreGraphics
import simd

/// Projects registered landmarks for the scanner overlay only.
struct FieldOverlayProjection {
    struct Segment: Equatable {
        let start: CGPoint
        let end: CGPoint

        var center: CGPoint { CGPoint(x: (start.x + end.x) / 2, y: (start.y + end.y) / 2) }
    }

    struct Strip: Equatable {
        let id: UInt32
        let top: Segment?
        let sidesAndBottom: [Segment]
    }

    private let eye: SIMD3<Double>
    private let cameraFromWorld: simd_double3x3
    private let intrinsics: CameraIntrinsics
    private let imageRect: CGRect
    private let stripIDs: [Int]

    init?(pose: GpsPoseEstimate, map: FieldLandmarkMap, imageRect: CGRect) {
        guard pose.fieldMap == FieldMapIdentity(id: map.id, revision: map.revision),
              let intrinsics = pose.intrinsics, intrinsics.isValid
        else { return nil }

        let eye = SIMD3(pose.xM, pose.yM, pose.zM)
        let forward = simd_normalize(pose.forwardVector)
        let up = simd_normalize(pose.upVector)
        let right = simd_normalize(simd_cross(forward, up))
        guard [eye, forward, up, right].allSatisfy({ $0.x.isFinite && $0.y.isFinite && $0.z.isFinite })
        else { return nil }

        self.eye = eye
        cameraFromWorld = simd_transpose(simd_double3x3(right, -up, forward))
        self.intrinsics = intrinsics
        self.imageRect = imageRect
        stripIDs = pose.stripIDs
    }

    func identifiedStrips(in gps: FieldLandmarkMap.GPS) -> [Strip] {
        func point(_ coordinates: [Float]) -> SIMD3<Double> {
            SIMD3(Double(coordinates[0]), Double(coordinates[1]), Double(coordinates[2]))
        }

        return gps.strips.compactMap { strip in
            guard stripIDs.contains(Int(strip.id)) else { return nil }
            let a = point(strip.startTopCornerM)
            guard simd_dot(eye - a, point(strip.inwardNormal)) > 0 else { return nil }
            let b = a + point(strip.columnTangent) * Double(2 * gps.innerWallM)
            let down = SIMD3(0, 0, -2 * Double(gps.rowHeightM))
            let top = segment(from: a, to: b)
            let sidesAndBottom = [
                segment(from: b, to: b + down),
                segment(from: b + down, to: a + down),
                segment(from: a + down, to: a),
            ].compactMap { $0 }
            guard top != nil || !sidesAndBottom.isEmpty else { return nil }
            return Strip(id: strip.id, top: top, sidesAndBottom: sidesAndBottom)
        }
    }

    func segment(from a: SIMD3<Double>, to b: SIMD3<Double>) -> Segment? {
        var pa = cameraFromWorld * (a - eye)
        var pb = cameraFromWorld * (b - eye)
        let near = 0.08
        guard pa.z >= near || pb.z >= near else { return nil }
        if pa.z < near {
            pa += ((near - pa.z) / (pb.z - pa.z)) * (pb - pa)
        } else if pb.z < near {
            pb += ((near - pb.z) / (pa.z - pb.z)) * (pa - pb)
        }
        guard let qa = intrinsics.project(cameraPoint: pa),
              let qb = intrinsics.project(cameraPoint: pb)
        else { return nil }

        func screen(_ p: CGPoint) -> CGPoint {
            CGPoint(
                x: imageRect.minX + ((p.x + 0.5) / Double(intrinsics.width)) * imageRect.width,
                y: imageRect.minY + ((p.y + 0.5) / Double(intrinsics.height)) * imageRect.height
            )
        }
        return clippedToImage(from: screen(qa), to: screen(qb))
    }

    private func clippedToImage(from a: CGPoint, to b: CGPoint) -> Segment? {
        let dx = b.x - a.x
        let dy = b.y - a.y
        var start: CGFloat = 0
        var end: CGFloat = 1
        for (position, delta, low, high) in [
            (a.x, dx, imageRect.minX, imageRect.maxX),
            (a.y, dy, imageRect.minY, imageRect.maxY),
        ] {
            if delta == 0 {
                guard (low...high).contains(position) else { return nil }
                continue
            }
            let t0 = (low - position) / delta
            let t1 = (high - position) / delta
            start = max(start, min(t0, t1))
            end = min(end, max(t0, t1))
            guard start < end else { return nil }
        }
        return Segment(
            start: CGPoint(x: a.x + start * dx, y: a.y + start * dy),
            end: CGPoint(x: a.x + end * dx, y: a.y + end * dy)
        )
    }
}
