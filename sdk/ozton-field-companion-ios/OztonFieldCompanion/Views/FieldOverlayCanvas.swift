import simd
import SwiftUI

/// Renders same-frame VEX GPS strip outlines, optional robot tag outlines, and the
/// calibrated 3D VEX field boundary & orientation directly over the live camera preview.
struct FieldOverlayCanvas: View {
    let frame: LiveCameraFrame?
    let fieldMap: FieldLandmarkMap?
    let showFieldBoundary: Bool
    let isPoseFresh: Bool
    let accentColor: Color

    var body: some View {
        Canvas { context, size in
            guard let frame else { return }
            let imageRect = fittedRect(
                container: size,
                frameWidth: CGFloat(frame.metrics.frameWidth),
                frameHeight: CGFloat(frame.metrics.frameHeight)
            )
            guard imageRect.width > 1, imageRect.height > 1 else { return }

            // 1. Projected 3D VEX field perimeter & +Y orientation when pose is valid & fresh.
            if showFieldBoundary, isPoseFresh, let pose = frame.analysis.pose, let map = fieldMap {
                drawFieldBoundary(context: &context, imageRect: imageRect, pose: pose, map: map)
            }

            // 2. Same-frame detected GPS strip outlines (and optional separate robot tags).
            for outline in frame.analysis.outlines {
                let points = outline.corners.map {
                    CGPoint(
                        x: imageRect.minX + $0.x * imageRect.width,
                        y: imageRect.minY + $0.y * imageRect.height
                    )
                }
                guard let first = points.first else { continue }
                var path = Path()
                path.addLines(points)
                path.closeSubpath()

                let color: Color = switch outline.kind {
                case .gps: accentColor
                case .robotTag: .mint
                }
                context.stroke(path, with: .color(color), lineWidth: 2.5)
                let tagText = outline.kind == .gps ? "GPS \(outline.id)" : "R\(outline.id)"
                let labelPos = CGPoint(x: first.x, y: max(imageRect.minY + 12, first.y - 11))
                context.draw(
                    Text(tagText)
                        .font(.caption2.bold().monospaced())
                        .foregroundStyle(color),
                    at: labelPos,
                    anchor: .leading
                )
            }
        }
        .allowsHitTesting(false)
        .accessibilityHidden(true)
    }

    private func drawFieldBoundary(
        context: inout GraphicsContext,
        imageRect: CGRect,
        pose: GpsPoseEstimate,
        map: FieldLandmarkMap
    ) {
        guard let k = pose.intrinsics, k.isValid else { return }
        let eye = SIMD3<Double>(pose.xM, pose.yM, pose.zM)
        let fwd = simd_normalize(pose.forwardVector)
        let up = simd_normalize(pose.upVector)
        let right = simd_normalize(simd_cross(fwd, up))
        guard allFinite(eye), allFinite(fwd), allFinite(up), allFinite(right) else { return }

        let half = Double(map.gps.innerWallM)
        let wallTop = Double(map.gps.stripTopM)

        func toCamera(_ w: SIMD3<Double>) -> SIMD3<Double> {
            let d = w - eye
            return SIMD3(simd_dot(d, right), -simd_dot(d, up), simd_dot(d, fwd))
        }

        func projectClipped(_ a: SIMD3<Double>, _ b: SIMD3<Double>) -> (CGPoint, CGPoint)? {
            var pa = toCamera(a)
            var pb = toCamera(b)
            let near = 0.08
            if pa.z < near && pb.z < near { return nil }
            if pa.z < near {
                let t = (near - pa.z) / (pb.z - pa.z)
                pa = pa + t * (pb - pa)
            } else if pb.z < near {
                let t = (near - pb.z) / (pa.z - pb.z)
                pb = pb + t * (pa - pb)
            }
            guard let qa = k.project(cameraPoint: pa), let qb = k.project(cameraPoint: pb) else { return nil }
            let sa = CGPoint(
                x: imageRect.minX + (qa.x / Double(k.width)) * imageRect.width,
                y: imageRect.minY + (qa.y / Double(k.height)) * imageRect.height
            )
            let sb = CGPoint(
                x: imageRect.minX + (qb.x / Double(k.width)) * imageRect.width,
                y: imageRect.minY + (qb.y / Double(k.height)) * imageRect.height
            )
            return (sa, sb)
        }

        let floorCorners = [
            SIMD3<Double>(-half, -half, 0),
            SIMD3<Double>(half, -half, 0),
            SIMD3<Double>(half, half, 0),
            SIMD3<Double>(-half, half, 0),
        ]
        let topCorners = floorCorners.map { SIMD3($0.x, $0.y, wallTop) }

        var perimeterPath = Path()
        for i in 0..<4 {
            let next = (i + 1) % 4
            if let (a, b) = projectClipped(floorCorners[i], floorCorners[next]) {
                perimeterPath.move(to: a)
                perimeterPath.addLine(to: b)
            }
            if let (a, b) = projectClipped(topCorners[i], topCorners[next]) {
                perimeterPath.move(to: a)
                perimeterPath.addLine(to: b)
            }
            if let (a, b) = projectClipped(floorCorners[i], topCorners[i]) {
                perimeterPath.move(to: a)
                perimeterPath.addLine(to: b)
            }
        }
        context.stroke(perimeterPath, with: .color(Color(hex: 0x53CCE9, alpha: 0.72)), lineWidth: 1.5)

        // Field center axes & +Y (0° heading) forward arrow
        var axisPath = Path()
        let origin = SIMD3<Double>(0, 0, 0.005)
        let fwdTip = SIMD3<Double>(0, 0.75, 0.005)
        let rightTip = SIMD3<Double>(0.45, 0, 0.005)
        if let (a, b) = projectClipped(origin, fwdTip) {
            axisPath.move(to: a)
            axisPath.addLine(to: b)
            context.draw(
                Text("+Y 0°")
                    .font(.caption2.bold().monospaced())
                    .foregroundStyle(Color(hex: 0x4FBF62)),
                at: CGPoint(x: b.x, y: b.y - 10),
                anchor: .center
            )
        }
        context.stroke(axisPath, with: .color(Color(hex: 0x4FBF62, alpha: 0.9)), lineWidth: 2.5)

        var xAxisPath = Path()
        if let (a, b) = projectClipped(origin, rightTip) {
            xAxisPath.move(to: a)
            xAxisPath.addLine(to: b)
            context.draw(
                Text("+X")
                    .font(.caption2.bold().monospaced())
                    .foregroundStyle(Color(hex: 0xE0414A)),
                at: CGPoint(x: b.x + 10, y: b.y),
                anchor: .leading
            )
        }
        context.stroke(xAxisPath, with: .color(Color(hex: 0xE0414A, alpha: 0.85)), lineWidth: 2.0)
    }

    private func fittedRect(container: CGSize, frameWidth: CGFloat, frameHeight: CGFloat) -> CGRect {
        guard frameWidth > 0, frameHeight > 0, container.width > 0, container.height > 0 else {
            return .zero
        }
        let scale = min(container.width / frameWidth, container.height / frameHeight)
        let w = frameWidth * scale
        let h = frameHeight * scale
        return CGRect(
            x: (container.width - w) * 0.5,
            y: (container.height - h) * 0.5,
            width: w,
            height: h
        )
    }

    private func allFinite(_ v: SIMD3<Double>) -> Bool {
        v.x.isFinite && v.y.isFinite && v.z.isFinite
    }
}
