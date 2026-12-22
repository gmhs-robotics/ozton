import ImageIO
import simd
import SwiftUI

/// A short presentation hold bridges isolated detector misses. LiveFrame remains the
/// sole source for measurement, tripod verification, logging, and upload decisions.
struct ScannerOverlayState {
    struct Snapshot {
        let width: Int
        let height: Int
        let outlines: [FieldOutline]
        let pose: GpsPoseEstimate?
    }

    private static let minimumHold: TimeInterval = 0.10
    private static let maxCaptureAge: TimeInterval = 0.5

    private struct Sample<Value> {
        let value: Value
        let capturedAt: Date
        let presentedAt: Date
        let hold: TimeInterval

        func fresh(at now: Date) -> Value? {
            guard (0...hold).contains(now.timeIntervalSince(presentedAt)),
                  (0...ScannerOverlayState.maxCaptureAge).contains(now.timeIntervalSince(capturedAt)) else {
                return nil
            }
            return value
        }
    }

    private(set) var orientation: CGImagePropertyOrientation = .right
    private var width = 0
    private var height = 0
    private var gpsOutlines: Sample<[FieldOutline]>?
    private var tagOutlines: Sample<[FieldOutline]>?
    private var localized: Sample<GpsPoseEstimate>?

    init(orientation: CGImagePropertyOrientation = .right) {
        self.orientation = orientation
    }

    mutating func clear() { self = Self(orientation: orientation) }

    mutating func observe(_ frame: LiveCameraFrame, presentedAt: Date) {
        let metrics = frame.metrics
        guard orientation == metrics.orientation else { return }
        if width != metrics.frameWidth || height != metrics.frameHeight {
            clear()
            width = metrics.frameWidth
            height = metrics.frameHeight
        }
        let gps = frame.analysis.outlines.filter { $0.kind == .gps }
        let tags = frame.analysis.outlines.filter { $0.kind == .robotTag }
        // Time spent analyzing an exposure does not consume its display interval.
        // Allow one missed result at the measured cadence, within the capture age limit.
        let fps = metrics.analyzedFPS
        let hold = fps.isFinite && fps > 0 ? max(Self.minimumHold, 2 / fps) : Self.minimumHold
        if !gps.isEmpty {
            gpsOutlines = Sample(value: gps, capturedAt: frame.capturedAt, presentedAt: presentedAt, hold: hold)
        }
        if !tags.isEmpty {
            tagOutlines = Sample(value: tags, capturedAt: frame.capturedAt, presentedAt: presentedAt, hold: hold)
        }
        if let pose = frame.analysis.pose {
            localized = Sample(value: pose, capturedAt: frame.capturedAt, presentedAt: presentedAt, hold: hold)
        }
    }

    func snapshot(at now: Date) -> Snapshot? {
        let outlines = (gpsOutlines?.fresh(at: now) ?? []) + (tagOutlines?.fresh(at: now) ?? [])
        let pose = localized?.fresh(at: now)
        guard !outlines.isEmpty || pose != nil else { return nil }
        return Snapshot(width: width, height: height, outlines: outlines, pose: pose)
    }
}

/// Renders VEX GPS strip outlines and projected 3D field edges per
/// Ozton Design Contract v2.1: dark halo (#0C0D10) beneath bright gold (#F5C518) strokes,
/// solid lines for observed GPS strips, dashed lines for inferred perimeter edges.
struct FieldOverlayCanvas: View {
    let snapshot: ScannerOverlayState.Snapshot?
    let fieldMap: FieldLandmarkMap?
    let showFieldBoundary: Bool
    let accentColor: Color

    var body: some View {
        Canvas { context, size in
            guard let snapshot else { return }
            let imageRect = fittedRect(
                container: size,
                frameWidth: CGFloat(snapshot.width),
                frameHeight: CGFloat(snapshot.height)
            )
            guard imageRect.width > 1, imageRect.height > 1 else { return }

            let haloColor = Color(hex: 0x0C0D10, alpha: 0.92)
            let observedStroke = StrokeStyle(lineWidth: 3.0, lineCap: .round, lineJoin: .round)
            let haloStroke = StrokeStyle(lineWidth: 7.0, lineCap: .round, lineJoin: .round)
            let inferredStroke = StrokeStyle(lineWidth: 3.0, lineCap: .round, lineJoin: .round, dash: [8, 6])

            // 1. Inferred 3D VEX field boundary & orientation arrow when pose is valid & fresh.
            if showFieldBoundary, let pose = snapshot.pose, let map = fieldMap {
                drawInferredField(
                    context: &context,
                    imageRect: imageRect,
                    pose: pose,
                    map: map,
                    haloColor: haloColor,
                    haloStroke: haloStroke,
                    inferredStroke: inferredStroke
                )
            }

            // 2. Observed GPS strip outlines (solid bright stroke over dark halo) + optional robot tags.
            for outline in snapshot.outlines {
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
                context.stroke(path, with: .color(haloColor), style: haloStroke)
                context.stroke(path, with: .color(color), style: observedStroke)

                let tagText = outline.kind == .gps ? "GPS \(outline.id)" : "R\(outline.id)"
                let labelPos = CGPoint(x: first.x, y: max(imageRect.minY + 14, first.y - 12))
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

    private func drawInferredField(
        context: inout GraphicsContext,
        imageRect: CGRect,
        pose: GpsPoseEstimate,
        map: FieldLandmarkMap,
        haloColor: Color,
        haloStroke: StrokeStyle,
        inferredStroke: StrokeStyle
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
                x: imageRect.minX + ((qa.x + 0.5) / Double(k.width)) * imageRect.width,
                y: imageRect.minY + ((qa.y + 0.5) / Double(k.height)) * imageRect.height
            )
            let sb = CGPoint(
                x: imageRect.minX + ((qb.x + 0.5) / Double(k.width)) * imageRect.width,
                y: imageRect.minY + ((qb.y + 0.5) / Double(k.height)) * imageRect.height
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

        var inferredPath = Path()
        for i in 0..<4 {
            let next = (i + 1) % 4
            if let (a, b) = projectClipped(floorCorners[i], floorCorners[next]) {
                inferredPath.move(to: a)
                inferredPath.addLine(to: b)
            }
            if let (a, b) = projectClipped(topCorners[i], topCorners[next]) {
                inferredPath.move(to: a)
                inferredPath.addLine(to: b)
            }
            if let (a, b) = projectClipped(floorCorners[i], topCorners[i]) {
                inferredPath.move(to: a)
                inferredPath.addLine(to: b)
            }
        }
        context.stroke(inferredPath, with: .color(haloColor), style: haloStroke)
        context.stroke(inferredPath, with: .color(accentColor), style: inferredStroke)

        // Center field +Y (0° forward) orientation arrow
        let origin = SIMD3<Double>(0, 0, 0.01)
        let tip = SIMD3<Double>(0, 0.72, 0.01)
        let wingL = SIMD3<Double>(-0.16, 0.52, 0.01)
        let wingR = SIMD3<Double>(0.16, 0.52, 0.01)
        var arrow = Path()
        if let (a, b) = projectClipped(origin, tip) {
            arrow.move(to: a)
            arrow.addLine(to: b)
            if let (_, wl) = projectClipped(tip, wingL) {
                arrow.move(to: b)
                arrow.addLine(to: wl)
            }
            if let (_, wr) = projectClipped(tip, wingR) {
                arrow.move(to: b)
                arrow.addLine(to: wr)
            }
            context.stroke(arrow, with: .color(haloColor), style: haloStroke)
            context.stroke(arrow, with: .color(Color(hex: 0xECECEE)), style: StrokeStyle(lineWidth: 3.5, lineCap: .round, lineJoin: .round))
        }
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
