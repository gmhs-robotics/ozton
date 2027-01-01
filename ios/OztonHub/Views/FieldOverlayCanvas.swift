import CoreGraphics
import Foundation
import ImageIO
import SwiftUI
import simd

/// Solid strokes mark measured landmarks. Dashed strokes show registered geometry.
struct FieldOverlayCanvas: View {
    let snapshot: ScannerOverlayState.Snapshot?
    let field: GPSField
    let showFieldBoundary: Bool
    let accentColor: Color

    private let haloColor = Color(hex: 0x0C0D10, alpha: 0.92)
    private let observedStroke = StrokeStyle(lineWidth: 3, lineCap: .round, lineJoin: .round)
    private let haloStroke = StrokeStyle(lineWidth: 7, lineCap: .round, lineJoin: .round)
    private let inferredStroke = StrokeStyle(lineWidth: 3, lineCap: .round, lineJoin: .round, dash: [8, 6])

    var body: some View {
        Canvas { context, size in
            guard let snapshot else { return }
            let imageRect = fittedRect(container: size, width: snapshot.width, height: snapshot.height)
            guard imageRect.width > 1, imageRect.height > 1 else { return }

            var imageContext = context
            imageContext.clip(to: Path(imageRect))
            var identifiedStrips: [FieldOverlayProjection.Strip] = []
            if let pose = snapshot.pose,
               let projection = FieldOverlayProjection(pose: pose, field: field, imageRect: imageRect) {
                if showFieldBoundary {
                    drawField(in: imageContext, projection: projection, field: field)
                }
                identifiedStrips = projection.identifiedStrips(in: field)
                let stripEdges = identifiedStrips.flatMap { strip in
                    // The top of the strip is already marked by the dashed field edge.
                    strip.sidesAndBottom + (showFieldBoundary ? [] : [strip.top].compactMap { $0 })
                }
                stroke(path(for: stripEdges), in: imageContext, color: accentColor, style: inferredStroke)
            }

            for outline in snapshot.outlines {
                let identified = outline.kind == .gps && identifiedStrips.contains { $0.id == outline.id }
                drawObserved(outline, identified: identified, in: imageContext, imageRect: imageRect)
            }

            for strip in identifiedStrips {
                if let top = strip.top {
                    drawLabel("GPS \(strip.id)", at: top.center, anchor: .center,
                              color: accentColor, in: imageContext, imageRect: imageRect)
                }
            }
        }
        .allowsHitTesting(false)
        .accessibilityHidden(true)
    }

    private func drawObserved(
        _ outline: FieldOutline, identified: Bool, in context: GraphicsContext, imageRect: CGRect
    ) {
        let points = outline.corners.map {
            CGPoint(x: imageRect.minX + $0.x * imageRect.width, y: imageRect.minY + $0.y * imageRect.height)
        }
        guard let first = points.first else { return }

        var path = Path()
        if identified, points.count == 4 {
            // Evidence spans end where the code is unreadable. Emphasize their
            // long edges without drawing a moving crossbar through the strip.
            path.addLines([points[0], points[1]])
            path.move(to: points[2])
            path.addLine(to: points[3])
        } else {
            path.addLines(points)
            path.closeSubpath()
        }

        let color: Color = outline.kind == .gps ? accentColor : .mint
        stroke(path, in: context, color: color, style: observedStroke)
        if !identified {
            let label = outline.kind == .gps ? "GPS \(outline.id)" : "R\(outline.id)"
            drawLabel(label, at: first, anchor: .leading, color: color, in: context, imageRect: imageRect)
        }
    }

    private func drawField(
        in context: GraphicsContext, projection: FieldOverlayProjection, field: GPSField
    ) {
        let half = Double(field.innerWallM)
        let top = Double(field.stripTopM)
        let floor = [
            SIMD3<Double>(-half, -half, 0), SIMD3<Double>(half, -half, 0),
            SIMD3<Double>(half, half, 0), SIMD3<Double>(-half, half, 0),
        ]
        let wall = floor.map { SIMD3($0.x, $0.y, top) }
        let edges = floor.indices.flatMap { i -> [FieldOverlayProjection.Segment] in
            let next = (i + 1) % floor.count
            return [
                projection.segment(from: floor[i], to: floor[next]),
                projection.segment(from: wall[i], to: wall[next]),
                projection.segment(from: floor[i], to: wall[i]),
            ].compactMap { $0 }
        }
        stroke(path(for: edges), in: context, color: accentColor, style: inferredStroke)

        // Center field +Y (0° forward) orientation arrow.
        let origin = SIMD3<Double>(0, 0, 0.01)
        let tip = SIMD3<Double>(0, 0.72, 0.01)
        let arrow = [
            projection.segment(from: origin, to: tip),
            projection.segment(from: tip, to: SIMD3(-0.16, 0.52, 0.01)),
            projection.segment(from: tip, to: SIMD3(0.16, 0.52, 0.01)),
        ].compactMap { $0 }
        stroke(path(for: arrow), in: context, color: Color(hex: 0xECECEE), style: observedStroke)
    }

    private func path(for segments: [FieldOverlayProjection.Segment]) -> Path {
        var path = Path()
        for segment in segments {
            path.move(to: segment.start)
            path.addLine(to: segment.end)
        }
        return path
    }

    private func stroke(_ path: Path, in context: GraphicsContext, color: Color, style: StrokeStyle) {
        guard !path.isEmpty else { return }
        context.stroke(path, with: .color(haloColor), style: haloStroke)
        context.stroke(path, with: .color(color), style: style)
    }

    private func drawLabel(
        _ label: String, at point: CGPoint, anchor: UnitPoint, color: Color,
        in context: GraphicsContext, imageRect: CGRect
    ) {
        context.draw(
            Text(label).font(.caption2.bold().monospaced()).foregroundStyle(color),
            at: CGPoint(x: point.x, y: max(imageRect.minY + 14, point.y - 12)),
            anchor: anchor
        )
    }

    private func fittedRect(container: CGSize, width: Int, height: Int) -> CGRect {
        guard width > 0, height > 0, container.width > 0, container.height > 0 else { return .zero }
        let scale = min(container.width / CGFloat(width), container.height / CGFloat(height))
        let w = CGFloat(width) * scale
        let h = CGFloat(height) * scale
        return CGRect(x: (container.width - w) * 0.5, y: (container.height - h) * 0.5, width: w, height: h)
    }
}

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

    init?(pose: GpsPoseEstimate, field: GPSField, imageRect: CGRect) {
        guard pose.fieldMap == field.identity,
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

    func identifiedStrips(in field: GPSField) -> [Strip] {
        func point(_ coordinates: SIMD3<Float>) -> SIMD3<Double> {
            SIMD3(Double(coordinates.x), Double(coordinates.y), Double(coordinates.z))
        }

        return field.strips.compactMap { strip in
            guard stripIDs.contains(Int(strip.id)) else { return nil }
            let a = point(strip.startTopCornerM)
            guard simd_dot(eye - a, point(strip.inwardNormal)) > 0 else { return nil }
            let b = a + point(strip.columnTangent) * Double(2 * field.innerWallM)
            let down = SIMD3(0, 0, -2 * Double(field.rowHeightM))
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

/// A short presentation hold bridges isolated detector misses. LiveFrame remains the
/// sole source for measurement, robot pose composition, logging, and upload decisions.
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
