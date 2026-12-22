import SwiftUI

/// Solid strokes mark measured landmarks. Dashed strokes show registered geometry.
struct FieldOverlayCanvas: View {
    let snapshot: ScannerOverlayState.Snapshot?
    let fieldMap: FieldLandmarkMap?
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
            if let pose = snapshot.pose, let map = fieldMap,
               let projection = FieldOverlayProjection(pose: pose, map: map, imageRect: imageRect) {
                if showFieldBoundary {
                    drawField(in: imageContext, projection: projection, gps: map.gps)
                }
                identifiedStrips = projection.identifiedStrips(in: map.gps)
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
        in context: GraphicsContext, projection: FieldOverlayProjection, gps: FieldLandmarkMap.GPS
    ) {
        let half = Double(gps.innerWallM)
        let top = Double(gps.stripTopM)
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
