import SwiftUI
import simd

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
