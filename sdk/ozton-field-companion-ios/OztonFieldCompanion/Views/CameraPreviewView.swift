import SwiftUI
import UIKit

struct CameraPreviewView: View {
    let frame: AnalyzedFieldImage

    var body: some View {
        if let image = UIImage(data: frame.jpeg.data) {
            Color.black.overlay {
                GeometryReader { geometry in
                    let scale = min(geometry.size.width / CGFloat(frame.jpeg.width),
                                    geometry.size.height / CGFloat(frame.jpeg.height))
                    let imageSize = CGSize(width: CGFloat(frame.jpeg.width) * scale,
                                           height: CGFloat(frame.jpeg.height) * scale)
                    Image(uiImage: image)
                        .resizable()
                        .frame(width: imageSize.width, height: imageSize.height)
                        .overlay {
                            Canvas { context, size in
                                for outline in frame.analysis.outlines {
                                    let points = outline.corners.map {
                                        CGPoint(x: $0.x * size.width, y: $0.y * size.height)
                                    }
                                    guard let first = points.first else { continue }
                                    var path = Path()
                                    path.addLines(points)
                                    path.closeSubpath()
                                    let color: Color = switch outline.kind {
                                        case .gps: .yellow
                                        case .aprilTag: .cyan
                                        case .robotTag: .mint
                                    }
                                    context.stroke(path, with: .color(color), lineWidth: 2)
                                    context.draw(Text("\(outline.id)").font(.caption.bold()).foregroundStyle(color),
                                                 at: CGPoint(x: first.x, y: max(8, first.y - 9)), anchor: .leading)
                                }
                            }
                        }
                        .position(x: geometry.size.width / 2, y: geometry.size.height / 2)
                }
            }
            .accessibilityLabel("Analyzed camera frame")
        }
    }
}
