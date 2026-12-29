import SwiftUI
import UniformTypeIdentifiers

struct TagDocument: Transferable {
    enum Paper: String, CaseIterable {
        case letter = "US Letter", a4 = "A4"

        var bounds: CGRect {
            switch self {
            case .letter: CGRect(x: 0, y: 0, width: 612, height: 792)
            case .a4: CGRect(x: 0, y: 0, width: 210 * 72 / 25.4, height: 297 * 72 / 25.4)
            }
        }
    }

    let tags: [ChassisTagMount]
    let paper: Paper

    static var transferRepresentation: some TransferRepresentation {
        DataRepresentation(exportedContentType: .pdf) { document in
            await document.pdf()
        }.suggestedFileName("Ozton AprilTags.pdf")
    }

    var printable: CGRect { paper.bounds.insetBy(dx: 18, dy: 18) }

    @MainActor func pdf() -> Data {
        UIGraphicsPDFRenderer(bounds: paper.bounds).pdfData { renderer in
            for tag in tags {
                renderer.beginPage()
                tag.drawPage(in: renderer.cgContext, rect: printable)
            }
        }
    }
}

final class TagPages: UIPrintPageRenderer {
    private let tags: [ChassisTagMount]

    init(tags: [ChassisTagMount]) {
        self.tags = tags
        super.init()
    }

    override var numberOfPages: Int { tags.count }

    override func drawContentForPage(at pageIndex: Int, in contentRect: CGRect) {
        guard let context = UIGraphicsGetCurrentContext(), tags.indices.contains(pageIndex) else { return }
        tags[pageIndex].drawPage(in: context, rect: contentRect)
    }
}

extension ChassisTagMount {
    var printWidthM: Double { sizeM * Double(RobotTagFamily.totalWidth) / Double(RobotTagFamily.widthAtBorder) }

    func fits(_ rect: CGRect) -> Bool {
        printWidthM * 72 / 0.0254 <= min(rect.width, rect.height)
    }

    @MainActor func markerImage() -> UIImage {
        let size = CGSize(width: 120, height: 120)
        return UIGraphicsImageRenderer(size: size).image { renderer in
            UIColor.white.setFill()
            renderer.fill(CGRect(origin: .zero, size: size))
            drawMarker(in: renderer.cgContext, center: CGPoint(x: 60, y: 60), edge: 120 * sizeM / printWidthM)
        }
    }

    func drawPage(in context: CGContext, rect: CGRect) {
        let style: [NSAttributedString.Key: Any] = [.font: UIFont.systemFont(ofSize: 13), .foregroundColor: UIColor.black]
        guard fits(rect) else {
            ("Choose larger paper for AprilTag #\(id). The white margin must fit at actual size." as NSString)
                .draw(in: rect, withAttributes: style)
            return
        }
        let center = CGPoint(x: rect.midX, y: rect.midY)
        drawMarker(in: context, center: center, edge: sizeM * 72 / 0.0254)
        if rect.height - printWidthM * 72 / 0.0254 >= 64 {
            ("Ozton   /   tag36h11   #\(id)   /   TOP ↑" as NSString).draw(at: rect.origin, withAttributes: style)
            let line = "Print at 100%   ·   Check black edge: \((sizeM * 1000).formatted()) mm"
            (line as NSString).draw(at: CGPoint(x: rect.minX, y: rect.maxY - 18), withAttributes: style)
        }
    }

    var whiteCells: [SIMD2<UInt32>] {
        let code = RobotTagFamily.codes[Int(id - RobotTagFamily.firstID)]
        let cells = RobotTagFamily.bitCells
        return cells.enumerated().compactMap { index, cell in
            code & (1 << (cells.count - 1 - index)) != 0 ? cell : nil
        }
    }

    private func drawMarker(in context: CGContext, center: CGPoint, edge: CGFloat) {
        let pitch = edge / CGFloat(RobotTagFamily.widthAtBorder)
        context.saveGState()
        defer { context.restoreGState() }
        context.translateBy(x: center.x - edge / 2, y: center.y - edge / 2)
        context.setShouldAntialias(false)
        context.setFillColor(gray: 0, alpha: 1)
        context.fill(CGRect(x: 0, y: 0, width: edge, height: edge))
        context.setFillColor(gray: 1, alpha: 1)
        for cell in whiteCells {
            context.fill(CGRect(x: CGFloat(cell.x) * pitch, y: CGFloat(cell.y) * pitch, width: pitch, height: pitch))
        }
    }
}
