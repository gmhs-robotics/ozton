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

    var pages: [TagSheet] { TagSheet.pack(tags, in: printable) }

    @MainActor func pdf() -> Data {
        UIGraphicsPDFRenderer(bounds: paper.bounds).pdfData { renderer in
            for sheet in pages {
                renderer.beginPage()
                sheet.draw(in: renderer.cgContext, rect: printable)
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

    override var numberOfPages: Int { TagSheet.pack(tags, in: printableRect).count }

    override func drawContentForPage(at pageIndex: Int, in contentRect: CGRect) {
        let sheets = TagSheet.pack(tags, in: printableRect)
        guard let context = UIGraphicsGetCurrentContext(), sheets.indices.contains(pageIndex) else { return }
        sheets[pageIndex].draw(in: context, rect: printableRect)
    }
}

extension ChassisTagMount {
    var printWidthM: Double { sizeM * Double(RobotTagFamily.totalWidth) / Double(RobotTagFamily.widthAtBorder) }

    func fits(_ rect: CGRect) -> Bool {
        let edge = CGFloat(printWidthM * 72 / 0.0254)
        return rect.accommodates(width: edge, height: edge)
    }

    @MainActor func markerImage() -> UIImage {
        let size = CGSize(width: 120, height: 120)
        return UIGraphicsImageRenderer(size: size).image { renderer in
            UIColor.white.setFill()
            renderer.fill(CGRect(origin: .zero, size: size))
            drawMarker(in: renderer.cgContext, center: CGPoint(x: 60, y: 60), edge: 120 * sizeM / printWidthM)
        }
    }

    var whiteCells: [SIMD2<UInt32>] {
        let code = RobotTagFamily.codes[Int(id - RobotTagFamily.firstID)]
        let cells = RobotTagFamily.bitCells
        return cells.enumerated().compactMap { index, cell in
            code & (1 << (cells.count - 1 - index)) != 0 ? cell : nil
        }
    }

    fileprivate func drawMarker(in context: CGContext, center: CGPoint, edge: CGFloat) {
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

private extension CGRect {
    // Repeated metre-to-point conversion and rectangle subtraction can put a
    // shared edge a few ulps outside the sheet. Never scale the printed edge.
    static let printTolerance = CGFloat(1024).ulp * 64

    func accommodates(width w: CGFloat, height h: CGFloat) -> Bool {
        width + Self.printTolerance >= w && height + Self.printTolerance >= h
    }
}

/// Maximal empty rectangles. Split every intersected space and discard contained
/// rectangles. A smaller print can use a gap beside a larger one on an earlier sheet.
struct TagSheet {
    private var spaces: [CGRect]
    private(set) var prints: [(tag: ChassisTagMount, cut: CGRect)] = []
    private var oversized: UInt32? = nil
    private var labels: Bool

    static func pack(_ tags: [ChassisTagMount], in rect: CGRect) -> [TagSheet] {
        let compact = pack(tags, in: rect, labels: false)
        let labeled = pack(tags, in: rect, labels: true)
        return labeled.count == compact.count ? labeled : compact
    }

    private static func pack(_ tags: [ChassisTagMount], in rect: CGRect, labels: Bool) -> [TagSheet] {
        var sheets = [TagSheet]()
        for tag in tags.sorted(by: { $0.sizeM > $1.sizeM }) {
            if !tag.fits(rect) {
                sheets.append(TagSheet(spaces: [], oversized: tag.id, labels: false))
                continue
            }
            let edge = CGFloat(tag.printWidthM * 72 / 0.0254)
            let height = edge + (labels && edge >= 60 && rect.height >= edge + 14 ? 14 : 0)
            let index = sheets.firstIndex { page in
                page.spaces.contains { $0.accommodates(width: edge, height: height) }
            } ?? sheets.count
            if index == sheets.count { sheets.append(TagSheet(spaces: [rect], labels: labels)) }
            sheets[index].place(tag, edge: edge, height: height)
        }
        return sheets
    }

    private mutating func place(_ tag: ChassisTagMount, edge: CGFloat, height: CGFloat) {
        let fits = spaces.filter { $0.accommodates(width: edge, height: height) }
        guard let space = fits.min(by: { ($0.minY, $0.minX) < ($1.minY, $1.minX) }) else { return }
        let used = CGRect(origin: space.origin, size: CGSize(width: edge, height: height))
        prints.append((tag, CGRect(x: used.minX, y: used.maxY - edge, width: edge, height: edge)))
        var next = [CGRect]()
        for area in spaces {
            let overlap = area.intersection(used)
            guard overlap.width > CGRect.printTolerance, overlap.height > CGRect.printTolerance else {
                next.append(area)
                continue
            }
            if used.minX > area.minX { next.append(area.divided(atDistance: used.minX - area.minX, from: .minXEdge).slice) }
            if used.minY > area.minY { next.append(area.divided(atDistance: used.minY - area.minY, from: .minYEdge).slice) }
            if used.maxX < area.maxX { next.append(area.divided(atDistance: area.maxX - used.maxX, from: .maxXEdge).slice) }
            if used.maxY < area.maxY { next.append(area.divided(atDistance: area.maxY - used.maxY, from: .maxYEdge).slice) }
        }
        spaces = next.enumerated().compactMap { i, area in
            next.enumerated().contains { j, other in
                other.contains(area) && (other != area || j < i)
            } ? nil : area
        }
    }

    func draw(in context: CGContext, rect: CGRect) {
        let style: [NSAttributedString.Key: Any] = [.font: UIFont.systemFont(ofSize: 9), .foregroundColor: UIColor.black]
        if let oversized {
            ("Choose larger paper for AprilTag #\(oversized). The white margin must fit at actual size." as NSString)
                .draw(in: rect, withAttributes: style)
            return
        }
        context.saveGState()
        defer { context.restoreGState() }
        context.setStrokeColor(gray: 0.78, alpha: 1)
        context.setLineWidth(0.25)
        for (tag, cut) in prints {
            context.stroke(cut)
            if labels && cut.width >= 60 && rect.height >= cut.height + 14 {
                ("#\(tag.id)   TOP ↑" as NSString).draw(at: CGPoint(x: cut.minX, y: cut.minY - 13), withAttributes: style)
            }
            tag.drawMarker(in: context, center: CGPoint(x: cut.midX, y: cut.midY), edge: tag.sizeM * 72 / 0.0254)
        }
    }
}
