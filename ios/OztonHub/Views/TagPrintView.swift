import SwiftUI
import UIKit

struct TagPrintView: View {
    let store: CompanionStore
    @State private var problem: String?

    var body: some View {
        OztonList {
            if !store.isConnected || store.syncedHubRobotTags.isEmpty {
                ContentUnavailableView(
                    "No Hub tags", systemImage: "qrcode",
                    description: Text("Connect to Hub and place an AprilTag on the robot in the desktop project.")
                )
            } else {
                Section {
                    ForEach(store.syncedHubRobotTags, id: \.id) { tag in
                        Button {
                            printTag(tag)
                        } label: {
                            HStack {
                                Canvas { context, size in
                                    context.withCGContext { graphics in
                                        tag.drawMarker(in: graphics, center: CGPoint(x: size.width / 2, y: size.height / 2),
                                                       edge: size.width * 0.8)
                                    }
                                }
                                .frame(width: 64, height: 64)
                                .background(.white)
                                VStack(alignment: .leading) {
                                    Text("AprilTag \(tag.id)").font(.headline)
                                    Text("\(tag.sizeM * 1000, format: .number) mm black edge")
                                        .foregroundStyle(.secondary)
                                }
                                Spacer()
                                Image(systemName: "printer")
                            }
                        }
                        .accessibilityHint("Open AirPrint")
                    }
                } footer: {
                    Text("Print at actual size. Measure the black edge after printing and keep the white margin on all four sides.")
                }
            }
        }
        .navigationTitle("Print tags")
        .alert("Printing unavailable", isPresented: Binding(
            get: { problem != nil }, set: { if !$0 { problem = nil } }
        )) { Button("OK") {} } message: { Text(problem ?? "") }
    }

    private func printTag(_ tag: ChassisTagMount) {
        guard UIPrintInteractionController.isPrintingAvailable else {
            problem = "AirPrint is unavailable on this device."
            return
        }
        let controller = UIPrintInteractionController.shared
        let info = UIPrintInfo(dictionary: nil)
        info.jobName = "Ozton · AprilTag \(tag.id)"
        info.outputType = .grayscale
        controller.printInfo = info
        controller.printPageRenderer = TagPage(tag: tag)
        controller.present(animated: true) { _, _, error in
            if let error { problem = error.localizedDescription }
        }
    }
}

private final class TagPage: UIPrintPageRenderer {
    private let tag: ChassisTagMount

    init(tag: ChassisTagMount) {
        self.tag = tag
        super.init()
    }

    override var numberOfPages: Int { 1 }

    override func drawContentForPage(at pageIndex: Int, in contentRect: CGRect) {
        guard let context = UIGraphicsGetCurrentContext() else { return }
        let edge = CGFloat(tag.sizeM) * 72 / 0.0254
        let required = edge * CGFloat(RobotTagFamily.totalWidth) / CGFloat(RobotTagFamily.widthAtBorder)
        guard required <= min(contentRect.width, contentRect.height) else {
            ("Choose larger paper for AprilTag \(tag.id). The marker and margin must fit at actual size." as NSString)
                .draw(in: contentRect, withAttributes: [.font: UIFont.systemFont(ofSize: 16)])
            return
        }
        tag.drawMarker(in: context, center: CGPoint(x: contentRect.midX, y: contentRect.midY), edge: edge)
    }
}

private extension ChassisTagMount {
    func drawMarker(in context: CGContext, center: CGPoint, edge: CGFloat) {
        let code = RobotTagFamily.codes[Int(id - RobotTagFamily.firstID)]
        let cells = RobotTagFamily.bitCells
        let pitch = edge / CGFloat(RobotTagFamily.widthAtBorder)
        context.saveGState()
        defer { context.restoreGState() }
        context.translateBy(x: center.x - edge / 2, y: center.y - edge / 2)
        context.setShouldAntialias(false)
        context.setFillColor(gray: 0, alpha: 1)
        context.fill(CGRect(x: 0, y: 0, width: edge, height: edge))
        context.setFillColor(gray: 1, alpha: 1)
        for (index, cell) in cells.enumerated() where code & (1 << (cells.count - 1 - index)) != 0 {
            context.fill(CGRect(x: CGFloat(cell.x) * pitch, y: CGFloat(cell.y) * pitch, width: pitch, height: pitch))
        }
    }
}
