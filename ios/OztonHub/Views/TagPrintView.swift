import SwiftUI
import UIKit
import PDFKit

struct TagPrintView: View {
    let store: CompanionStore
    @State private var preferHub: Bool
    @State private var selected = Set<ChassisTagMount>()
    @State private var paper = TagDocument.Paper.letter
    @State private var preview: Preview?
    @State private var problem: String?

    init(store: CompanionStore, preferHub: Bool = true) {
        self.store = store
        _preferHub = State(initialValue: preferHub)
    }

    private var tags: [ChassisTagMount] {
        preferHub && store.isUsingHubSyncedRobotTags ? store.syncedHubRobotTags : store.localTags
    }

    private var document: TagDocument {
        TagDocument(tags: tags.filter { selected.contains($0) }, paper: paper)
    }

    var body: some View {
        OztonList {
            if store.isUsingHubSyncedRobotTags {
                Picker("Mounts", selection: $preferHub) {
                    Text("Hub project").tag(true)
                    Text("On device").tag(false)
                }
                .pickerStyle(.segmented)
            }
            if tags.isEmpty {
                ContentUnavailableView("No tags", systemImage: "qrcode",
                                       description: Text("Add a local mount or connect to a Hub project with AprilTags."))
                NavigationLink("Robot & AprilTags") { RobotStudio(store: store) }
            } else {
                Section {
                    ForEach(tags, id: \.id) { tag in
                        Button {
                            if !selected.insert(tag).inserted { selected.remove(tag) }
                        } label: {
                            HStack {
                                Image(uiImage: tag.markerImage()).resizable().frame(width: 64, height: 64)
                                VStack(alignment: .leading) {
                                    Text("AprilTag #\(tag.id)").font(.headline)
                                    Text("\(tag.sizeM * 1000, format: .number) mm black edge")
                                        .foregroundStyle(.secondary)
                                }
                                Spacer()
                                Image(systemName: selected.contains(tag) ? "checkmark.circle.fill" : "circle")
                            }
                        }
                        .accessibilityAddTraits(selected.contains(tag) ? .isSelected : [])
                    }
                    Button(selected.count == tags.count ? "Deselect all" : "Select all") {
                        selected = selected.count == tags.count ? [] : Set(tags)
                    }
                } header: {
                    Text("\(document.tags.count) selected")
                } footer: {
                    Text("Tags share a sheet at actual size. Cut along the light lines to keep the white margin. Check the black edge with a ruler.")
                }
                Section {
                    Button("AirPrint", systemImage: "printer") { printTags() }
                        .disabled(document.tags.isEmpty)
                    Picker("PDF paper", selection: $paper) {
                        ForEach(TagDocument.Paper.allCases, id: \.self) { Text($0.rawValue).tag($0) }
                    }
                    if let oversized = document.tags.first(where: { !$0.fits(document.printable) }) {
                        Text("Tag #\(oversized.id) won’t fit this PDF. Use AirPrint with larger paper.")
                    } else {
                        Text("PDF pages · \(document.pages.count)")
                        Button("Preview PDF", systemImage: "doc.text.magnifyingglass") {
                            preview = Preview(document: document)
                        }
                        .disabled(document.tags.isEmpty)
                        ShareLink(item: document, preview: SharePreview("Ozton AprilTags")) {
                            Label("Share PDF", systemImage: "square.and.arrow.up")
                        }
                        .disabled(document.tags.isEmpty)
                    }
                }
            }
        }
        .navigationTitle("Print tags")
        .toolbar(.visible, for: .navigationBar)
        .onChange(of: tags, initial: true) { _, tags in selected = Set(tags) }
        .sheet(item: $preview) { page in
            NavigationStack {
                TagPDFPreview(document: page.document)
                    .navigationTitle(page.document.paper.rawValue)
                    .navigationBarTitleDisplayMode(.inline)
                    .toolbar {
                        ToolbarItem(placement: .cancellationAction) {
                            Button("Done") { preview = nil }
                        }
                        ToolbarItem(placement: .primaryAction) {
                            ShareLink(item: page.document, preview: SharePreview("Ozton AprilTags"))
                        }
                    }
            }
        }
        .alert("Printing unavailable", isPresented: Binding(
            get: { problem != nil }, set: { if !$0 { problem = nil } }
        )) { Button("OK") {} } message: { Text(problem ?? "") }
    }

    private struct Preview: Identifiable {
        let id = UUID()
        let document: TagDocument
    }

    private func printTags() {
        guard UIPrintInteractionController.isPrintingAvailable else {
            problem = "AirPrint is unavailable on this device."
            return
        }
        let controller = UIPrintInteractionController.shared
        let info = UIPrintInfo(dictionary: nil)
        info.jobName = "Ozton AprilTags"
        info.outputType = .grayscale
        controller.printInfo = info
        controller.printPageRenderer = TagPages(tags: document.tags)
        controller.present(animated: true) { _, _, error in
            if let error { problem = error.localizedDescription }
        }
    }
}

private struct TagPDFPreview: UIViewRepresentable {
    let document: TagDocument

    func makeUIView(context: Context) -> PDFView {
        let view = PDFView()
        view.document = PDFDocument(data: document.pdf())
        view.autoScales = true
        return view
    }

    func updateUIView(_ view: PDFView, context: Context) {}
}
