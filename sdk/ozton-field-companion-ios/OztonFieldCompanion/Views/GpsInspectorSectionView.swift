import PhotosUI
import SwiftUI

struct GpsInspectorSectionView: View {
    @State private var selectedItem: PhotosPickerItem?
    @State private var image: AnalyzedFieldImage?
    @State private var isWorking = false
    @State private var failed = false

    var body: some View {
        Section("Field Photo Inspector") {
            PhotosPicker(selection: $selectedItem, matching: .images) {
                Label("Inspect Field Photo", systemImage: "photo.on.rectangle")
            }
            if isWorking {
                ProgressView("Scanning field landmarks")
            } else if let image {
                CameraPreviewView(frame: image)
                    .aspectRatio(CGFloat(image.jpeg.width) / CGFloat(image.jpeg.height), contentMode: .fit)
                    .clipShape(RoundedRectangle(cornerRadius: 10))
                if image.analysis.status == .metalUnavailable {
                    Text(image.analysis.status.rawValue)
                } else if image.analysis.outlines.isEmpty {
                    Text("No field landmarks detected")
                } else {
                    LabeledContent("Landmarks", value: "\(image.analysis.outlines.count)")
                }
                LabeledContent("Camera Pose", value: "No fix")
            } else if failed {
                Text("Unable to open the selected photo.")
            }
        }
        .task(id: selectedItem) {
            guard let selectedItem else { return }
            isWorking = true
            failed = false
            image = nil
            let candidate = await inspect(selectedItem)
            guard !Task.isCancelled else { return }
            image = candidate
            failed = candidate == nil
            isWorking = false
        }
    }

    private func inspect(_ item: PhotosPickerItem) async -> AnalyzedFieldImage? {
        guard let data = try? await item.loadTransferable(type: Data.self), !Task.isCancelled else { return nil }
        // Photo processing blocks on Metal completion and must stay off the main actor.
        return await Task.detached(priority: .userInitiated) {
            FieldPhotoAnalysis.inspect(data)
        }.value
    }
}
