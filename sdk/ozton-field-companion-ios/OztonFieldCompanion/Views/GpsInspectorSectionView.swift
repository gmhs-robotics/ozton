import PhotosUI
import SwiftUI
import UIKit

/// Still-photo VEX GPS strip inspector with optional guided seam selection.
///
/// Uses the exact same `OpticalLocalizer` / `GpsStripDecoder` pipeline as live capture.
/// Still images without calibrated intrinsics never transmit pose guesses to the Hub.
struct GpsInspectorSectionView: View {
    let store: CompanionStore
    @State private var selectedItem: PhotosPickerItem?
    @State private var pendingStartPoint: CGPoint?

    var body: some View {
        Section {
            PhotosPicker(selection: $selectedItem, matching: .images) {
                Label("Inspect Field Photo", systemImage: "photo.on.rectangle")
            }
            .onChange(of: selectedItem) { _, newItem in
                guard let newItem else { return }
                Task {
                    pendingStartPoint = nil
                    if let data = try? await newItem.loadTransferable(type: Data.self) {
                        await store.inspectImageData(data)
                    }
                }
            }

            if store.isInspectingImage {
                HStack {
                    ProgressView()
                    Text("Scanning image for VEX GPS strips…")
                        .font(.footnote)
                        .foregroundStyle(.secondary)
                }
            }

            if let image = store.inspectedImage {
                inspectedImageCanvas(image: image)

                HStack {
                    Text(
                        pendingStartPoint == nil
                            ? "Tap two points along a strip seam to run guided decoding."
                            : "Tap the end point of the strip seam."
                    )
                    .font(.caption)
                    .foregroundStyle(.secondary)
                    Spacer()
                    if !store.guidedROIs.isEmpty || pendingStartPoint != nil {
                        Button("Reset Guides") {
                            pendingStartPoint = nil
                            store.clearGuidedROIs()
                        }
                        .font(.caption)
                    }
                }
            }

            if let outcome = store.inspectedOutcome {
                LabeledContent("Result") {
                    Text(outcome.statusLabel)
                        .font(.caption.weight(.semibold))
                        .foregroundStyle(statusColor(for: outcome))
                }

                switch outcome {
                case .recognizedUncalibrated(let strips, let reason):
                    Text(reason)
                        .font(.caption)
                        .foregroundStyle(.orange)
                    stripRows(strips)
                case .localized(let pose, let strips):
                    LabeledContent("Position (m)") {
                        Text(String(format: "x %.2f, y %.2f, z %.2f", pose.xM, pose.yM, pose.zM))
                            .font(.caption.monospaced())
                    }
                    LabeledContent("Heading") {
                        Text(String(format: "%.1f°", pose.headingDeg))
                            .font(.caption.monospaced())
                    }
                    stripRows(strips)
                case .ambiguous(let reason), .invalid(let reason), .noStripDetected(let reason):
                    Text(reason)
                        .font(.caption)
                        .foregroundStyle(.secondary)
                }
            }
        } header: {
            Text("Optical GPS Photo Inspector (Local Only)")
        } footer: {
            Text(
                "Runs the on-device GPS strip detector and guided decoder locally. Still photos without calibrated intrinsics report strip matches only and never transmit a pose estimate."
            )
        }
    }

    @ViewBuilder
    private func inspectedImageCanvas(image: UIImage) -> some View {
        let imageSize = image.size
        let aspect = imageSize.width / max(1, imageSize.height)
        GeometryReader { geometry in
            let drawSize = geometry.size
            ZStack {
                Image(uiImage: image)
                    .resizable()
                    .scaledToFit()
                    .frame(width: drawSize.width, height: drawSize.height)

                Canvas { context, size in
                    let sx = size.width / max(1, imageSize.width)
                    let sy = size.height / max(1, imageSize.height)

                    for strip in store.inspectedOutcome?.detectedStrips ?? [] {
                        var path = Path()
                        path.move(to: CGPoint(x: strip.seamStart.x * sx, y: strip.seamStart.y * sy))
                        path.addLine(to: CGPoint(x: strip.seamEnd.x * sx, y: strip.seamEnd.y * sy))
                        context.stroke(path, with: .color(.green), lineWidth: 2.5)
                    }

                    for roi in store.guidedROIs {
                        var path = Path()
                        path.move(to: CGPoint(x: roi.start.x * sx, y: roi.start.y * sy))
                        path.addLine(to: CGPoint(x: roi.end.x * sx, y: roi.end.y * sy))
                        context.stroke(path, with: .color(.yellow), lineWidth: 2.0)
                    }

                    if let start = pendingStartPoint {
                        let pt = CGPoint(x: start.x * sx, y: start.y * sy)
                        let dot = CGRect(x: pt.x - 5, y: pt.y - 5, width: 10, height: 10)
                        context.fill(Path(ellipseIn: dot), with: .color(.yellow))
                    }
                }
            }
            .contentShape(Rectangle())
            .onTapGesture { location in
                let imagePoint = CGPoint(
                    x: location.x * (imageSize.width / max(1, drawSize.width)),
                    y: location.y * (imageSize.height / max(1, drawSize.height))
                )
                if let start = pendingStartPoint {
                    pendingStartPoint = nil
                    store.addGuidedROI(start: start, end: imagePoint)
                } else {
                    pendingStartPoint = imagePoint
                }
            }
        }
        .aspectRatio(aspect, contentMode: .fit)
        .clipShape(RoundedRectangle(cornerRadius: 10))
    }

    @ViewBuilder
    private func stripRows(_ strips: [DecodedStripObservation]) -> some View {
        ForEach(Array(strips.enumerated()), id: \.offset) { _, strip in
            VStack(alignment: .leading, spacing: 2) {
                Text(
                    "Strip #\(strip.match.stripID) · cols \(strip.match.startColumn)–\(strip.endColumnExclusive - 1) (phase \(strip.match.startPhase))"
                )
                .font(.caption.monospaced())
                Text(
                    String(
                        format: "%d/%d bits (%.0f%%) · margin %d · pitch %.1f px",
                        strip.match.matchedBits,
                        strip.match.length,
                        strip.match.agreementRatio * 100,
                        strip.match.marginBits,
                        strip.meanPitchPx
                    )
                )
                .font(.caption2)
                .foregroundStyle(.secondary)
            }
        }
    }

    private func statusColor(for outcome: OpticalLocalizationOutcome) -> Color {
        switch outcome {
        case .localized: .green
        case .recognizedUncalibrated, .ambiguous: .orange
        case .invalid: .red
        case .noStripDetected: .secondary
        }
    }
}
