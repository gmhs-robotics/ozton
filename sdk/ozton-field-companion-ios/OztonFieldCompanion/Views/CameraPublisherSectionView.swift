import SwiftUI
import UIKit

struct CameraPublisherSectionView: View {
    @Environment(\.openURL) private var openURL
    let store: CompanionStore

    var body: some View {
        Section {
            HStack {
                Text("Camera")
                Spacer()
                Text(store.cameraAvailability.statusLabel)
                    .font(.caption.weight(.semibold))
                    .foregroundStyle(availabilityTint)
            }

            Text(store.cameraAvailability.detailMessage)
                .font(.footnote)
                .foregroundStyle(.secondary)

            if store.cameraAvailability.shouldOfferSettingsLink {
                Button("Open iOS Settings") {
                    if let url = URL(string: UIApplication.openSettingsURLString) {
                        openURL(url)
                    }
                }
            }

            if store.publisher.isPublishing {
                CameraPreviewView(session: store.captureSession)
                    .frame(height: 220)
                    .clipShape(RoundedRectangle(cornerRadius: 12))
            }

            if store.publisher.isPublishing {
                Button("Stop Publishing", role: .destructive) {
                    store.stopCameraPublishing()
                }
            } else {
                Button {
                    Task { await store.startCameraPublishing() }
                } label: {
                    if store.isCameraStarting {
                        ProgressView()
                            .controlSize(.small)
                    } else {
                        Text("Start Publishing")
                    }
                }
                .disabled(!store.canStartCamera)
            }

            if let cameraID = store.publisher.cameraID {
                LabeledContent("Publisher ID") {
                    Text(cameraID)
                        .font(.caption2.monospaced())
                        .lineLimit(1)
                        .truncationMode(.middle)
                }
            }

            if store.publisher.isPublishing || store.publisher.stats.lastSequence > 0 {
                LabeledContent("Sequence", value: "\(store.publisher.stats.lastSequence)")
                LabeledContent("Uploaded", value: "\(store.publisher.stats.uploadedFrames)")
                LabeledContent("Dropped", value: "\(store.publisher.stats.droppedFrames)")
                LabeledContent("Failed", value: "\(store.publisher.stats.failedFrames)")

                if let dims = store.publisher.stats.lastFrameDimensions,
                   let bytes = store.publisher.stats.lastFrameBytes
                {
                    let kb = Double(bytes) / 1024.0
                    LabeledContent("Last Frame", value: String(format: "%@ · %.0f KiB", dims, kb))
                }
            }

            if let error = store.publisher.lastErrorMessage {
                Label(error, systemImage: "exclamationmark.triangle.fill")
                    .font(.footnote)
                    .foregroundStyle(.red)
            } else if let note = store.cameraStatusNote {
                Text(note)
                    .font(.footnote)
                    .foregroundStyle(.secondary)
            }

            LabeledContent("Pose Upload") {
                Text("Disabled")
                    .font(.caption.weight(.medium))
                    .foregroundStyle(.secondary)
            }
        } header: {
            Text("Camera Publisher (Opt-In)")
        } footer: {
            Text(
                "Sends upright JPEGs (<= 1280 px, <= 1 MiB) sequentially at up to 5 fps with a fresh lowercased UUID on each start. Frames arriving while an upload is in flight are discarded. Pose upload is omitted in this build because validated field alignment is unavailable."
            )
        }
    }

    private var availabilityTint: Color {
        switch store.cameraAvailability {
        case .availableAuthorized: .green
        case .availableNotDetermined: .orange
        case .denied, .restricted, .unavailable: .secondary
        }
    }
}
