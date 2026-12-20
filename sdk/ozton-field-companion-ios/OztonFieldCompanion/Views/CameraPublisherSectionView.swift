import SwiftUI
import UIKit

struct CameraPublisherSectionView: View {
    @Environment(\.openURL) private var openURL
    @Bindable var store: CompanionStore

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

            if let frame = store.liveFrame {
                CameraPreviewView(frame: frame.image)
                    .frame(height: 300)
                    .clipShape(RoundedRectangle(cornerRadius: 12))
                liveSummary(frame.image)
            }

            if store.isPreviewing {
                Button("Stop Camera", role: .destructive) { store.stopCameraPreview() }
            } else {
                Button("Start Camera Preview") { Task { await store.startCameraPreview() } }
                    .disabled(!store.canStartCamera)
            }

            if store.publisher.isPublishing {
                Button("Stop Publishing", role: .destructive) { store.publisher.stop() }
            } else {
                Button("Start Publishing") { Task { await store.startCameraPublishing() } }
                    .disabled(!store.isConnected || !store.canStartCamera)
            }

            Toggle("Publish Camera Pose", isOn: Bindable(store.publisher).isPosePublishingEnabled)
            if store.publisher.isPublishing && store.publisher.isPosePublishingEnabled && !store.isPoseMapMatched {
                Text("The phone and Hub must use the same field map to send camera pose.")
                    .font(.footnote)
                    .foregroundStyle(.secondary)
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
                LabeledContent("Frame Sequence", value: "\(store.publisher.stats.lastSequence)")
                LabeledContent("Frames Uploaded", value: "\(store.publisher.stats.uploadedFrames)")
                LabeledContent("Frames Dropped", value: "\(store.publisher.stats.droppedFrames)")
                LabeledContent("Frames Failed", value: "\(store.publisher.stats.failedFrames)")

                if let dims = store.publisher.stats.lastFrameDimensions,
                   let bytes = store.publisher.stats.lastFrameBytes
                {
                    let kb = Double(bytes) / 1024.0
                    LabeledContent("Last Frame", value: String(format: "%@ · %.0f KiB", dims, kb))
                }
            }

            if store.publisher.isPosePublishingEnabled || store.publisher.stats.lastPoseSequence > 0 {
                LabeledContent("Pose Sequence", value: "\(store.publisher.stats.lastPoseSequence)")
                LabeledContent("Poses Uploaded", value: "\(store.publisher.stats.uploadedPoses)")
                LabeledContent("Poses Dropped", value: "\(store.publisher.stats.droppedPoses)")
                LabeledContent("Poses Failed", value: "\(store.publisher.stats.failedPoses)")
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

            if let poseError = store.publisher.lastPoseErrorMessage {
                Label(poseError, systemImage: "location.slash.fill")
                    .font(.footnote)
                    .foregroundStyle(.orange)
            }
        } header: {
            Text("Field Camera")
        } footer: {
            Text(
                "Sends upright JPEGs (<= 1280 px, <= 1 MiB) sequentially at up to 5 fps with a fresh lowercased UUID per session. When enabled, valid camera poses are sent as read-only comparison data for their matching frame."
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

    @ViewBuilder
    private func liveSummary(_ frame: AnalyzedFieldImage) -> some View {
        if let pose = frame.analysis.pose {
            LabeledContent("Camera Position") {
                Text(String(format: "x %.2f, y %.2f, z %.2f m", pose.xM, pose.yM, pose.zM))
                    .font(.caption.monospaced())
            }
            LabeledContent("Reprojection RMSE") {
                Text(String(format: "%.2f px · %d points", pose.reprojectionRMSEPx, pose.pointCount))
                    .font(.caption.monospaced())
            }
        } else {
            LabeledContent("Camera Pose", value: "No fix")
            Text(frame.analysis.status.rawValue)
                .font(.footnote)
                .foregroundStyle(.secondary)
        }
    }
}
