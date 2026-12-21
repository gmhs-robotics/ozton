import SwiftUI

/// Explicit live data transmission controls gated by an active Hub connection.
struct CameraPublisherSectionView: View {
    @Bindable var store: CompanionStore

    var body: some View {
        Section {
            HStack {
                Text("Transmission")
                Spacer()
                Text(store.publisher.isPublishing ? "Streaming" : "Not Streaming")
                    .font(.caption.weight(.semibold))
                    .foregroundStyle(store.publisher.isPublishing ? .red : .secondary)
            }

            if !store.isConnected {
                Text("Connect to your desktop Ozton Hub above to enable live streaming. Local Field Scanner works offline without connecting.")
                    .font(.footnote)
                    .foregroundStyle(.secondary)
            }

            if store.publisher.isPublishing {
                Button("Stop Live Streaming", role: .destructive) {
                    store.stopStreamingToHub()
                }
            } else {
                Button("Start Live Streaming to Hub") {
                    Task { await store.startCameraPublishing() }
                }
                .disabled(!store.isConnected || !store.canStartCamera)
            }

            Toggle("Include Calibrated Pose", isOn: Bindable(store.publisher).isPosePublishingEnabled)
                .disabled(!store.isConnected)

            if store.publisher.isPublishing && store.publisher.isPosePublishingEnabled && !store.isPoseMapMatched {
                Text("Phone and Hub field maps must match to send calibrated camera pose.")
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
                LabeledContent("Frames Uploaded", value: "\(store.publisher.stats.uploadedFrames)")
                LabeledContent("Frames Dropped", value: "\(store.publisher.stats.droppedFrames)")
                LabeledContent("Frames Failed", value: "\(store.publisher.stats.failedFrames)")
                if let dims = store.publisher.stats.lastFrameDimensions,
                   let bytes = store.publisher.stats.lastFrameBytes {
                    let kb = Double(bytes) / 1024.0
                    LabeledContent("Last Frame", value: String(format: "%@ · %.0f KiB", dims, kb))
                }
            }

            if store.publisher.isPosePublishingEnabled || store.publisher.stats.lastPoseSequence > 0 {
                LabeledContent("Poses Uploaded", value: "\(store.publisher.stats.uploadedPoses)")
                LabeledContent("Poses Dropped", value: "\(store.publisher.stats.droppedPoses)")
                LabeledContent("Poses Failed", value: "\(store.publisher.stats.failedPoses)")
            }

            if let error = store.publisher.lastErrorMessage {
                Label(error, systemImage: "exclamationmark.triangle.fill")
                    .font(.footnote)
                    .foregroundStyle(.red)
            }

            if let poseError = store.publisher.lastPoseErrorMessage {
                Label(poseError, systemImage: "location.slash.fill")
                    .font(.footnote)
                    .foregroundStyle(.orange)
            }
        } header: {
            Text("Live Data Transmission")
        } footer: {
            Text("Nothing is transmitted unless connected to a Hub and streaming is explicitly started. Video uploads are capped at 1280 px, 1 MiB, and 5 fps independently of local 30 fps Metal scanning.")
        }
    }
}
