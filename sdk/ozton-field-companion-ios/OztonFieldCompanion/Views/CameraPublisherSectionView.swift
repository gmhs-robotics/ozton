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

            Toggle(
                "Publish Optical GPS Pose",
                isOn: Bindable(store.publisher).isPosePublishingEnabled
            )

            liveGpsSummary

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
            Text("Camera Publisher (Opt-In)")
        } footer: {
            Text(
                "Sends upright JPEGs (<= 1280 px, <= 1 MiB) sequentially at up to 5 fps with a fresh lowercased UUID per session. When enabled, calibrated optical GPS poses are sent separately as read-only comparison data; uncalibrated, ambiguous, invalid, or stale observations are never transmitted."
            )
        }
    }

    @ViewBuilder
    private var liveGpsSummary: some View {
        let stale = store.isLivePoseStale
        if let outcome = store.liveLocalizationOutcome {
            LabeledContent("Optical GPS") {
                Text(stale && outcome.poseEstimate != nil ? "Stale" : outcome.statusLabel)
                    .font(.caption.weight(.semibold))
                    .foregroundStyle(gpsTint(for: outcome, stale: stale))
            }

            if let pose = outcome.poseEstimate {
                LabeledContent("Position (m)") {
                    Text(String(format: "x %.2f, y %.2f, z %.2f", pose.xM, pose.yM, pose.zM))
                        .font(.caption.monospaced())
                }
                LabeledContent("Heading") {
                    Text(String(format: "%.1f° (%.2f rad)", pose.headingDeg, pose.headingRad))
                        .font(.caption.monospaced())
                }
                LabeledContent("Reprojection RMSE") {
                    Text(String(format: "%.2f px · %d pts", pose.reprojectionRMSEPx, pose.pointCount))
                        .font(.caption.monospaced())
                }
            }
            if !outcome.detectedStrips.isEmpty {
                LabeledContent("Strips") {
                    Text(
                        outcome.detectedStrips
                            .map { "#\($0.match.stripID) c\($0.match.startColumn)–\($0.endColumnExclusive - 1)" }
                            .joined(separator: ", ")
                    )
                    .font(.caption.monospaced())
                }
            }
            LabeledContent("Camera Intrinsics", value: store.liveIntrinsicsAvailable ? "Available" : "Unavailable")
        }
    }

    private func gpsTint(for outcome: OpticalLocalizationOutcome, stale: Bool) -> Color {
        if stale && outcome.poseEstimate != nil { return .orange }
        switch outcome {
        case .localized: return .green
        case .recognizedUncalibrated, .ambiguous: return .orange
        case .invalid: return .red
        case .noStripDetected: return .secondary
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
