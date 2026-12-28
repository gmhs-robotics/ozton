import SwiftUI
import UIKit

struct DiagnosticsView: View {
    let store: CompanionStore

    var body: some View {
        OztonList {
            Section("Hub") {
                LabeledContent("Connection", value: store.connectionState.badgeTitle)
                if store.isConnected {
                    LabeledContent("Host", value: store.connectedHostDisplay)
                    if let version = store.schemaVersion {
                        LabeledContent("Protocol", value: "v\(version)")
                    }
                    if let date = store.lastStatusUpdatedAt {
                        LabeledContent("Last update") { Text(date, style: .time) }
                    }
                    LabeledContent("Open sessions", value: "\(store.sessions.count)")
                    LabeledContent("Running batches", value: "\(store.batches.filter { $0.state == "running" }.count)")
                } else if let message = store.statusErrorMessage {
                    Text(message)
                }
                Button("Connection settings") { store.isHubSheetPresented = true }
            }
            Section {
                LabeledContent("Live sharing", value: store.publisher.isPublishing ? "On" : "Off")
                let stats = store.publisher.stats
                if stats.lastPoseSequence > 0 || stats.failedPoses > 0 {
                    LabeledContent("Poses sent", value: "\(stats.uploadedPoses)")
                    LabeledContent("Poses dropped", value: "\(stats.droppedPoses)")
                    LabeledContent("Poses failed", value: "\(stats.failedPoses)")
                }
                if stats.lastSequence > 0 || stats.failedFrames > 0 {
                    LabeledContent("Previews sent", value: "\(stats.uploadedFrames)")
                    LabeledContent("Previews dropped", value: "\(stats.droppedFrames)")
                    LabeledContent("Previews failed", value: "\(stats.failedFrames)")
                }
            } header: {
                Text("Scanner")
            } footer: {
                Text("While connected, Ozton sends scanner events and performance summaries to Hub. Start live sharing in Field scan to send poses. Camera previews are off by default.")
            }
            Section("About") {
                LabeledContent("Ozton", value: version)
                LabeledContent("iOS", value: UIDevice.current.systemVersion)
                LabeledContent("Field map", value: "\(store.fieldGeometry.id) · v\(store.fieldGeometry.revision)")
                LabeledContent("AprilTag family", value: RobotTagFamily.name)
            }
        }
        .navigationTitle("Diagnostics")
        .navigationBarTitleDisplayMode(.inline)
    }

    private var version: String {
        let info = Bundle.main.infoDictionary
        let release = info?["CFBundleShortVersionString"] as? String ?? "—"
        let build = info?["CFBundleVersion"] as? String ?? "—"
        return "\(release) (\(build))"
    }
}
