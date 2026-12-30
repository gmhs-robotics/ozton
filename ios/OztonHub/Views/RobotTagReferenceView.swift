import SwiftUI

struct RobotTagReferenceView: View {
    let store: CompanionStore
    let now: Date
    @State private var showingSetup = false

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Text("Robot tag pose")
                    .font(.headline)
                Spacer()
                if store.isTripodTrackingLocked {
                    Label("Locked", systemImage: "lock.fill")
                        .font(.caption.weight(.semibold))
                        .foregroundStyle(.secondary)
                        .accessibilityLabel("Robot AprilTag scanning active with locked GPS pose")
                } else {
                    Toggle(
                        "Scan tags",
                        isOn: Binding(
                            get: { store.detectRobotTags },
                            set: { store.detectRobotTags = $0 }
                        )
                    )
                    .labelsHidden()
                    .accessibilityLabel("Scan robot AprilTags")
                }
            }
            Text(status)
                .font(.subheadline)
                .foregroundStyle(.secondary)
            if store.effectiveDetectRobotTags,
               let reference = store.liveFrame?.robotReference,
               reference.isFresh(at: now) {
                LabeledContent("Matched tag", value: "#\(reference.tagID)")
                LabeledContent("Robot position", value: position(reference))
                LabeledContent("Robot heading", value: String(format: "%.1f°", reference.headingRad * 180 / .pi))
                LabeledContent("Reprojection RMS", value: String(format: "%.2f px", reference.reprojectionRMSEPx))
                LabeledContent("Geometry score", value: reference.confidence.formatted(.number.precision(.fractionLength(2))))
            }
            Button("Robot & AprilTags") { showingSetup = true }
                .buttonStyle(.bordered)
        }
        .sheet(isPresented: $showingSetup) {
            NavigationStack {
                RobotStudio(store: store)
                    .toolbar {
                        ToolbarItem(placement: .confirmationAction) {
                            Button("Done") { showingSetup = false }
                        }
                    }
            }
        }
    }

    private var status: String {
        if store.isTripodCalibrating {
            return "Paused during one-time GPS calibration. Switches on automatically once locked."
        }
        guard store.effectiveDetectRobotTags else {
            if store.isUsingHubSyncedRobotTags {
                let ids = store.syncedHubRobotTags.map { "#\($0.id)" }.joined(separator: ", ")
                return "Synced from Hub (\(ids)). Enable scanning to match robot pose."
            }
            return "AprilTag scanning is off (standby). Enable to scan tag36h11 markers (200–255)."
        }
        let mounts = store.activeRobotTagMounts
        guard !mounts.isEmpty else {
            return store.isTripodTrackingLocked
                ? "Locked GPS pose active. Scanning tags 200–255 independently. Place tags in Hub or add a local mount to compute robot pose."
                : "Scanning tags 200–255 independently. Place tags in Hub or add a local mount to compute robot pose."
        }
        let idsLabel = mounts.map { "#\($0.id)" }.joined(separator: ", ")
        let sourceLabel = store.isUsingHubSyncedRobotTags ? "Hub-synced" : "Local"
        let poseSource = store.isTripodTrackingLocked ? "locked GPS pose" : "GPS pose"
        guard let frame = store.liveFrame, (0...0.5).contains(now.timeIntervalSince(frame.capturedAt)) else {
            return "\(sourceLabel) tag\(mounts.count == 1 ? "" : "s") \(idsLabel) ready. Waiting for a fresh capture."
        }
        if let reference = frame.robotReference, reference.isFresh(at: now) {
            return "Composed from same-exposure \(poseSource) and \(sourceLabel.lowercased()) tag #\(reference.tagID)."
        }
        if frame.analysis.pose == nil {
            return store.isTripodTrackingLocked
                ? "Locked GPS pose active. Waiting for valid camera intrinsics."
                : "\(sourceLabel) \(idsLabel) ready. Waiting for a valid GPS camera pose."
        }
        let configuredIDs = Set(mounts.map(\.id))
        if frame.analysis.outlines.contains(where: { $0.kind == .robotTag && configuredIDs.contains($0.id) }) {
            return "Configured tag detected, but its square fit failed."
        }
        return "Waiting for a unique configured tag (\(idsLabel)) in view."
    }

    private func position(_ reference: RobotReference) -> String {
        let units = store.selectedUnits
        return "\(units.formatLength(meters: reference.xM)), \(units.formatLength(meters: reference.yM))"
    }
}
