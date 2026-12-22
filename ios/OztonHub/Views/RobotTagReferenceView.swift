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
            Text(status)
                .font(.subheadline)
                .foregroundStyle(.secondary)
            if store.detectRobotTags,
               let reference = store.liveFrame?.robotReference,
               reference.isFresh(at: now) {
                LabeledContent("Robot position", value: position(reference))
                LabeledContent("Robot heading", value: String(format: "%.1f°", reference.headingRad * 180 / .pi))
                LabeledContent("Reprojection RMS", value: String(format: "%.2f px", reference.reprojectionRMSEPx))
                LabeledContent("Geometry score", value: reference.confidence.formatted(.number.precision(.fractionLength(2))))
            }
            HStack {
                Button(store.robotTagMount == nil ? "Set up tag" : "Edit tag") { showingSetup = true }
                if store.robotTagMount != nil {
                    Button("Clear tag", role: .destructive) { store.clearRobotTagMount() }
                }
            }
            .buttonStyle(.bordered)
        }
        .sheet(isPresented: $showingSetup) {
            RobotTagSetupView(mount: store.robotTagMount, save: store.setRobotTagMount)
        }
    }

    private var status: String {
        guard store.detectRobotTags else {
            return "AprilTag scanning is off (standby). Enable to scan tag36h11 markers (200–255)."
        }
        guard let mount = store.robotTagMount else {
            return "Scanning tags 200–255 independently. Add a local tag mount to compute robot pose."
        }
        guard let frame = store.liveFrame, (0...0.5).contains(now.timeIntervalSince(frame.capturedAt)) else {
            return "Tag #\(mount.id) configured. Waiting for a fresh capture."
        }
        if frame.robotReference?.isFresh(at: now) == true {
            return "Composed from same-exposure GPS pose and tag #\(mount.id)."
        }
        if frame.analysis.pose == nil {
            return "Tag #\(mount.id) ready. Waiting for a valid GPS camera pose."
        }
        if frame.analysis.outlines.contains(where: { $0.kind == .robotTag && $0.id == mount.id }) {
            return "Tag #\(mount.id) detected, but its horizontal square fit failed."
        }
        return "Waiting for a unique tag #\(mount.id) in view."
    }

    private func position(_ reference: RobotReference) -> String {
        let units = store.selectedUnits
        return "\(units.formatLength(meters: reference.xM)), \(units.formatLength(meters: reference.yM))"
    }
}
