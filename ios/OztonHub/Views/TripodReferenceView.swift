import SwiftUI

struct TripodReferenceView: View {
    let store: CompanionStore
    let now: Date
    @State private var showingSetup = false

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            Text("Tripod robot reference")
                .font(.headline)
            Text(status)
                .font(.subheadline)
                .foregroundStyle(.secondary)
            if let reference = store.tripodState.reference, reference.isFresh(at: now) {
                LabeledContent("Robot position", value: position(reference))
                LabeledContent("Robot heading", value: String(format: "%.1f°", reference.headingRad * 180 / .pi))
                LabeledContent("Reprojection RMS", value: String(format: "%.2f px", reference.reprojectionRMSEPx))
                LabeledContent("Geometry score", value: reference.confidence.formatted(.number.precision(.fractionLength(2))))
            }
            if let tag = store.projectTag, store.isConnected {
                if store.usesProjectTag {
                    LabeledContent("Project tag", value: String(tag.id))
                } else {
                    Button("Use project tag \(tag.id)", action: store.useProjectTag)
                        .buttonStyle(.bordered)
                }
            }
            HStack {
                Button(store.tripodMount == nil ? "Set up tag" : "Edit tag") { showingSetup = true }
                switch store.tripodState {
                case .inactive, .invalidated:
                    Button("Lock tripod") { store.lockTripod() }
                        .disabled(store.tripodMount == nil || !store.isPreviewing)
                case .acquiring, .unverified, .verified:
                    Button("Unlock tripod") { store.invalidateTripod() }
                }
            }
            .buttonStyle(.bordered)
        }
        .sheet(isPresented: $showingSetup) {
            TripodSetupView(mount: store.tripodMount, save: store.setTripodMount)
        }
    }

    private var status: String {
        switch store.tripodState {
        case .inactive:
            "Keep the camera fixed with two GPS walls in view."
        case .acquiring:
            "Keep the camera still while GPS verifies the mount."
        case .unverified:
            "Mount verification unavailable. Robot reference paused."
        case .invalidated:
            "Camera setup changed. Lock the tripod again."
        case .verified(_, let fit):
            if fit?.isFresh(at: now) == true { "Tripod locked" }
            else if let frame = store.liveFrame, (0...0.5).contains(now.timeIntervalSince(frame.capturedAt)) {
                if frame.analysis.outlines.contains(where: { $0.kind == .robotTag && $0.id == store.tripodMount?.id }) {
                    "Tripod locked. The tag geometry could not be verified."
                } else {
                    "Tripod locked. Waiting for the chassis tag."
                }
            } else {
                "Waiting for a fresh capture."
            }
        }
    }

    private func position(_ reference: RobotReference) -> String {
        let units = store.selectedUnits
        return "\(units.formatLength(meters: reference.xM)), \(units.formatLength(meters: reference.yM))"
    }
}
