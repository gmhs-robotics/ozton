import SwiftUI

struct RobotTagSetupView: View {
    @Environment(\.dismiss) private var dismiss
    @State private var id: UInt32
    @State private var size: Double?
    @State private var height: Double?
    @State private var right: Double?
    @State private var forward: Double?
    @State private var yaw: Double?
    @State private var sideMount: Bool
    let store: CompanionStore
    let original: ChassisTagMount?

    init(store: CompanionStore, original: ChassisTagMount?, draft: ChassisTagMount) {
        self.store = store
        self.original = original
        _id = State(initialValue: draft.id)
        _size = State(initialValue: draft.sizeM * 1000)
        _height = State(initialValue: draft.heightM * 1000)
        _right = State(initialValue: draft.rightM * 1000)
        _forward = State(initialValue: draft.forwardM * 1000)
        _yaw = State(initialValue: draft.topYawRad * 180 / .pi)
        _sideMount = State(initialValue: draft.sideMount == true)
    }

    private var otherTags: [ChassisTagMount] {
        store.localTags.filter { $0.id != original?.id }
    }

    var body: some View {
        NavigationStack {
            OztonList {
                Section {
                    if store.robotRevision != nil {
                        RobotViewer(store: store, tags: otherTags + (mount.map { [$0] } ?? []), onPick: { hit in
                            right = Double(hit.x) * 1000
                            forward = -Double(hit.z) * 1000
                            height = Double(hit.y) * 1000
                        })
                    }
                    Picker("Tag ID", selection: $id) {
                        ForEach(Array(RobotTagFamily.robotIDRange), id: \.self) { number in
                            if !otherTags.contains(where: { $0.id == number }) {
                                Text("#\(number)").tag(number)
                            }
                        }
                    }
                    decimal("Black edge (mm)", value: $size)
                    Menu("Standard sizes") {
                        Button("2.5 in") { size = 63.5 }
                        Button("3 in") { size = 76.2 }
                        Button("4 in") { size = 101.6 }
                        Button("100 mm") { size = 100 }
                    }
                    decimal("Height (mm)", value: $height)
                } header: {
                    Text("tag36h11")
                } footer: {
                    Text("When paired, tap the robot to move the tag. Verify the black edge and height above the floor on the real robot before scanning.")
                }
                Section {
                    decimal("Right (mm)", value: $right)
                    decimal("Forward (mm)", value: $forward)
                    Toggle("Vertical side mount", isOn: $sideMount)
                    decimal(sideMount ? "Side yaw (°)" : "Top yaw (°)", value: $yaw)
                    HStack {
                        Button("Left 90°", systemImage: "rotate.left") { yaw = (yaw ?? 0) + 90 }
                        Spacer()
                        Button("Right 90°", systemImage: "rotate.right") { yaw = (yaw ?? 0) - 90 }
                    }
                    .buttonStyle(.borderless)
                    if mount == nil {
                        Text("Enter all measurements with a positive edge and height.").foregroundStyle(.red)
                    }
                } header: {
                    Text("From the chassis origin")
                } footer: {
                    Text(sideMount
                        ? "Keep the printed top pointing up. Use +90° for the right side or −90° for the left."
                        : "The printed top faces forward at 0° and turns left with positive yaw.")
                }
            }
            .scrollDismissesKeyboard(.interactively)
            .navigationTitle(original == nil ? "Add AprilTag" : "Edit AprilTag")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Cancel") { dismiss() }
                }
                ToolbarItem(placement: .confirmationAction) {
                    Button("Save") {
                        guard let mount else { return }
                        store.updateLocalTags((otherTags + [mount]).sorted { $0.id < $1.id })
                        dismiss()
                    }
                    .disabled(mount == nil)
                }
            }
        }
    }

    private func decimal(_ title: String, value: Binding<Double?>) -> some View {
        LabeledContent(title) {
            TextField("Required", value: value, format: .number.precision(.fractionLength(0...3)))
                .keyboardType(.numbersAndPunctuation)
                .multilineTextAlignment(.trailing)
                .accessibilityLabel(title)
        }
    }

    private var mount: ChassisTagMount? {
        guard let size, let height, let right, let forward, let yaw else { return nil }
        let tag = ChassisTagMount(
            id: id, sizeM: size / 1000, heightM: height / 1000,
            rightM: right / 1000, forwardM: forward / 1000,
            topYawRad: yaw.truncatingRemainder(dividingBy: 360) * .pi / 180,
            sideMount: sideMount ? true : nil
        )
        return tag.isValid ? tag : nil
    }
}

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
