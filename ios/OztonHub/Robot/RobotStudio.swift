import SwiftUI
import simd
import UniformTypeIdentifiers

struct RobotStudio: View {
    @Environment(\.oztonUnits) private var units
    let store: CompanionStore
    @State private var editor: Editor?
    @State private var removing: ChassisTagMount?
    @State private var measuring = false
    @State private var points: [SIMD3<Float>] = []
    @State private var showHub = true

    private struct Editor: Identifiable {
        let id = UUID()
        let original: ChassisTagMount?
        let draft: ChassisTagMount
    }

    private var hub: Bool { showHub && store.isUsingHubSyncedRobotTags }
    private var tags: [ChassisTagMount] { hub ? store.syncedHubRobotTags : store.localTags }
    private var freeID: UInt32? {
        RobotTagFamily.robotIDRange.first { id in !store.localTags.contains { $0.id == id } }
    }

    var body: some View {
        OztonList {
            Section {
                if store.robotRevision != nil {
                    RobotViewer(store: store, tags: hub && store.paper ? [] : tags, points: points, onPick: { hit in
                        if measuring {
                            if points.count == 2 { points = [] }
                            points.append(hit)
                        } else if !hub {
                            add(at: hit)
                        }
                    })
                    Toggle(isOn: $measuring) { Label("Measure", systemImage: "ruler") }
                        .onChange(of: measuring) { points = [] }
                    if measuring { measurements }
                } else if store.isConnected {
                    Label("No 3D model available for this project.", systemImage: "cube")
                } else {
                    Button("Connect for 3D viewing", systemImage: "desktopcomputer") {
                        store.isHubSheetPresented = true
                    }
                }
                if store.isUsingHubSyncedRobotTags {
                    Picker("Mounts", selection: $showHub) {
                        Text("Hub project").tag(true)
                        Text("On device").tag(false)
                    }
                    .pickerStyle(.segmented)
                }
            } footer: {
                if store.robotRevision == nil {
                    Text("You can enter measured mounts and print tags without a model.")
                } else if measuring {
                    Text("Tap two points on the model. Measurements use the preview mesh. Verify on the robot.")
                } else {
                    Text(hub
                        ? "Drag to orbit and pinch to zoom. Copy a Hub mount to edit it locally. Field scan uses Hub mounts while connected."
                        : "Drag to orbit, pinch to zoom or tap a surface to add an up-facing tag. Arrows indicate the printed top. Check physical clearance.")
                }
            }
            Section {
                ForEach(tags, id: \.id) { tag in
                    HStack {
                        Image(uiImage: tag.markerImage()).resizable().frame(width: 56, height: 56)
                            .accessibilityHidden(true)
                        VStack(alignment: .leading, spacing: 4) {
                            Text("AprilTag #\(tag.id)").font(.headline)
                            Text("\(units.formatLength(meters: tag.sizeM)) edge · \(units.formatLength(meters: tag.heightM)) high")
                            Text("R \(units.formatLength(meters: tag.rightM)) · F \(units.formatLength(meters: tag.forwardM)) · \(tag.topYawRad * 180 / .pi, format: .number.precision(.fractionLength(1)))°")
                        }.font(.caption).monospacedDigit()
                        Spacer()
                        Menu {
                            if hub {
                                Button(store.localTags.contains { $0.id == tag.id } ? "Update local copy" : "Copy to device",
                                       systemImage: "doc.on.doc") {
                                    showHub = false
                                    editor = Editor(original: store.localTags.first { $0.id == tag.id }, draft: tag)
                                }
                            } else {
                                Button("Edit placement", systemImage: "pencil") {
                                    editor = Editor(original: tag, draft: tag)
                                }
                                Button("Remove", systemImage: "trash", role: .destructive) { removing = tag }
                            }
                        } label: {
                            Image(systemName: "ellipsis.circle").frame(width: 44, height: 44)
                        }
                        .accessibilityLabel("Actions for tag \(tag.id)")
                    }
                }
                if !hub {
                    Button("Add AprilTag", systemImage: "plus") { add(at: nil) }
                        .disabled(freeID == nil)
                }
                NavigationLink {
                    TagPrintView(store: store, preferHub: hub)
                } label: {
                    Label("Print or share tags", systemImage: "printer")
                }
                .disabled(tags.isEmpty)
                if !tags.isEmpty {
                    ShareLink(item: MountFile(robotTags: tags), preview: SharePreview("AprilTag mounts")) {
                        Label("Share mount coordinates", systemImage: "square.and.arrow.up")
                    }
                }
            } header: {
                Text(hub ? "Project mounts" : "Local mounts")
            } footer: {
                if !hub && store.isUsingHubSyncedRobotTags {
                    Text("The scanner uses the Hub project until you disconnect. Local edits stay on this device.")
                }
            }
        }
        .onChange(of: store.robotRevision) { points = [] }
        .navigationTitle("Robot & AprilTags")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar(.visible, for: .navigationBar)
        .sheet(item: $editor) { item in
            RobotTagSetupView(store: store, original: item.original, draft: item.draft)
        }
        .confirmationDialog("Remove local tag #\(removing?.id ?? 0)?", isPresented: Binding(
            get: { removing != nil }, set: { if !$0 { removing = nil } }
        ), titleVisibility: .visible, presenting: removing) { tag in
            Button("Remove", role: .destructive) { store.updateLocalTags(store.localTags.filter { $0 != tag }) }
        }
    }

    @ViewBuilder private var measurements: some View {
        if points.count == 2 {
            let distance = Double(simd_distance(points[0], points[1]))
            LabeledContent("Distance", value: units.formatLength(meters: distance))
        }
        if let point = points.last {
            LabeledContent("Right", value: units.formatLength(meters: Double(point.x)))
            LabeledContent("Forward", value: units.formatLength(meters: -Double(point.z)))
            LabeledContent("Height", value: units.formatLength(meters: Double(point.y)))
            Button("Clear points") { points = [] }
        }
    }

    private func add(at point: SIMD3<Float>?) {
        guard let freeID else { return }
        let tag = ChassisTagMount(
            id: freeID, sizeM: 0.1016, heightM: point.map { Double($0.y) } ?? 0.15,
            rightM: Double(point?.x ?? 0), forwardM: -Double(point?.z ?? 0), topYawRad: 0
        )
        editor = Editor(original: nil, draft: tag)
    }
}

private struct MountFile: Encodable, Transferable {
    let robotTags: [ChassisTagMount]

    enum CodingKeys: String, CodingKey { case robotTags = "robot_tags" }

    static var transferRepresentation: some TransferRepresentation {
        DataRepresentation(exportedContentType: .json) { mounts in
            let encoder = JSONEncoder()
            encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
            return try encoder.encode(mounts)
        }.suggestedFileName("robot-tags.json")
    }
}
