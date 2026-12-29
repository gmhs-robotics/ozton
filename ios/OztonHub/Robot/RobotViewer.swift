import SwiftUI

struct RobotViewer: View {
    @Environment(\.oztonPalette) private var palette
    let store: CompanionStore
    var tags: [ChassisTagMount]
    var pose: [Double]?
    var points: [SIMD3<Float>] = []
    var onPick: ((SIMD3<Float>) -> Void)?
    @State private var example: RobotMesh?
    @State private var camera = RobotCamera(preset: .perspective)
    @State private var showOverlay = true
    @State private var follow = false
    @State private var expanded = false
    @State private var failed = false
    @State private var retry = 0

    private var revision: UInt64? { store.isConnected ? store.robotRevision : nil }
    private var mesh: RobotMesh? { revision == nil ? example : store.robotMesh }

    var body: some View {
        VStack(spacing: 4) {
            HStack {
                Label(revision == nil ? "28002A · Example" : "Hub robot", systemImage: "cube")
                    .font(.subheadline.weight(.semibold))
                Spacer()
                Menu {
                    ForEach(RobotCamera.Preset.allCases, id: \.self) { preset in
                        Button(preset.rawValue) { camera = RobotCamera(preset: preset) }
                    }
                } label: {
                    Label("View", systemImage: "view.3d").frame(minHeight: 44)
                }
                Button("Reset view", systemImage: "arrow.counterclockwise") {
                    camera = RobotCamera(preset: .perspective)
                }
                .labelStyle(.iconOnly)
                .frame(minWidth: 44, minHeight: 44)
            }
            .buttonStyle(.borderless)
            ZStack {
                RoundedRectangle(cornerRadius: 14).fill(palette.bg)
                if let mesh {
                    viewport(mesh)
                        .clipShape(.rect(cornerRadius: 14))
                        .overlay(alignment: .bottomTrailing) {
                            Button("Full screen", systemImage: "arrow.up.left.and.arrow.down.right") {
                                expanded = true
                            }
                            .labelStyle(.iconOnly)
                            .buttonStyle(.borderless)
                            .frame(width: 44, height: 44)
                            .background(.regularMaterial, in: Circle())
                            .padding(8)
                        }
                } else if failed {
                    VStack {
                        Text("Couldn’t load the robot.").font(.headline)
                        Text("Check the project in Hub. Models must fit in 32 MB.")
                            .font(.footnote).foregroundStyle(.secondary)
                        Button("Try again") { retry += 1 }.buttonStyle(.bordered)
                    }
                } else {
                    ProgressView("Loading robot")
                }
            }
            .aspectRatio(1, contentMode: .fit)
            if pose != nil {
                Toggle("Follow robot", isOn: $follow)
            }
            if pose == nil && !tags.isEmpty {
                Toggle(isOn: $showOverlay) {
                    VStack(alignment: .leading) {
                        Text("Tag overlay")
                        Text(showOverlay ? "Shows tags through parts. Arrows mark printed tops." : "Check for parts blocking the tags.")
                            .font(.caption).foregroundStyle(.secondary)
                    }
                }
                .padding(.vertical, 6)
            }
            if revision == nil {
                Text("Sample geometry. Open Robot in a paired Hub project to see your own CAD.")
                    .font(.caption).foregroundStyle(.secondary)
            }
        }
        .fullScreenCover(isPresented: $expanded) {
            NavigationStack {
                ZStack {
                    palette.bg.ignoresSafeArea()
                    if let mesh { viewport(mesh, inspectOnly: true) }
                }
                .navigationTitle(revision == nil ? "28002A · Example" : "Hub robot")
                .navigationBarTitleDisplayMode(.inline)
                .toolbar {
                    ToolbarItem(placement: .confirmationAction) {
                        Button("Done") { expanded = false }
                    }
                }
            }
        }
        .task(id: Load(revision: revision, retry: retry)) {
            failed = false
            do {
                if revision != nil {
                    try await store.loadRobot()
                } else if example == nil {
                    example = try await RobotMesh.example()
                }
            } catch {
                if !Task.isCancelled { failed = true }
            }
        }
    }

    private func viewport(_ mesh: RobotMesh, inspectOnly: Bool = false) -> some View {
        RobotViewport(mesh: mesh, tags: tags, pose: pose, accent: palette.accent,
                      camera: camera, points: points, follow: follow,
                      overlay: pose == nil && showOverlay, onPick: inspectOnly ? nil : onPick)
            .id(mesh.id)
            .accessibilityLabel("3D robot, \(tags.count) mounted tags")
    }

    private struct Load: Equatable {
        let revision: UInt64?
        let retry: Int
    }
}
