import SwiftUI

struct RobotViewer: View {
    @Environment(\.oztonPalette) private var palette
    @Environment(\.scenePhase) private var phase
    let store: CompanionStore
    var tags: [ChassisTagMount]
    var pose: [Double]?
    var job: String?
    var worker: Int?
    var points: [SIMD3<Float>] = []
    var onPick: ((SIMD3<Float>) -> Void)?
    @State private var camera = RobotCamera()
    @State private var showOverlay = true
    @State private var follow = false
    @State private var expanded = false
    @State private var failed = false
    @State private var missed = false
    @State private var displayed: Display?
    @State private var requests: AsyncStream<RobotViewRequest>.Continuation?
    @State private var pick: RobotViewRequest?

    private struct Display {
        let frame: RobotFrame
        let image: UIImage
    }

    private var revision: UInt64? { phase == .active ? store.robotRevision : nil }
    private var request: RobotViewRequest? {
        guard let revision else { return nil }
        return RobotViewRequest(revision: revision, yaw: camera.yaw, pitch: camera.pitch,
                                zoom: camera.zoom, pose: pose, follow: follow, job: job, worker: worker)
    }

    var body: some View {
        VStack(spacing: 6) {
            HStack {
                Label("Hub robot", systemImage: "cube").font(.subheadline.weight(.semibold))
                Spacer()
                Menu {
                    ForEach(RobotCamera.Preset.allCases, id: \.self) { preset in
                        Button(preset.rawValue) { camera.reset(preset) }
                    }
                } label: {
                    Label("View", systemImage: "view.3d").frame(minHeight: 44)
                }
                Button("Reset view", systemImage: "arrow.counterclockwise") { camera.reset(.perspective) }
                    .labelStyle(.iconOnly)
                    .frame(minWidth: 44, minHeight: 44)
            }
            .buttonStyle(.borderless)
            Group {
                if expanded {
                    Color.clear.aspectRatio(1, contentMode: .fit)
                } else {
                    viewport
                }
            }
            .clipShape(.rect(cornerRadius: 14))
            .overlay(alignment: .bottomTrailing) {
                Button("Full screen", systemImage: "arrow.up.left.and.arrow.down.right") { expanded = true }
                    .labelStyle(.iconOnly)
                    .buttonStyle(.borderless)
                    .frame(width: 44, height: 44)
                    .background(.regularMaterial, in: Circle())
                    .padding(8)
            }
            if pose != nil || job != nil {
                Toggle("Follow robot", isOn: $follow)
            } else if !tags.isEmpty {
                Toggle("Tag overlay", isOn: $showOverlay)
            }
            if missed { Text("Tap a visible robot surface to try again.").font(.caption) }
        }
        .fullScreenCover(isPresented: $expanded) {
            NavigationStack {
                viewport.background(palette.bg.ignoresSafeArea())
                    .navigationTitle("Hub robot")
                    .navigationBarTitleDisplayMode(.inline)
                    .toolbar {
                        ToolbarItem(placement: .confirmationAction) {
                            Button("Done") { expanded = false }
                        }
                    }
            }
        }
        .task(id: pick) {
            guard let pick else { return }
            defer { self.pick = nil }
            do {
                if case .point(let hit) = try await store.robotView(pick) {
                    missed = hit == nil
                    if let hit { onPick?(hit) }
                }
            } catch {
                if !Task.isCancelled { missed = true }
            }
        }
    }

    private var viewport: some View {
        ZStack {
            Rectangle().fill(palette.bg)
            if failed && job != nil {
                ProgressView("Waiting for a live frame")
            } else if failed {
                Button("Retry robot view", systemImage: "arrow.clockwise") {
                    if let request { requests?.yield(request) }
                }.buttonStyle(.bordered)
            } else if let displayed, displayed.frame.view.revision == revision {
                RobotViewport(camera: $camera, frame: displayed.frame, image: displayed.image,
                              tags: showOverlay ? tags : [], points: points,
                              pick: expanded || onPick == nil ? nil : { value in
                                  if pick == nil { pick = value }
                              })
            } else {
                ProgressView("Loading robot")
            }
        }
        .aspectRatio(1, contentMode: .fit)
        // The visible viewport owns the stream, including when the sheet covers the list.
        .task(id: revision) { await watch() }
        .task(id: job == nil ? nil : revision) {
            guard job != nil, revision != nil else { return }
            while !Task.isCancelled {
                try? await Task.sleep(for: .milliseconds(250))
                if !Task.isCancelled, let request { requests?.yield(request) }
            }
        }
        .onChange(of: request) { _, view in
            if let view { requests?.yield(view) }
        }
    }

    // Finish the in-flight frame and coalesce all newer camera/pose changes into one request.
    private func watch() async {
        guard let request else {
            displayed = nil
            return
        }
        let (stream, continuation) = AsyncStream.makeStream(of: RobotViewRequest.self,
                                                             bufferingPolicy: .bufferingNewest(1))
        requests = continuation
        defer { continuation.finish() }
        continuation.yield(request)
        for await view in stream {
            do {
                guard case .frame(let frame) = try await store.robotView(view),
                      let image = UIImage(data: frame.jpeg) else { throw CompanionError.invalidResponse }
                try Task.checkCancellation()
                displayed = Display(frame: frame, image: image)
                failed = false
            } catch {
                if Task.isCancelled { return }
                failed = true
            }
        }
    }
}
