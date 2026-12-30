import SwiftUI

struct RobotViewer: View {
    @Environment(\.oztonPalette) private var palette
    @Environment(\.scenePhase) private var phase
    let store: CompanionStore
    var tags: [ChassisTagMount]
    var pose: [Double]?
    var job: String?
    var worker: Int?
    var session: UInt64?
    var points: [SIMD3<Float>] = []
    var onSample: ((FieldSnapshot) -> Void)?
    var onPick: ((SIMD3<Float>) -> Void)?
    @State private var renderer: MotionRenderer?
    @State private var fallback: UInt64?
    @State private var camera = RobotCamera()
    @State private var showOverlay = true
    @State private var follow = false
    @State private var expanded = false
    @State private var failed = false
    @State private var missed = false
    @State private var displayed: Display?
    @State private var requests: AsyncStream<RobotViewRequest>.Continuation?
    @State private var feedback: AsyncStream<ViewFeedback>.Continuation?
    @State private var latest: LiveMetadata?
    @State private var pick: RobotViewRequest?

    private struct Display {
        let frame: RobotFrame
        let image: UIImage
    }

    private var live: Bool { store.streaming && (job != nil || session != nil) }
    private var local: Bool { live && store.motion && revision != nil && fallback != revision }
    private var revision: UInt64? { phase == .active ? store.robotRevision : nil }
    private var request: RobotViewRequest? {
        guard let revision else { return nil }
        return RobotViewRequest(revision: revision, yaw: camera.yaw, pitch: camera.pitch,
                                zoom: camera.zoom, pose: live ? nil : pose, follow: follow, job: job, worker: worker, session: session)
    }

    var body: some View {
        VStack(spacing: 6) {
            HStack {
                Label(local ? "3D field · Metal" : live ? "3D field" : "Hub robot", systemImage: "cube").font(.subheadline.weight(.semibold))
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
            if pose != nil || job != nil || session != nil {
                Toggle("Follow robot", isOn: $follow)
            } else if !tags.isEmpty {
                Toggle("Tag overlay", isOn: $showOverlay)
            }
            if missed { Text("Tap a visible robot surface to try again.").font(.caption) }
        }
        .fullScreenCover(isPresented: $expanded) {
            NavigationStack {
                viewport.background(palette.bg.ignoresSafeArea())
                    .navigationTitle(live ? "3D field" : "Hub robot")
                    .navigationBarTitleDisplayMode(.inline)
                    .toolbar {
                        ToolbarItem(placement: .confirmationAction) {
                            Button("Done") { expanded = false }
                        }
                    }
            }
        }
        .task(id: local ? revision : nil) {
            renderer = nil
            guard local, let request else { return }
            do {
                try await MotionFeed.watch(store: store, request: request, install: { renderer = $0 },
                                           sample: { onSample?($0) })
            } catch is CancellationError { return }
            catch { if Task.isCancelled { return } }
            // A missing Metal pipeline, oversized model or interrupted geometry
            // installation can always resume via the authenticated image feed.
            if !Task.isCancelled { fallback = request.revision }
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
            if local {
                if let renderer {
                    MotionView(renderer: renderer, camera: camera, follow: follow)
                        .contentShape(Rectangle())
                        .modifier(CameraGestures(camera: $camera))
                        .accessibilityLabel("Live 3D field")
                } else {
                    ProgressView("Loading 3D field")
                }
            } else if failed && (live || job != nil) {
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
        .task(id: live && !local ? revision : nil) {
            if live && !local, let request { await streamFrames(request) }
        }
        .task(id: live ? nil : revision) { if !live { await watch() } }
        .task(id: job == nil ? nil : revision) {
            guard !live, job != nil, revision != nil else { return }
            while !Task.isCancelled {
                try? await Task.sleep(for: .milliseconds(250))
                if !Task.isCancelled, let request { requests?.yield(request) }
            }
        }
        .onChange(of: request) { _, view in
            if let view {
                if !live { requests?.yield(view) }
                else if !local, let latest { acknowledge(latest, view) }
            }
        }
    }

    private func acknowledge(_ info: LiveMetadata, _ view: RobotViewRequest) {
        feedback?.yield(ViewFeedback(stream: info.stream, sequence: info.sequence, view: view))
    }

    private func streamFrames(_ initial: RobotViewRequest) async {
        let (updates, output) = AsyncStream.makeStream(of: ViewFeedback.self, bufferingPolicy: .bufferingNewest(1))
        feedback = output
        let sender = Task {
            for await update in updates {
                try? await store.sendFeedback(update)
            }
        }
        defer {
            output.finish()
            sender.cancel()
        }
        while !Task.isCancelled {
            do {
                let packets = try await store.liveFrames(request ?? initial)
                for try await packet in packets {
                    try Task.checkCancellation()
                    let info = try JSONDecoder().decode(LiveMetadata.self, from: packet.metadata)
                    guard info.projection.count == 16, info.projection.allSatisfy(\.isFinite),
                          let image = UIImage(data: packet.image),
                          let decoded = await image.byPreparingForDisplay() else { throw CompanionError.invalidResponse }
                    try Task.checkCancellation()
                    guard let view = request, view.revision == initial.revision else { return }
                    latest = info
                    acknowledge(info, view)
                    let frame = RobotFrame(view: view, jpeg: packet.image, projection: info.projection)
                    displayed = Display(frame: frame, image: decoded)
                    failed = false
                    onSample?(info.frame)
                }
            } catch is CancellationError { return }
            catch { if Task.isCancelled { return } }
            if Task.isCancelled { return }
            failed = true
            try? await Task.sleep(for: .milliseconds(350))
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
