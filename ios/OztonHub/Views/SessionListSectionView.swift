import SwiftUI

struct SessionListSectionView: View {
    let store: CompanionStore

    var body: some View {
        Section {
            if !store.isConnected || store.sessions.isEmpty {
                ContentUnavailableView(
                    "No sessions", systemImage: "tray",
                    description: Text("Simulations, USB sessions and replays appear here when available.")
                )
            } else {
                ForEach(store.sessions) { session in
                    if session.kind == .simulation || session.kind == .replay || session.kind == .usb || (session.kind == .camera && store.streaming) {
                        NavigationLink {
                            WatchSession(store: store, session: session)
                        } label: {
                            Label(session.title, systemImage: session.kind == .replay ? "play.rectangle" : "scope")
                        }
                    } else {
                        LabeledContent(session.title, value: session.kind.displayLabel)
                    }
                }
            }
        } header: {
            Text("Hub sessions")
        }
    }
}

private struct WatchSession: View {
    let store: CompanionStore
    let session: HubSession
    @Environment(\.scenePhase) private var phase
    @State private var frame: FieldSnapshot?
    @State private var failed = false

    private var watching: Bool {
        phase == .active && store.isConnected && store.sessions.contains { $0.id == session.id && $0.kind == session.kind }
    }

    var body: some View {
        OztonList {
            if !watching {
                ContentUnavailableView("Session unavailable", systemImage: "network.slash")
            } else {
                if store.streaming, store.robotRevision != nil {
                    RobotViewer(store: store, tags: [], session: session.id, onSample: { frame = $0 })
                } else if store.robotRevision == nil {
                    Label("No 3D model available", systemImage: "cube")
                }
                if let frame {
                    if session.kind == .replay && frame.duration > 0 {
                        ReplayTransport(store: store, id: session.id, frame: frame)
                    }
                    if let source = frame.source { LabeledContent("Source", value: source) }
                    if session.kind == .camera && frame.pose == nil {
                        Label("Waiting for a tracked robot", systemImage: "scope")
                    }
                    if session.kind != .camera {
                        LabeledContent("Time") {
                            Text("\(frame.seconds, format: .number.precision(.fractionLength(2))) s").monospacedDigit()
                        }
                    }
                    if let pose = frame.pose {
                        RobotPosition(store: store, pose: pose, showModel: !store.streaming)
                    }
                } else if failed {
                    Label("Waiting for telemetry", systemImage: "antenna.radiowaves.left.and.right")
                } else {
                    ProgressView("Loading session")
                }
            }
        }
        .navigationTitle(session.title)
        .navigationBarTitleDisplayMode(.inline)
        .task(id: watching && (!store.streaming || store.robotRevision == nil)) {
            guard watching, !store.streaming || store.robotRevision == nil else { return }
            while !Task.isCancelled {
                do {
                    let sample: FieldSnapshot = try await store.monitor("sessions/\(session.id)")
                    try Task.checkCancellation()
                    frame = sample
                    failed = false
                } catch {
                    if Task.isCancelled { return }
                    failed = true
                }
                try? await Task.sleep(for: failed ? .seconds(1) : .milliseconds(200))
            }
        }
    }
}

struct RobotPosition: View {
    @Environment(\.oztonUnits) private var units
    let store: CompanionStore
    let pose: [Double]
    var showModel = true

    var body: some View {
        if pose.count == 3 {
            if showModel, store.robotRevision != nil {
                RobotViewer(store: store, tags: store.activeRobotTagMounts, pose: pose)
            }
            LabeledContent("X", value: units.formatLength(meters: pose[0]))
            LabeledContent("Y", value: units.formatLength(meters: pose[1]))
            LabeledContent("Heading", value: "\((pose[2] * 180 / .pi).formatted(.number.precision(.fractionLength(1))))°")
        }
    }
}

private struct ReplayTransport: View {
    let store: CompanionStore
    let id: UInt64
    let frame: FieldSnapshot
    @State private var seeking: Double?
    @State private var sending = false
    @State private var failed = false

    var body: some View {
        let playing = store.sessions.first { $0.id == id }?.playing == true
        let time = min(max(frame.seconds, 0), frame.duration)
        if store.controls {
            Section("Replay") {
                Slider(value: Binding(get: { seeking ?? time }, set: { seeking = $0 }),
                       in: 0...frame.duration, onEditingChanged: { editing in
                    if !editing, let target = seeking {
                        send(FieldControl(action: .seek, session: id, seconds: target))
                        seeking = nil
                    }
                }).accessibilityLabel("Replay time")
                HStack {
                    Button("Previous sample", systemImage: "backward.end.fill") {
                        send(FieldControl(action: .step, session: id, forward: false))
                    }
                    Spacer()
                    Button(playing ? "Pause" : "Play", systemImage: playing ? "pause.fill" : "play.fill") {
                        send(FieldControl(action: playing ? .pause : .play, session: id))
                    }
                    Spacer()
                    Button("Next sample", systemImage: "forward.end.fill") {
                        send(FieldControl(action: .step, session: id, forward: true))
                    }
                }
                .labelStyle(.iconOnly).buttonStyle(.bordered).controlSize(.large)
                if failed { Text("Replay change wasn’t confirmed.") }
            }.disabled(sending)
        } else {
            ProgressView(value: time, total: frame.duration).accessibilityLabel("Replay progress")
        }
    }

    private func send(_ command: FieldControl) {
        sending = true
        Task {
            defer { sending = false }
            do {
                try await store.control(command)
                failed = false
            } catch { failed = true }
        }
    }
}
