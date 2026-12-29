import SwiftUI

struct SessionListSectionView: View {
    let store: CompanionStore

    var body: some View {
        Section {
            if !store.isConnected || store.sessions.isEmpty {
                ContentUnavailableView(
                    "No sessions", systemImage: "tray",
                    description: Text("Connect to Hub and open a simulation or replay in Field.")
                )
            } else {
                ForEach(store.sessions) { session in
                    if session.kind == .simulation || session.kind == .replay || session.kind == .usb {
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
        } footer: {
            Text("The field view follows playback on the desktop.")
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
        phase == .active && store.isConnected && store.sessions.contains(session)
    }

    var body: some View {
        OztonList {
            if !watching || failed {
                ContentUnavailableView("Session unavailable", systemImage: "network.slash")
            } else if let frame {
                if let pose = frame.pose {
                    RobotPosition(store: store, pose: pose)
                } else {
                    ContentUnavailableView("Waiting for a pose", systemImage: "scope")
                }
                if let source = frame.source { LabeledContent("Source", value: source) }
                LabeledContent("Time") {
                    Text("\(frame.seconds, format: .number.precision(.fractionLength(1))) s")
                        .monospacedDigit()
                }
                if session.kind == .replay, frame.duration > 0 {
                    ProgressView(value: min(max(frame.seconds, 0), frame.duration), total: frame.duration)
                        .accessibilityLabel("Replay progress")
                }
            } else {
                ProgressView("Loading field")
            }
        }
        .navigationTitle(session.title)
        .navigationBarTitleDisplayMode(.inline)
        .task(id: watching) {
            frame = nil
            while watching && !Task.isCancelled {
                do {
                    let sample: FieldSnapshot = try await store.monitor("sessions/\(session.id)")
                    try Task.checkCancellation()
                    frame = sample
                    failed = false
                } catch {
                    if Task.isCancelled { return }
                    failed = true
                }
                try? await Task.sleep(for: failed ? .seconds(2) : .milliseconds(200))
            }
        }
    }
}

struct RobotPosition: View {
    @Environment(\.oztonUnits) private var units
    let store: CompanionStore
    let pose: [Double]

    var body: some View {
        if pose.count == 3 {
            if store.robotRevision != nil {
                RobotViewer(store: store, tags: store.activeRobotTagMounts, pose: pose)
            } else {
                Label("Open the robot model in Hub for 3D.", systemImage: "cube")
            }
            LabeledContent("X", value: units.formatLength(meters: pose[0]))
            LabeledContent("Y", value: units.formatLength(meters: pose[1]))
            LabeledContent("Heading", value: "\((pose[2] * 180 / .pi).formatted(.number.precision(.fractionLength(1))))°")
        }
    }
}
