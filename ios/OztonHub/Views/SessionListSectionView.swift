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
    @Environment(\.oztonPalette) private var palette
    let store: CompanionStore
    let pose: [Double]
    @State private var spatial = true

    var body: some View {
        if pose.count == 3 {
            if store.robotRevision != nil {
                Picker("Field view", selection: $spatial) {
                    Text("3D").tag(true)
                    Text("2D").tag(false)
                }
                .pickerStyle(.segmented)
            }
            if spatial && store.robotRevision != nil {
                RobotViewer(store: store, tags: store.activeRobotTagMounts, pose: pose)
            } else {
                Canvas { context, size in
                    let side = min(size.width, size.height)
                    let scale = side / (2 * CGFloat(GPSField.portable.innerWallM))
                    let field = CGRect(x: 0, y: 0, width: side, height: side)
                    context.stroke(Path(field), with: .color(.secondary), lineWidth: 2)
                    var grid = Path()
                    for tile in 1..<6 {
                        let offset = side * CGFloat(tile) / 6
                        grid.move(to: CGPoint(x: offset, y: 0))
                        grid.addLine(to: CGPoint(x: offset, y: side))
                        grid.move(to: CGPoint(x: 0, y: offset))
                        grid.addLine(to: CGPoint(x: side, y: offset))
                    }
                    context.stroke(grid, with: .color(.secondary.opacity(0.3)))
                    context.translateBy(x: field.midX + CGFloat(pose[0]) * scale, y: field.midY - CGFloat(pose[1]) * scale)
                    context.rotate(by: .radians(-pose[2]))
                    let arrow = Path { path in
                        path.addLines([CGPoint(x: 0, y: -15), CGPoint(x: 11, y: 11),
                                       CGPoint(x: 0, y: 6), CGPoint(x: -11, y: 11)])
                        path.closeSubpath()
                    }
                    context.fill(arrow, with: .color(palette.accent))
                    context.stroke(arrow, with: .color(.primary))
                }
                .aspectRatio(1, contentMode: .fit)
                .accessibilityHidden(true)
            }
            LabeledContent("X", value: units.formatLength(meters: pose[0]))
            LabeledContent("Y", value: units.formatLength(meters: pose[1]))
            LabeledContent("Heading", value: "\((pose[2] * 180 / .pi).formatted(.number.precision(.fractionLength(1))))°")
        }
    }
}
