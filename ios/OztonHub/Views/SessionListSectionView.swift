import SwiftUI

struct SessionListSectionView: View {
    let store: CompanionStore

    var body: some View {
        Section {
            if !store.isConnected && store.sessions.isEmpty {
                ContentUnavailableView(
                    "Not Connected",
                    systemImage: "network.slash",
                    description: Text("Connect to an Ozton Hub to view active source sessions.")
                )
            } else if store.sessions.isEmpty {
                ContentUnavailableView(
                    "No Active Sessions",
                    systemImage: "tray",
                    description: Text("The Hub currently reports zero active source sessions.")
                )
            } else {
                ForEach(store.sessions) { session in
                    HStack(spacing: 12) {
                        Image(systemName: iconName(for: session.kind))
                            .foregroundStyle(.secondary)
                            .frame(width: 22)

                        VStack(alignment: .leading, spacing: 2) {
                            Text(session.title)
                                .font(.body)
                            Text("Session #\(session.id)")
                                .font(.caption)
                                .foregroundStyle(.secondary)
                        }

                        Spacer()

                        Text(session.kind.displayLabel)
                            .font(.caption.weight(.medium))
                            .padding(.horizontal, 8)
                            .padding(.vertical, 3)
                            .background(Color.secondary.opacity(0.14), in: Capsule())
                    }
                }
            }

            if store.isConnected {
                HStack {
                    if let updatedAt = store.lastStatusUpdatedAt {
                        Text("Updated \(updatedAt, style: .time)")
                            .font(.caption)
                            .foregroundStyle(.secondary)
                    }
                    if let schemaVersion = store.schemaVersion {
                        Text("v\(schemaVersion)")
                            .font(.caption2)
                            .foregroundStyle(.tertiary)
                    }
                    Spacer()
                    Button("Refresh") {
                        Task { await store.manualRefresh() }
                    }
                    .font(.footnote)
                }
            }
        } header: {
            Text("Hub Sessions")
        } footer: {
            Text("Read-only session list polled at most once per second while active.")
        }
    }

    private func iconName(for kind: SessionKind) -> String {
        switch kind {
        case .usb: "cable.connector"
        case .replay: "arrow.counterclockwise.circle"
        case .simulation: "cube"
        case .camera: "video"
        case .unknown: "questionmark.circle"
        }
    }
}
