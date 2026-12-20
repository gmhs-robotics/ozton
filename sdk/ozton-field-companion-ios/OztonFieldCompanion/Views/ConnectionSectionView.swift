import SwiftUI

struct ConnectionSectionView: View {
    @Bindable var store: CompanionStore

    var body: some View {
        Section {
            HStack {
                Text("Status")
                Spacer()
                StatusBadge(state: store.connectionState)
            }

            TextField("Hub URL", text: $store.hubURLInput)
                .keyboardType(.URL)
                .textInputAutocapitalization(.never)
                .autocorrectionDisabled()
                .textContentType(.URL)

            SecureField("Pairing Token", text: $store.pairingTokenInput)
                .textInputAutocapitalization(.never)
                .autocorrectionDisabled()

            HStack {
                Button {
                    Task { await store.connect() }
                } label: {
                    if store.connectionState == .connecting {
                        ProgressView()
                            .controlSize(.small)
                    } else {
                        Text(store.isConnected ? "Reconnect" : "Connect")
                    }
                }
                .disabled(!store.canConnect)

                Spacer()

                if store.connectionState != .disconnected || !store.pairingTokenInput.isEmpty {
                    Button("Disconnect", role: .destructive) {
                        store.disconnect(clearToken: false)
                    }
                }

                if !store.pairingTokenInput.isEmpty {
                    Button("Clear Token") {
                        store.disconnect(clearToken: true)
                    }
                    .foregroundStyle(.secondary)
                }
            }
            .buttonStyle(.borderless)

            if let message = errorMessage {
                Label(message, systemImage: "exclamationmark.triangle.fill")
                    .font(.footnote)
                    .foregroundStyle(.red)
            }
        } header: {
            Text("Hub Connection")
        } footer: {
            Text(
                "Paste the Hub loopback or private Tailscale URL and ephemeral pairing token. The token stays in memory only and is never logged or saved to disk. Read-only Hub view with no robot controls."
            )
        }
    }

    private var errorMessage: String? {
        switch store.connectionState {
        case .authorizationFailed(let message), .error(let message):
            message
        default:
            store.statusErrorMessage
        }
    }
}

private struct StatusBadge: View {
    let state: ConnectionState

    var body: some View {
        Label(state.badgeTitle, systemImage: symbolName)
            .font(.caption.weight(.semibold))
            .padding(.horizontal, 8)
            .padding(.vertical, 4)
            .foregroundStyle(tintColor)
            .background(tintColor.opacity(0.14), in: Capsule())
    }

    private var tintColor: Color {
        switch state {
        case .connected: .green
        case .connecting: .orange
        case .authorizationFailed, .error: .red
        case .disconnected: .secondary
        }
    }

    private var symbolName: String {
        switch state {
        case .connected: "checkmark.circle.fill"
        case .connecting: "arrow.triangle.2.circlepath"
        case .authorizationFailed: "lock.slash.fill"
        case .error: "exclamationmark.triangle.fill"
        case .disconnected: "circle"
        }
    }
}
