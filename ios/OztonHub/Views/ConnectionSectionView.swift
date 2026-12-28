import SwiftUI

struct ConnectionSectionView: View {
    @Bindable var store: CompanionStore
    @State private var isScannerPresented = false
    @State private var scannedCode: CompanionPairingCode?

    var body: some View {
        Section {
            HStack {
                Text("Status")
                Spacer()
                StatusBadge(state: store.connectionState)
            }

            Button {
                isScannerPresented = true
            } label: {
                Label("Scan pairing QR", systemImage: "qrcode.viewfinder")
            }
            .disabled(store.connectionState == .connecting)
            .sheet(isPresented: $isScannerPresented, onDismiss: connectAfterScan) {
                PairingQRScanner { code in
                    scannedCode = code
                    isScannerPresented = false
                }
            }

            NavigationLink("Manual pairing") {
                OztonList {
                    manualCredentials
                    if let message = errorMessage {
                        connectionError(message)
                    }
                }
                .navigationTitle("Manual pairing")
                .navigationBarTitleDisplayMode(.inline)
                .toolbar(.visible, for: .navigationBar)
            }

            if store.canRetry {
                Button(store.isConnected ? "Disconnect" : "Stop reconnecting") { store.disconnect() }
            } else if store.hasSavedPairing {
                Button("Reconnect saved Hub") { store.restoreHub() }
            } else if store.canConnect {
                Button("Reconnect") { Task { await store.connect() } }
            }

            if store.hasSavedPairing || store.pairingNotice != nil {
                Button("Forget Hub", role: .destructive) { store.forgetHub() }
            }
            if let notice = store.pairingNotice { Text(notice) }
            if let message = errorMessage {
                connectionError(message)
            }
        } header: {
            Text("Hub Connection")
        } footer: {
            Text("In desktop Hub, open Devices and show the iPhone QR. Ozton reconnects while open. Forget Hub removes the pairing from this phone.")
        }
    }

    private var manualCredentials: some View {
        Section {
            TextField("Hub URL", text: $store.hubURLInput)
                .keyboardType(.URL)
                .textInputAutocapitalization(.never)
                .autocorrectionDisabled()
                .textContentType(.URL)

            SecureField("Pairing Token", text: $store.pairingTokenInput)
                .textInputAutocapitalization(.never)
                .autocorrectionDisabled()

            TextField("Certificate fingerprint (optional)", text: $store.certificateFingerprintInput)
                .textInputAutocapitalization(.never)
                .autocorrectionDisabled()
                .font(.body.monospaced())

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

                if !store.pairingTokenInput.isEmpty {
                    Button("Clear Token") {
                        store.disconnect(clearToken: true)
                    }
                    .foregroundStyle(.secondary)
                }
            }
            .buttonStyle(.borderless)
        } footer: {
            Text("Copy the URL, token, and any certificate fingerprint shown under Manual pairing in desktop Hub.")
        }
    }

    private func connectAfterScan() {
        guard let code = scannedCode else { return }
        scannedCode = nil
        Task { await store.connect(scanned: code) }
    }

    private func connectionError(_ message: String) -> some View {
        Label(message, systemImage: "exclamationmark.triangle")
            .font(.footnote)
            .foregroundStyle(.red)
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
