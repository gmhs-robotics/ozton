import SwiftUI
import VisionKit

struct ConnectionSectionView: View {
    @Bindable var store: CompanionStore
    @State private var isScannerPresented = false
    @State private var scannedCode: CompanionPairingCode?
    @State private var removing: URL?

    var body: some View {
        if !store.savedHubs.isEmpty {
            Section("Saved Hubs") {
                if let label = store.phoneLabel {
                    LabeledContent("This phone", value: label)
                }
                ForEach(store.savedHubs, id: \.self) { url in
                    let selected = store.selectedHub == url
                    HStack {
                        Button {
                            store.selectHub(url)
                        } label: {
                            HStack {
                                Image(systemName: selected ? "checkmark.circle.fill" : "desktopcomputer")
                                VStack(alignment: .leading) {
                                    Text(url.absoluteString).lineLimit(1).minimumScaleFactor(0.75)
                                    Text(selected ? store.connectionState.badgeTitle :
                                            (store.onlineHubs.contains(url) ? "Online" : "Offline"))
                                        .font(.caption).foregroundStyle(.secondary)
                                }
                                Spacer()
                            }
                        }
                        .disabled(selected && store.isConnected)
                        Menu {
                            if !store.pausedHubs.contains(url) {
                                Button("Disconnect") { store.disconnectHub(url) }
                            }
                            Button("Forget Hub", role: .destructive) { removing = url }
                        } label: {
                            Image(systemName: "ellipsis.circle").frame(width: 44, height: 44)
                        }
                        .accessibilityLabel("Manage \(url.absoluteString)")
                    }
                    .buttonStyle(.borderless)
                }
            }
            .confirmationDialog("Forget this Hub?", isPresented: Binding(
                get: { removing != nil }, set: { if !$0 { removing = nil } }
            ), presenting: removing) { url in
                Button("Forget Hub", role: .destructive) { store.forgetHub(url) }
            } message: { url in
                Text("Remove \(url.absoluteString) from this phone?")
            }
        }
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
            .sheet(isPresented: $isScannerPresented, onDismiss: connectAfterScan) {
                PairingQRScanner { code in
                    scannedCode = code
                    isScannerPresented = false
                }
            }

            NavigationLink("Manual pairing") {
                OztonList {
                    manualCredentials
                    if let notice = store.pairingNotice { Text(notice) }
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
            } else if store.canConnect {
                Button("Reconnect") { Task { await store.connect() } }
            }

            if let notice = store.pairingNotice { Text(notice) }
            if let message = errorMessage {
                connectionError(message)
            }
        } header: {
            Text("Hub Connection")
        } footer: {
            Text("Choose Pair iPhone in desktop Devices for each phone. Select a saved Hub to view it. Switching stops pose sharing.")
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
                        store.pairingTokenInput = ""
                        store.certificateFingerprintInput = ""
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

struct PairingQRScanner: View {
    @Environment(\.dismiss) private var dismiss
    @State private var error: String?
    @State private var scannerAvailable: Bool?
    let onScan: (CompanionPairingCode) -> Void

    var body: some View {
        NavigationStack {
            Group {
                if scannerAvailable == false {
                    ContentUnavailableView(
                        "QR scanner unavailable",
                        systemImage: "camera.fill",
                        description: Text("Allow camera access in Settings or use Manual pairing.")
                    )
                } else if scannerAvailable == true {
                    ScannerView(
                        onScan: { value in
                            guard let code = CompanionPairingCode(scanned: value) else {
                                error = "Use the pairing QR shown in Ozton Hub."
                                return false
                            }
                            onScan(code)
                            return true
                        },
                        onUnavailable: { scannerAvailable = false }
                    )
                    .safeAreaInset(edge: .bottom) {
                        Text(error ?? "Point the camera at the pairing QR on your computer.")
                            .frame(maxWidth: .infinity)
                            .padding()
                            .background(.regularMaterial)
                    }
                } else {
                    ProgressView("Opening camera…")
                }
            }
            .navigationTitle("Scan pairing QR")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Cancel") { dismiss() }
                }
            }
        }
        .task {
            guard DataScannerViewController.isSupported else {
                scannerAvailable = false
                return
            }
            let access = await SystemCameraAccessProvider().requestAccess()
            scannerAvailable = access == .availableAuthorized && DataScannerViewController.isAvailable
        }
    }
}

private struct ScannerView: UIViewControllerRepresentable {
    let onScan: (String) -> Bool
    let onUnavailable: () -> Void

    func makeUIViewController(context: Context) -> ScannerController {
        ScannerController(onScan: onScan, onUnavailable: onUnavailable)
    }

    func updateUIViewController(_ controller: ScannerController, context: Context) {}
}

@MainActor
private final class ScannerController: UIViewController, DataScannerViewControllerDelegate {
    private let scanner = DataScannerViewController(
        recognizedDataTypes: [.barcode(symbologies: [.qr])],
        isHighlightingEnabled: true
    )
    private let onScan: (String) -> Bool
    private let onUnavailable: () -> Void
    private var completed = false

    init(onScan: @escaping (String) -> Bool, onUnavailable: @escaping () -> Void) {
        self.onScan = onScan
        self.onUnavailable = onUnavailable
        super.init(nibName: nil, bundle: nil)
    }

    required init?(coder: NSCoder) { return nil }

    override func viewDidLoad() {
        super.viewDidLoad()
        scanner.delegate = self
        addChild(scanner)
        scanner.view.frame = view.bounds
        scanner.view.autoresizingMask = [.flexibleWidth, .flexibleHeight]
        view.addSubview(scanner.view)
        scanner.didMove(toParent: self)
    }

    override func viewDidAppear(_ animated: Bool) {
        super.viewDidAppear(animated)
        guard !completed else { return }
        do {
            try scanner.startScanning()
        } catch {
            onUnavailable()
        }
    }

    override func viewWillDisappear(_ animated: Bool) {
        super.viewWillDisappear(animated)
        scanner.stopScanning()
    }

    func dataScanner(
        _ dataScanner: DataScannerViewController,
        didAdd addedItems: [RecognizedItem],
        allItems: [RecognizedItem]
    ) {
        guard !completed else { return }
        for item in addedItems {
            if case .barcode(let code) = item, let value = code.payloadStringValue, onScan(value) {
                completed = true
                dataScanner.stopScanning()
                return
            }
        }
    }

    func dataScanner(
        _ dataScanner: DataScannerViewController,
        becameUnavailableWithError error: DataScannerViewController.ScanningUnavailable
    ) {
        if !completed { onUnavailable() }
    }
}
