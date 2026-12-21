import SwiftUI
import VisionKit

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
