import SwiftUI
import UIKit

/// Settings tab per Ozton Design Contract v2.1 §07:
/// appearance, units, permissions help, and diagnostic details.
struct SettingsView: View {
    @Environment(\.colorScheme) private var colorScheme
    @Environment(\.openURL) private var openURL
    @Bindable var store: CompanionStore

    private var palette: OztonPalette {
        OztonPalette(colorScheme: colorScheme, accent: store.selectedAccent)
    }

    var body: some View {
        NavigationStack {
            Form {
                Section("Appearance") {
                    Picker("Mode", selection: $store.selectedAppearance) {
                        ForEach(OztonAppearance.allCases) { mode in
                            Text(mode.rawValue).tag(mode)
                        }
                    }
                    Picker("Accent", selection: $store.selectedAccent) {
                        ForEach(OztonAccent.allCases) { accent in
                            HStack(spacing: 8) {
                                Circle()
                                    .fill(accent.color(for: colorScheme))
                                    .frame(width: 12, height: 12)
                                Text(accent.title)
                            }
                            .tag(accent)
                        }
                    }
                }

                Section("Units & Overlay") {
                    Picker("Length Units", selection: $store.selectedUnits) {
                        ForEach(OztonUnits.allCases) { unit in
                            Text(unit.rawValue).tag(unit)
                        }
                    }
                    Toggle("Show Inferred Field Boundary", isOn: $store.showFieldBoundary)
                    Toggle("Show Performance Telemetry", isOn: $store.showTelemetryHUD)
                    Toggle("Detect Robot AprilTags (200–255)", isOn: $store.detectRobotTags)
                }

                Section("Camera Permission") {
                    LabeledContent("Status", value: store.cameraAvailability.statusLabel)
                    if store.cameraAvailability.shouldOfferSettingsLink {
                        Button("Open iOS Settings") {
                            if let url = URL(string: UIApplication.openSettingsURLString) {
                                openURL(url)
                            }
                        }
                    }
                }

                Section("Diagnostics") {
                    Toggle(
                        "Record Scan Diagnostics (Offline JSONL)",
                        isOn: Binding(
                            get: { store.isRecordingDiagnostics },
                            set: { store.setDiagnosticsRecordingEnabled($0) }
                        )
                    )
                    if store.isRecordingDiagnostics {
                        LabeledContent(
                            "Active Recording",
                            value: store.diagnosticsCapped
                                ? "\(store.recordedDiagnosticFrames) frames (capped)"
                                : "\(store.recordedDiagnosticFrames) frames"
                        )
                    }
                    if let latestURL = store.latestDiagnosticFileURL {
                        ShareLink(item: latestURL) {
                            Label("Export Latest Diagnostics (\(latestURL.lastPathComponent))", systemImage: "square.and.arrow.up")
                        }
                        Button("Clear Saved Diagnostics (\(store.savedDiagnosticFiles.count))", role: .destructive) {
                            store.clearDiagnosticsFiles()
                        }
                    } else {
                        Text("Off by default. Records per-frame timing, counters, and pose status locally without images, audio, URLs, or tokens.")
                            .font(.footnote)
                            .foregroundStyle(palette.muted)
                    }
                    if let map = store.fieldMap {
                        LabeledContent("Field Map", value: "\(map.id) · rev \(map.revision)")
                        LabeledContent("Landmarks", value: "4 stock VEX GPS wall strips")
                    }
                    LabeledContent("Coordinates", value: "Right (+X), Forward (+Y), Up (+Z)")
                    LabeledContent("Bundle ID", value: Bundle.main.bundleIdentifier ?? "best.eli.oztonhub")
                }
            }
            .scrollContentBackground(.hidden)
            .background(palette.bg)
            .navigationTitle("Settings")
        }
    }
}
