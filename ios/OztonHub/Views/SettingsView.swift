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
            }
            .scrollContentBackground(.hidden)
            .background(palette.bg)
            .navigationTitle("Settings")
        }
    }
}
