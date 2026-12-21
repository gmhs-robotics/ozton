import SwiftUI

/// Ozton Hub app settings matching the desktop accent system and local scanner preferences.
struct SettingsView: View {
    @Environment(\.colorScheme) private var colorScheme
    @Bindable var store: CompanionStore

    private var palette: OztonPalette {
        OztonPalette(colorScheme: colorScheme, accent: store.selectedAccent)
    }

    var body: some View {
        NavigationStack {
            Form {
                Section("Appearance") {
                    Picker("Accent Color", selection: $store.selectedAccent) {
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

                Section {
                    Toggle("Show 3D Field Boundary", isOn: $store.showFieldBoundary)
                    Toggle("Show Performance HUD", isOn: $store.showTelemetryHUD)
                    Toggle("Detect Robot AprilTags (200–255)", isOn: $store.detectRobotTags)
                } header: {
                    Text("Field Scanner")
                } footer: {
                    Text("Robot AprilTag outlines are kept separate from field pose and disabled by default to maximize GPS frame rate.")
                }

                Section("Optical Field Map") {
                    if let map = store.fieldMap {
                        LabeledContent("Map ID", value: map.id)
                        LabeledContent("Revision", value: "\(map.revision)")
                        LabeledContent("Landmarks", value: "4 stock VEX GPS wall strips")
                    } else {
                        Text("Bundled field map unavailable")
                            .foregroundStyle(palette.red)
                    }
                    LabeledContent("Bundle ID", value: Bundle.main.bundleIdentifier ?? "best.eli.oztonhub")
                }
            }
            .scrollContentBackground(.hidden)
            .background(palette.bg)
            .navigationTitle("Settings")
        }
    }
}
