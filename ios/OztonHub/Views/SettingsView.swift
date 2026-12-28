import SwiftUI

struct SettingsView: View {
    @Environment(\.oztonPalette) private var palette
    @Environment(\.colorScheme) private var scheme
    @Bindable var store: CompanionStore
    @State private var showingMount = false
    @State private var confirmingReset = false

    var body: some View {
        NavigationStack {
            OztonList {
                Section {
                    NavigationLink {
                        AppearanceView(store: store)
                    } label: {
                        HStack(spacing: 14) {
                            ThemePreview(colors: palette)
                            VStack(alignment: .leading, spacing: 4) {
                                Text("Appearance").font(.headline).foregroundStyle(palette.text)
                                Text("\(store.selectedTheme.rawValue) · \(themeDetail)")
                                    .font(.subheadline).foregroundStyle(palette.muted)
                            }
                        }
                        .padding(.vertical, 6)
                    }
                    Picker(selection: $store.selectedUnits) {
                        ForEach(OztonUnits.allCases) { unit in
                            Text(unit.rawValue).tag(unit)
                        }
                    } label: {
                        label("Length units", "ruler")
                    }
                }
                Section("Field scan") {
                    NavigationLink {
                        CaptureSettingsView(store: store)
                    } label: {
                        LabeledContent {
                            Text(captureLabel)
                        } label: {
                            label("Camera", "camera")
                        }
                    }
                    Toggle(isOn: $store.showFieldBoundary) {
                        label("Field boundary", "square.dashed")
                    }
                    Toggle(isOn: $store.showTelemetryHUD) {
                        label("Performance overlay", "speedometer")
                    }
                }
                Section {
                    Toggle(isOn: $store.detectRobotTags) {
                        label("Scan AprilTags", "viewfinder")
                    }
                    Button { showingMount = true } label: {
                        LabeledContent {
                            Text(store.robotTagMount.map { "Tag #\($0.id)" } ?? "Set up")
                                .foregroundStyle(palette.accent)
                        } label: {
                            label("Local mount", "cube")
                        }
                    }
                    if store.isUsingHubSyncedRobotTags {
                        LabeledContent("Hub tags", value: store.syncedHubRobotTags.map { "#\($0.id)" }.joined(separator: ", "))
                    }
                } header: {
                    Text("Robot tracking")
                } footer: {
                    Text("Field scan uses the current project's tags when available. Your local mount stays on this iPhone.")
                }
                Section {
                    NavigationLink {
                        DiagnosticsView(store: store)
                    } label: {
                        label("Diagnostics", "waveform.path.ecg")
                    }
                    Button("Reset preferences", role: .destructive) { confirmingReset = true }
                        .confirmationDialog("Reset preferences?", isPresented: $confirmingReset, titleVisibility: .visible) {
                            Button("Reset preferences", role: .destructive) { store.resetPreferences() }
                        } message: {
                            Text("Restore appearance, units and scanner defaults. Keep your Hub pairing and local tag mount.")
                        }
                }
            }
            .navigationTitle("Settings")
            .toolbar {
                ToolbarItem(placement: .topBarTrailing) {
                    Button { store.isHubSheetPresented = true } label: {
                        Label(store.connectionState.badgeTitle, systemImage: "desktopcomputer")
                            .labelStyle(.titleAndIcon)
                    }
                    .accessibilityLabel("Hub, \(store.connectionState.badgeTitle)")
                }
            }
            .sheet(isPresented: $showingMount) {
                RobotTagSetupView(mount: store.robotTagMount, save: store.setRobotTagMount)
            }
        }
    }

    private func label(_ title: String, _ symbol: String) -> some View {
        Label {
            Text(title).foregroundStyle(palette.text)
        } icon: {
            Image(systemName: symbol).foregroundStyle(palette.accent)
        }
    }

    private var themeDetail: String {
        switch store.selectedTheme {
        case .ozton: store.selectedAccent.title
        case .catppuccin: scheme == .light ? "Latte" : store.darkVariant.rawValue
        }
    }

    private var captureLabel: String {
        switch store.capturePreference {
        case .highestSupported: "Auto"
        case .explicit(let mode): mode.label
        }
    }
}

extension CompanionStore {
    func resetPreferences() {
        selectedTheme = .ozton
        darkVariant = .mocha
        selectedAppearance = .dark
        selectedAccent = .gold
        selectedUnits = .inches
        capturePreference = .highestSupported
        showFieldBoundary = true
        showTelemetryHUD = false
        detectRobotTags = false
    }
}
