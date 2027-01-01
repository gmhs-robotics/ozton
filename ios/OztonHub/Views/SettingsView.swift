import SwiftUI
import UIKit

struct SettingsView: View {
    @Environment(\.oztonPalette) private var palette
    @Environment(\.colorScheme) private var scheme
    @Bindable var store: CompanionStore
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
                    NavigationLink { RobotStudio(store: store) } label: {
                        LabeledContent {
                            Text(store.localTags.isEmpty ? "Set up" : String(store.localTags.count))
                                .foregroundStyle(palette.accent)
                        } label: {
                            label("Robot & AprilTags", "cube")
                        }
                    }
                    if store.isUsingHubSyncedRobotTags {
                        LabeledContent("Hub tags", value: store.syncedHubRobotTags.map { "#\($0.id)" }.joined(separator: ", "))
                    }
                } header: {
                    Text("Robot tracking")
                } footer: {
                    Text("Field scan uses the current project's tags when available. Local mounts stay on this device.")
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
                            Text("Restore appearance, units and scanner defaults. Keep your saved Hubs and local tag mount.")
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
        case .automatic: "Auto"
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
        capturePreference = .automatic
        showFieldBoundary = true
        showTelemetryHUD = false
        detectRobotTags = false
    }
}

struct AppearanceView: View {
    @Environment(\.oztonPalette) private var palette
    @Environment(\.colorScheme) private var scheme
    @Bindable var store: CompanionStore

    var body: some View {
        OztonList {
            Section("Mode") {
                Picker("Mode", selection: $store.selectedAppearance) {
                    ForEach(OztonAppearance.allCases) { mode in
                        Text(mode.rawValue).tag(mode)
                    }
                }
                .pickerStyle(.segmented)
                .labelsHidden()
            }
            Section("Theme") {
                ForEach(OztonTheme.allCases) { theme in
                    let preview = theme.palette(for: scheme, accent: store.selectedAccent, dark: store.darkVariant)
                    choice(theme.rawValue, selected: store.selectedTheme == theme) {
                        store.selectedTheme = theme
                    } sample: {
                        ThemePreview(colors: preview).padding(.vertical, 6)
                    }
                }
            }
            if store.selectedTheme == .ozton {
                Section("Accent") {
                    ForEach(OztonAccent.allCases) { accent in
                        choice(accent.title, selected: store.selectedAccent == accent) {
                            store.selectedAccent = accent
                        } sample: {
                            Circle()
                                .fill(OztonPalette.tint(accent, light: scheme == .light))
                                .frame(width: 22, height: 22)
                        }
                    }
                }
            } else {
                Section {
                    ForEach(CatppuccinDark.allCases) { variant in
                        choice(variant.rawValue, selected: store.darkVariant == variant) {
                            store.darkVariant = variant
                        } sample: {
                            ThemePreview(colors: variant.palette).padding(.vertical, 6)
                        }
                    }
                } header: {
                    Text("Dark variant")
                } footer: {
                    Text("Light mode uses Latte. System switches between Latte and the selected dark variant.")
                }
            }
        }
        .navigationTitle("Appearance")
        .navigationBarTitleDisplayMode(.inline)
    }

    private func choice<Sample: View>(
        _ title: String, selected: Bool, action: @escaping () -> Void,
        @ViewBuilder sample: () -> Sample
    ) -> some View {
        Button(action: action) {
            HStack(spacing: 14) {
                sample().accessibilityHidden(true)
                Text(title).foregroundStyle(palette.text)
                Spacer()
                if selected {
                    Image(systemName: "checkmark").fontWeight(.semibold)
                }
            }
            .frame(maxWidth: .infinity, minHeight: 44)
            .contentShape(Rectangle())
        }
        .accessibilityAddTraits(selected ? .isSelected : [])
    }
}

/// A miniature field route shows the surface, grid, waypoint and action colors together.
struct ThemePreview: View {
    let colors: OztonPalette

    var body: some View {
        Canvas { context, size in
            let bounds = CGRect(origin: .zero, size: size)
            context.fill(Path(bounds), with: .color(colors.bg))
            var grid = Path()
            for x in stride(from: CGFloat.zero, to: size.width, by: 14) {
                grid.move(to: CGPoint(x: x, y: 0))
                grid.addLine(to: CGPoint(x: x, y: size.height))
            }
            for y in stride(from: CGFloat.zero, to: size.height, by: 14) {
                grid.move(to: CGPoint(x: 0, y: y))
                grid.addLine(to: CGPoint(x: size.width, y: y))
            }
            context.stroke(grid, with: .color(colors.border), lineWidth: 0.7)
            let start = CGPoint(x: 13, y: 31)
            let end = CGPoint(x: 57, y: 11)
            var path = Path()
            path.move(to: start)
            path.addCurve(to: end, control1: CGPoint(x: 40, y: 31), control2: CGPoint(x: 28, y: 11))
            context.stroke(path, with: .color(colors.accent), lineWidth: 2.5)
            context.fill(Path(ellipseIn: CGRect(x: start.x - 3, y: start.y - 3, width: 6, height: 6)),
                         with: .color(colors.text))
            let robot = Path(roundedRect: CGRect(x: end.x - 5, y: end.y - 5, width: 10, height: 10), cornerRadius: 3)
            context.fill(robot, with: .color(colors.accent))
        }
        .frame(width: 70, height: 42)
        .clipShape(RoundedRectangle(cornerRadius: 8))
        .overlay(RoundedRectangle(cornerRadius: 8).strokeBorder(colors.outline.opacity(0.5)))
        .accessibilityHidden(true)
    }
}

struct CaptureSettingsView: View {
    @Environment(\.openURL) private var openURL
    @Environment(\.oztonPalette) private var palette
    @Environment(\.scenePhase) private var phase
    let store: CompanionStore

    var body: some View {
        OztonList {
            Section {
                LabeledContent("Camera access", value: store.cameraAvailability.statusLabel)
                if store.cameraAvailability.shouldOfferSettingsLink,
                   let url = URL(string: UIApplication.openSettingsURLString) {
                    Button("Open iOS Settings") { openURL(url) }
                }
            } footer: {
                Text(store.cameraAvailability.detailMessage)
            }
            Section {
                modeRow(.automatic, title: "Auto", detail: store.captureSupport.automatic?.label)
                ForEach(store.captureSupport.availableModes) { mode in
                    modeRow(.explicit(mode), title: mode.label)
                }
                if case .explicit(let selected) = store.capturePreference,
                   store.captureSupport.isProbed, !store.captureSupport.isSupported(selected) {
                    Label("\(selected.label) is unavailable. Choose Auto or a supported mode.", systemImage: "exclamationmark.triangle")
                        .foregroundStyle(palette.danger)
                } else if store.captureSupport.hasRearWideCamera, let reason = store.captureSupport.unavailableReason {
                    Text(reason).foregroundStyle(palette.muted)
                }
            } header: {
                Text("Capture mode")
            } footer: {
                Text("Auto prefers 1080p at 60 fps. Choose 4K for distant tags. The resolution and target frame rate stay fixed during each scan.")
            }
            if let profile = store.captureProfile {
                LabeledContent("Active format", value: profile.label)
            }
        }
        .navigationTitle("Camera")
        .navigationBarTitleDisplayMode(.inline)
        .task(id: phase) {
            guard phase == .active else { return }
            store.refreshCameraAvailability()
            store.refreshCameraSupport()
        }
    }

    private func modeRow(_ mode: CameraCapturePreference, title: String, detail: String? = nil) -> some View {
        Button {
            store.capturePreference = mode
        } label: {
            HStack {
                VStack(alignment: .leading) {
                    Text(title).foregroundStyle(palette.text)
                    if let detail { Text(detail).font(.subheadline).foregroundStyle(palette.muted) }
                }
                Spacer()
                if store.capturePreference == mode { Image(systemName: "checkmark").fontWeight(.semibold) }
            }
            .frame(minHeight: 44)
            .contentShape(Rectangle())
        }
        .accessibilityAddTraits(store.capturePreference == mode ? .isSelected : [])
    }
}
