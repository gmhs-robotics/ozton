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

                Section {
                    Picker("Length Units", selection: $store.selectedUnits) {
                        ForEach(OztonUnits.allCases) { unit in
                            Text(unit.rawValue).tag(unit)
                        }
                    }
                    Toggle("Show Inferred Field Boundary", isOn: $store.showFieldBoundary)
                    Toggle("Show Performance Telemetry", isOn: $store.showTelemetryHUD)
                    Toggle("Detect Robot AprilTags (200–255)", isOn: $store.detectRobotTags)
                } header: {
                    Text("Units & Overlay")
                } footer: {
                    Text("AprilTag scanning stays in standby by default so GPS-only scanning skips tag kernels and buffers. Enable to detect tag36h11 markers offline and compose robot pose when a local tag mount is configured.")
                }

                Section {
                    Picker("Capture Mode", selection: $store.capturePreference) {
                        Text(autoCaptureLabel)
                            .tag(CameraCapturePreference.highestSupported)
                        ForEach(displayedCaptureModes) { mode in
                            Text(captureModeLabel(for: mode))
                                .tag(CameraCapturePreference.explicit(mode))
                        }
                    }
                    if let activeProfile = store.captureProfile {
                        LabeledContent("Active Capture", value: activeProfile.label)
                    }
                    if store.captureSupport.hasRearWideCamera,
                       case .explicit(let selected) = store.capturePreference,
                       !store.captureSupport.isSupported(selected) {
                        Text("Selected mode \(selected.label) is not supported on this device. Choose a supported mode or Auto.")
                            .font(.caption)
                            .foregroundStyle(palette.red)
                    } else if store.captureSupport.isProbed, let reason = store.captureSupport.unavailableReason {
                        Text(reason)
                            .font(.caption)
                            .foregroundStyle(palette.muted)
                    }
                    if store.captureSupport.hasRearWideCamera,
                       !store.captureSupport.unsupportedModes.isEmpty {
                        Text("Unsupported: \(store.captureSupport.unsupportedModes.map(\.label).joined(separator: ", "))")
                            .font(.caption)
                            .foregroundStyle(palette.muted)
                    }
                } header: {
                    Text("Camera Capture")
                } footer: {
                    Text("Capture dimensions and frame rate stay fixed during a scan and do not automatically downgrade. Auto picks the highest supported mode, preferring 4K 120 fps. Vision analysis runs with bounded backpressure and may run slower than capture.")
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
            .onAppear {
                store.refreshCameraSupport()
            }
        }
    }

    private var autoCaptureLabel: String {
        if let highest = store.captureSupport.highestSupported {
            return "Auto (\(highest.label))"
        }
        return "Auto (Highest supported, prefers 4K 120)"
    }

    private var displayedCaptureModes: [CameraCaptureMode] {
        guard store.captureSupport.hasRearWideCamera else {
            return CameraCaptureMode.preferredOrder
        }
        var modes = store.captureSupport.availableModes
        if case .explicit(let selected) = store.capturePreference,
           !modes.contains(selected) {
            modes.insert(selected, at: 0)
        }
        return modes
    }

    private func captureModeLabel(for mode: CameraCaptureMode) -> String {
        if !store.captureSupport.isProbed {
            return mode.label
        }
        if !store.captureSupport.hasRearWideCamera {
            return "\(mode.label) (Unverified)"
        }
        return store.captureSupport.isSupported(mode) ? mode.label : "\(mode.label) (Unsupported)"
    }
}
