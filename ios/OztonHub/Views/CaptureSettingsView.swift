import SwiftUI
import UIKit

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
                Text("Auto prefers 1080p at 60 fps. Choose 4K for distant tags. Heat and Low Power Mode can temporarily reduce the frame rate in any mode. Resolution stays fixed.")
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
