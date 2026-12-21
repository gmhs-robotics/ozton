import SwiftUI

/// Hub workspace for shared app-level connection, desktop session visibility,
/// and explicit opt-in live data transmission controls.
struct HubWorkspaceView: View {
    @Environment(\.colorScheme) private var colorScheme
    @Bindable var store: CompanionStore

    private var palette: OztonPalette {
        OztonPalette(colorScheme: colorScheme, accent: store.selectedAccent)
    }

    var body: some View {
        NavigationStack {
            Form {
                ConnectionSectionView(store: store)
                SessionListSectionView(store: store)
                CameraPublisherSectionView(store: store)
            }
            .scrollContentBackground(.hidden)
            .background(palette.bg)
            .navigationTitle("Ozton Hub")
        }
    }
}
