import SwiftUI

struct ContentView: View {
    @Bindable var store: CompanionStore

    var body: some View {
        NavigationStack {
            Form {
                ConnectionSectionView(store: store)
                SessionListSectionView(store: store)
                CameraPublisherSectionView(store: store)
                GpsInspectorSectionView()
            }
            .navigationTitle("Ozton Companion")
            .onAppear {
                store.refreshCameraAvailability()
            }
        }
    }
}
