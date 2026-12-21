import SwiftUI

@main
struct OztonFieldCompanionApp: App {
    @Environment(\.scenePhase) private var scenePhase
    @State private var store = CompanionStore()

    var body: some Scene {
        WindowGroup {
            ContentView(store: store)
                .preferredColorScheme(store.selectedAppearance.colorScheme)
        }
        .onChange(of: scenePhase) { _, newPhase in
            store.handleScenePhaseChange(isActive: newPhase == .active)
        }
    }
}
