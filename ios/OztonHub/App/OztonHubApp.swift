import SwiftUI

@main
struct OztonHubApp: App {
    @Environment(\.scenePhase) private var scenePhase
    @State private var store = CompanionStore()

    var body: some Scene {
        WindowGroup {
            ContentView(store: store)
                .preferredColorScheme(store.selectedAppearance.colorScheme)
        }
        .onChange(of: scenePhase, initial: true) { _, newPhase in
            store.handleScenePhaseChange(isActive: newPhase == .active)
        }
    }
}
