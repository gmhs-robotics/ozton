import SwiftUI

struct ContentView: View {
    @Environment(\.colorScheme) private var colorScheme
    @Bindable var store: CompanionStore

    var body: some View {
        Group {
            if #available(iOS 18.0, *) {
                TabView {
                    Tab("Field Scanner", systemImage: "viewfinder") {
                        FieldScannerView(store: store)
                    }
                    Tab("Hub", systemImage: "network") {
                        HubWorkspaceView(store: store)
                    }
                    Tab("Settings", systemImage: "gearshape") {
                        SettingsView(store: store)
                    }
                }
            } else {
                TabView {
                    FieldScannerView(store: store)
                        .tabItem {
                            Label("Field Scanner", systemImage: "viewfinder")
                        }
                    HubWorkspaceView(store: store)
                        .tabItem {
                            Label("Hub", systemImage: "network")
                        }
                    SettingsView(store: store)
                        .tabItem {
                            Label("Settings", systemImage: "gearshape")
                        }
                }
            }
        }
        .tint(store.selectedAccent.color(for: colorScheme))
    }
}
