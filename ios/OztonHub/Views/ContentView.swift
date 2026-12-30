import SwiftUI

struct ContentView: View {
    @Environment(\.colorScheme) private var colorScheme
    @Bindable var store: CompanionStore

    private var palette: OztonPalette {
        store.selectedTheme.palette(for: colorScheme, accent: store.selectedAccent, dark: store.darkVariant)
    }

    var body: some View {
        Group {
            if #available(iOS 18.0, *) {
                TabView {
                    Tab("Tools", systemImage: "viewfinder") {
                        ToolsView(store: store)
                    }
                    Tab("Hub", systemImage: "desktopcomputer") {
                        HubWorkspaceView(store: store)
                    }
                    .badge(store.mcpRequests.count)
                    Tab("Settings", systemImage: "slider.horizontal.3") {
                        SettingsView(store: store)
                    }
                }
            } else {
                TabView {
                    ToolsView(store: store)
                        .tabItem {
                            Label("Tools", systemImage: "viewfinder")
                        }
                    HubWorkspaceView(store: store)
                        .tabItem {
                            Label("Hub", systemImage: "desktopcomputer")
                        }
                        .badge(store.mcpRequests.count)
                    SettingsView(store: store)
                        .tabItem {
                            Label("Settings", systemImage: "slider.horizontal.3")
                        }
                }
            }
        }
        .sheet(isPresented: $store.isHubSheetPresented, onDismiss: { store.pendingRemoteDestination = nil }) {
            NavigationStack {
                OztonList {
                    ConnectionSectionView(store: store)
                    if store.isConnected {
                        SessionListSectionView(store: store)
                    }
                }
                .navigationTitle("Connect to Hub")
                .navigationBarTitleDisplayMode(.inline)
                .toolbar {
                    ToolbarItem(placement: .cancellationAction) {
                        Button("Done") {
                            store.isHubSheetPresented = false
                        }
                    }
                }
            }
            .presentationDetents([.medium, .large])
        }
        .environment(\.oztonPalette, palette)
        .environment(\.oztonUnits, store.selectedUnits)
        .tint(palette.accent)
    }
}
