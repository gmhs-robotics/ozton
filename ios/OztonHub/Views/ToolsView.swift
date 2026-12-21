import SwiftUI

/// Primary landing tab per Ozton Design Contract v2.1 Plate 1 ("Tools").
/// Local tools appear first (Field scan works 100% offline); Hub-gated tools appear below.
struct ToolsView: View {
    @Environment(\.scenePhase) private var scenePhase
    @Environment(\.colorScheme) private var colorScheme
    @Bindable var store: CompanionStore
    @State private var openLiveSessions = false

    private var palette: OztonPalette {
        OztonPalette(colorScheme: colorScheme, accent: store.selectedAccent)
    }

    var body: some View {
        NavigationStack {
            ScrollView {
                VStack(alignment: .leading, spacing: 24) {
                    OztonBrandBar(
                        palette: palette,
                        statusTitle: store.connectionState.badgeTitle,
                        isConnected: store.isConnected
                    ) {
                        store.isHubSheetPresented = true
                    }

                    Text("Tools")
                        .font(.largeTitle.weight(.bold))
                        .foregroundStyle(palette.text)

                    // ON THIS IPHONE
                    VStack(alignment: .leading, spacing: 10) {
                        Text("ON THIS IPHONE")
                            .font(.caption.weight(.semibold))
                            .foregroundStyle(palette.muted)

                        Button {
                            store.isFieldScanPresented = true
                        } label: {
                            HStack(spacing: 12) {
                                VStack(alignment: .leading, spacing: 4) {
                                    Text("Field scan")
                                        .font(.headline)
                                        .foregroundStyle(palette.text)
                                    Text("Find the field with your camera")
                                        .font(.subheadline)
                                        .foregroundStyle(palette.muted)
                                }
                                Spacer()
                                Image(systemName: "chevron.right")
                                    .font(.body.weight(.semibold))
                                    .foregroundStyle(palette.muted)
                            }
                            .padding(16)
                            .frame(minHeight: 84)
                            .background(palette.panel, in: RoundedRectangle(cornerRadius: 16))
                        }
                        .buttonStyle(.plain)
                        .accessibilityLabel("Field scan. Find the field with your camera.")
                    }

                    // REQUIRES HUB (supported remote tools only)
                    VStack(alignment: .leading, spacing: 10) {
                        Text("REQUIRES HUB")
                            .font(.caption.weight(.semibold))
                            .foregroundStyle(palette.muted)

                        Button {
                            if store.isConnected {
                                openLiveSessions = true
                            } else {
                                store.pendingRemoteDestination = .liveSessions
                                store.isHubSheetPresented = true
                            }
                        } label: {
                            HStack(spacing: 12) {
                                Text("Live sessions")
                                    .font(.body)
                                    .foregroundStyle(palette.text)
                                Spacer()
                                Text(store.isConnected ? "\(store.sessions.count) open" : "Connect")
                                    .font(.subheadline)
                                    .foregroundStyle(palette.muted)
                                Image(systemName: "chevron.right")
                                    .font(.footnote.weight(.semibold))
                                    .foregroundStyle(palette.muted)
                            }
                            .padding(.horizontal, 16)
                            .frame(minHeight: 52)
                            .background(palette.panel, in: RoundedRectangle(cornerRadius: 16))
                        }
                        .buttonStyle(.plain)
                        .accessibilityLabel(store.isConnected ? "Live sessions, \(store.sessions.count) open" : "Live sessions, requires Hub connection")
                    }
                }
                .padding(.horizontal, 16)
                .padding(.top, 8)
                .padding(.bottom, 24)
            }
            .background(palette.bg.ignoresSafeArea())
            .navigationBarTitleDisplayMode(.inline)
            .toolbar(.hidden, for: .navigationBar)
            .navigationDestination(isPresented: $store.isFieldScanPresented) {
                FieldScannerView(store: store)
            }
            .navigationDestination(isPresented: $openLiveSessions) {
                Form {
                    SessionListSectionView(store: store)
                }
                .scrollContentBackground(.hidden)
                .background(palette.bg)
                .navigationTitle("Live sessions")
            }
            .task(id: scenePhase) {
                store.presentPendingFieldScan(isSceneActive: scenePhase == .active)
            }
            .onChange(of: store.isConnected) { _, connected in
                if connected && store.pendingRemoteDestination == .liveSessions {
                    store.pendingRemoteDestination = nil
                    openLiveSessions = true
                }
            }
        }
    }
}
