import SwiftUI

/// Primary landing tab per Ozton Design Contract v2.1 Plate 1 ("Tools").
/// Local tools appear first (Field scan works 100% offline); Hub-gated tools appear below.
struct ToolsView: View {
    @Environment(\.scenePhase) private var scenePhase
    @Environment(\.colorScheme) private var colorScheme
    @Bindable var store: CompanionStore
    @State private var destination: RemoteToolDestination?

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

                        VStack(spacing: 0) {
                            remoteTool(.batches, "Simulation batches", "square.stack.3d.up", "\(store.batches.count)")
                            Divider().padding(.leading, 16)
                            remoteTool(.liveSessions, "Watch sessions", "play.rectangle", "\(store.sessions.count)")
                            Divider().padding(.leading, 16)
                            remoteTool(.tags, "Print tags", "printer", "\(store.syncedHubRobotTags.count)")
                        }
                        .background(palette.panel, in: RoundedRectangle(cornerRadius: 16))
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
            .navigationDestination(item: $destination) { tool in
                Group {
                    switch tool {
                    case .liveSessions:
                        Form { SessionListSectionView(store: store) }
                            .navigationTitle("Watch sessions")
                    case .batches:
                        BatchListView(store: store)
                    case .tags:
                        TagPrintView(store: store)
                    }
                }
                .toolbar(.visible, for: .navigationBar)
            }
            .task(id: scenePhase) {
                store.presentPendingFieldScan(isSceneActive: scenePhase == .active)
            }
            .onChange(of: store.isConnected) { _, connected in
                if connected, let tool = store.pendingRemoteDestination {
                    store.pendingRemoteDestination = nil
                    store.isHubSheetPresented = false
                    destination = tool
                }
            }
        }
    }

    private func remoteTool(_ tool: RemoteToolDestination, _ name: String, _ symbol: String, _ count: String) -> some View {
        Button {
            if store.isConnected {
                destination = tool
            } else {
                store.pendingRemoteDestination = tool
                store.isHubSheetPresented = true
            }
        } label: {
            HStack(spacing: 12) {
                Label(name, systemImage: symbol).foregroundStyle(palette.text)
                Spacer()
                Text(store.isConnected ? count : "Connect")
                Image(systemName: "chevron.right").font(.footnote.weight(.semibold))
            }
            .foregroundStyle(palette.muted)
            .padding(.horizontal, 16)
            .frame(minHeight: 56)
            .contentShape(Rectangle())
        }
        .buttonStyle(.plain)
    }
}
