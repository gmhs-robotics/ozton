import SwiftUI

/// Primary landing tab per Ozton Design Contract v2.1 Plate 1 ("Tools").
/// Local tools appear first (Field scan works 100% offline); Hub-gated tools appear below.
struct ToolsView: View {
    @Environment(\.scenePhase) private var scenePhase
    @Environment(\.oztonPalette) private var palette
    @Bindable var store: CompanionStore
    @State private var destination: RemoteToolDestination?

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

                        Button { store.isFieldScanPresented = true } label: {
                            card("Field scan", "Find the field with your camera", "viewfinder")
                        }
                        .buttonStyle(.plain)
                        NavigationLink {
                            RobotStudio(store: store)
                        } label: {
                            card("Robot & AprilTags", "Set up tags or view Hub in 3D", "cube")
                        }
                        .buttonStyle(.plain)
                        NavigationLink {
                            TagPrintView(store: store)
                        } label: {
                            card("Print tags", "AirPrint or share a full-size PDF", "printer")
                        }
                        .buttonStyle(.plain)
                    }

                    // REQUIRES HUB (supported remote tools only)
                    VStack(alignment: .leading, spacing: 10) {
                        Text("REQUIRES HUB")
                            .font(.caption.weight(.semibold))
                            .foregroundStyle(palette.muted)

                        VStack(spacing: 0) {
                            remoteTool(.batches, "Simulation jobs", "square.stack.3d.up", "\(store.jobs?.count ?? store.batches.count)")
                            Divider().padding(.leading, 16)
                            remoteTool(.liveSessions, "Watch sessions", "play.rectangle", "\(store.sessions.count)")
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
                        OztonList { SessionListSectionView(store: store) }
                            .navigationTitle("Watch sessions")
                    case .batches:
                        SimulationJobs(store: store)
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

    private func card(_ title: String, _ detail: String, _ icon: String) -> some View {
        HStack(spacing: 14) {
            Image(systemName: icon).font(.title2).foregroundStyle(palette.accent)
                .frame(width: 44, height: 44)
                .background(palette.accent.opacity(0.12), in: .rect(cornerRadius: 12))
            VStack(alignment: .leading, spacing: 4) {
                Text(title).font(.headline).foregroundStyle(palette.text)
                Text(detail).font(.subheadline).foregroundStyle(palette.muted)
            }
            Spacer(minLength: 0)
            Image(systemName: "chevron.right").font(.footnote.bold()).foregroundStyle(palette.muted)
        }
        .padding(16)
        .background(palette.panel, in: .rect(cornerRadius: 16))
        .accessibilityElement(children: .combine)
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
