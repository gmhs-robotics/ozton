import SwiftUI

/// Hub tab per Ozton Design Contract v2.1 Plate 3.
/// Separates the desktop Hub connection from the desktop USB session list.
struct HubWorkspaceView: View {
    @Environment(\.oztonPalette) private var palette
    @Bindable var store: CompanionStore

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

                    Text("Hub")
                        .font(.largeTitle.weight(.bold))
                        .foregroundStyle(palette.text)

                    if store.isConnected {
                        connectedOverview
                    } else {
                        Button {
                            store.isHubSheetPresented = true
                        } label: {
                            Label(store.canRetry ? "Reconnecting to Hub…" : "Connect to Hub", systemImage: "desktopcomputer")
                                .frame(maxWidth: .infinity, minHeight: 52)
                        }
                        .buttonStyle(.bordered)
                        if let message = store.statusErrorMessage { Text(message) }
                    }
                }
                .padding(.horizontal, 16)
                .padding(.top, 8)
                .padding(.bottom, 24)
            }
            .background(palette.bg.ignoresSafeArea())
            .toolbar(.hidden, for: .navigationBar)
        }
        .id(store.selectedHub)
    }

    private var connectedOverview: some View {
        VStack(alignment: .leading, spacing: 24) {
            if !store.mcpRequests.isEmpty || store.decisionNotice != nil {
                MCPApprovals(store: store)
            }

            VStack(alignment: .leading, spacing: 10) {
                Text("CONNECTION")
                    .font(.caption.weight(.semibold))
                    .foregroundStyle(palette.muted)
                Button {
                    store.isHubSheetPresented = true
                } label: {
                    HStack {
                        VStack(alignment: .leading, spacing: 4) {
                            Text(store.connectedHostDisplay)
                                .font(.headline)
                                .foregroundStyle(palette.text)
                            Text("Connected  ·  Private network")
                                .font(.subheadline)
                                .foregroundStyle(palette.muted)
                        }
                        Spacer()
                        Image(systemName: "chevron.right")
                            .foregroundStyle(palette.muted)
                    }
                    .padding(16)
                    .frame(minHeight: 84)
                    .background(palette.panel, in: RoundedRectangle(cornerRadius: 16))
                }
                .buttonStyle(.plain)
            }

            VStack(alignment: .leading, spacing: 10) {
                Text("SESSION")
                    .font(.caption.weight(.semibold))
                    .foregroundStyle(palette.muted)
                VStack(spacing: 0) {
                    NavigationLink {
                        OztonList { SessionListSectionView(store: store) }
                            .navigationTitle("Live sessions")
                            .toolbar(.visible, for: .navigationBar)
                    } label: {
                        infoRow(title: "Watch sessions", value: "\(store.sessions.count) open ›")
                    }
                    Divider().overlay(palette.border).padding(.leading, 16)
                    infoRow(title: "USB session", value: store.hasUsbSession ? "Open" : "None")
                }
                .background(palette.panel, in: RoundedRectangle(cornerRadius: 16))
            }

            NavigationLink {
                SimulationJobs(store: store)
                    .toolbar(.visible, for: .navigationBar)
            } label: {
                LabeledContent("Simulation jobs", value: "\(store.jobs?.filter(\.active).count ?? 0) active")
                    .frame(minHeight: 44)
                    .padding(.horizontal, 16)
                    .background(palette.panel, in: .rect(cornerRadius: 16))
            }

            NavigationLink {
                RobotStudio(store: store)
            } label: {
                VStack(alignment: .leading, spacing: 4) {
                    Label("Robot & AprilTags", systemImage: "cube").font(.headline)
                    Text(store.robotRevision == nil ? "No project geometry" : "3D model available")
                        .foregroundStyle(palette.text)
                    Text("\(store.syncedHubRobotTags.count) project tags")
                        .foregroundStyle(palette.muted)
                }
                .frame(maxWidth: .infinity, alignment: .leading)
                .padding(16)
                .background(palette.panel, in: .rect(cornerRadius: 16))
            }
            VStack(alignment: .leading, spacing: 10) {
                Text("REMOTE ACCESS").font(.caption.weight(.semibold)).foregroundStyle(palette.muted)
                VStack(spacing: 0) {
                    infoRow(title: "Local connection approvals", value: store.approvalsEnabled ? "Enabled" : "Off")
                    infoRow(title: "Playback and jobs", value: store.controls ? "Control" : "View only")
                    ForEach(store.agents) { agent in
                        Divider()
                        infoRow(title: agent.client, value: agent.working ? "Working" : "Connected")
                        Text(agent.readOnly ? "Read only" : "Read and write").font(.caption).foregroundStyle(palette.muted)
                    }
                }.background(palette.panel, in: .rect(cornerRadius: 16))
            }
            if let notice = store.pairingNotice { Text(notice) }
            Button("Disconnect") {
                store.disconnect()
            }
            .font(.headline)
            .foregroundStyle(palette.danger)
            .frame(minHeight: 44, alignment: .leading)
        }
    }

    private func infoRow(title: String, value: String) -> some View {
        HStack {
            Text(title)
                .font(.body)
                .foregroundStyle(palette.text)
            Spacer()
            Text(value)
                .font(.subheadline)
                .foregroundStyle(palette.muted)
        }
        .padding(.horizontal, 16)
        .frame(minHeight: 52)
    }
}
