import SwiftUI

/// Hub tab per Ozton Design Contract v2.1 Plate 3.
/// Separates the desktop Hub connection from the robot USB link status.
struct HubWorkspaceView: View {
    @Environment(\.colorScheme) private var colorScheme
    @Bindable var store: CompanionStore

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

                    Text("Hub")
                        .font(.largeTitle.weight(.bold))
                        .foregroundStyle(palette.text)

                    if store.isConnected {
                        connectedOverview
                    } else {
                        Form {
                            ConnectionSectionView(store: store)
                        }
                        .scrollDisabled(true)
                        .frame(minHeight: 320)
                        .scrollContentBackground(.hidden)
                        .background(palette.panel, in: RoundedRectangle(cornerRadius: 16))
                    }
                }
                .padding(.horizontal, 16)
                .padding(.top, 8)
                .padding(.bottom, 24)
            }
            .background(palette.bg.ignoresSafeArea())
            .toolbar(.hidden, for: .navigationBar)
        }
    }

    private var connectedOverview: some View {
        VStack(alignment: .leading, spacing: 24) {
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
                    infoRow(title: "Sessions", value: "\(store.sessions.count) open")
                    Divider().overlay(palette.border).padding(.leading, 16)
                    infoRow(title: "Robot", value: store.hasUsbRobotLink ? "USB link" : "No USB link")
                    Divider().overlay(palette.border).padding(.leading, 16)
                    infoRow(
                        title: "Field map",
                        value: store.hubFieldMap.map { "\($0.id) · rev \($0.revision)" } ?? "—"
                    )
                }
                .background(palette.panel, in: RoundedRectangle(cornerRadius: 16))
            }

            Button("Disconnect") {
                store.disconnect(clearToken: false)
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
