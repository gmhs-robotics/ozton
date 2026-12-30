import SwiftUI

struct MCPApprovals: View {
    @Environment(\.oztonPalette) private var palette
    let store: CompanionStore

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("MCP CONNECTIONS")
                .font(.caption.weight(.semibold))
                .foregroundStyle(palette.muted)
                .accessibilityAddTraits(.isHeader)
            if let notice = store.decisionNotice {
                Text(notice).foregroundStyle(palette.text)
            }
            ForEach(store.mcpRequests) { request in
                ConnectionRequest(store: store, request: request)
            }
        }
    }
}

private struct ConnectionRequest: View {
    @Environment(\.oztonPalette) private var palette
    @Environment(\.dynamicTypeSize) private var typeSize
    @State private var confirming = false
    let store: CompanionStore
    let request: MCPRequest

    private var access: String {
        request.readOnly
            ? "Read the workspace."
            : "Open and edit projects, control replay and run simulations."
    }

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            Text(verbatim: request.client)
                .font(.headline)
                .foregroundStyle(palette.text)
            Text("Self-reported client name")
                .font(.caption)
                .foregroundStyle(palette.muted)
            Text(access).foregroundStyle(palette.text)
            if store.decidingRequest == request.id {
                ProgressView("Sending decision…").frame(minHeight: 44)
            } else {
                let layout = typeSize.isAccessibilitySize
                    ? AnyLayout(VStackLayout(spacing: 8))
                    : AnyLayout(HStackLayout(spacing: 12))
                layout {
                    Button(role: .destructive) {
                        submit(false)
                    } label: {
                        Text("Deny").frame(maxWidth: .infinity, minHeight: 44)
                    }
                    .buttonStyle(.bordered)
                    .accessibilityLabel("Deny \(request.client)")
                    Button {
                        confirming = true
                    } label: {
                        Text("Allow…").frame(maxWidth: .infinity, minHeight: 44)
                    }
                    .buttonStyle(.borderedProminent)
                    .accessibilityLabel("Allow \(request.client)")
                }
                .disabled(store.decidingRequest != nil)
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding(16)
        .background(palette.panel, in: .rect(cornerRadius: 16))
        .alert("Allow this connection?", isPresented: $confirming) {
            Button("Cancel", role: .cancel) {}
            Button("Allow") { submit(true) }
        } message: {
            Text("\(request.client) on \(store.connectedHostDisplay)\n\n\(access) Access continues across projects until this client disconnects.")
        }
    }

    private func submit(_ allow: Bool) {
        Task { await store.decide(request, allow: allow) }
    }
}
