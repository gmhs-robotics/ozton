import SwiftUI

struct BatchListView: View {
    let store: CompanionStore

    var body: some View {
        OztonList {
            if !store.isConnected || store.batches.isEmpty {
                ContentUnavailableView(
                    "No batches", systemImage: "square.stack.3d.up",
                    description: Text("Connect to Hub and run behavior tests in the current project.")
                )
            } else {
                ForEach(store.batches) { batch in
                    NavigationLink {
                        BatchResults(store: store, id: batch.id)
                    } label: {
                        BatchProgress(batch: batch)
                    }
                }
            }
        }
        .navigationTitle("Simulation batches")
    }
}

private struct BatchProgress: View {
    let batch: HubBatch

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            Text(batch.route).font(.headline)
            Text("\(batch.field) · \(batch.state.capitalized)").foregroundStyle(.secondary)
            ProgressView(value: Double(batch.finished), total: Double(batch.total))
                .accessibilityLabel("Runs finished")
            Text("\(batch.finished) of \(batch.total) · \(batch.passed) passed · \(batch.failed) failed")
                .font(.subheadline.monospacedDigit())
        }
        .padding(.vertical, 4)
    }
}

private struct BatchResults: View {
    let store: CompanionStore
    let id: String
    @Environment(\.scenePhase) private var phase
    @State private var offset = 0
    @State private var runs: [SeedResult] = []
    @State private var failed = false
    @State private var retry = 0

    private var batch: HubBatch? {
        store.isConnected ? store.batches.first { $0.id == id } : nil
    }

    var body: some View {
        OztonList {
            if let batch {
                BatchProgress(batch: batch)
                Section("Runs in finish order") {
                    if failed {
                        Button("Retry loading results") { retry += 1 }
                    } else if runs.isEmpty {
                        Text(batch.state == "error" ? "Batch stopped before reporting results." : "Waiting for results…")
                    }
                    ForEach(runs) { run in
                        NavigationLink {
                            SeedDetails(store: store, run: run)
                        } label: {
                            VStack(alignment: .leading) {
                                Text(run.seedLabel).monospacedDigit()
                                Text("\(run.outcome) · \(run.seconds, format: .number) s")
                                    .foregroundStyle(.secondary)
                            }
                        }
                    }
                }
                if offset > 0 {
                    Button("Previous runs") { changePage(to: max(0, offset - 32)) }
                }
                if offset + runs.count < batch.finished && !runs.isEmpty {
                    Button("Next runs") { changePage(to: offset + runs.count) }
                }
            } else {
                ContentUnavailableView("Batch unavailable", systemImage: "network.slash")
            }
        }
        .navigationTitle("Batch results")
        .navigationBarTitleDisplayMode(.inline)
        .task(id: [offset, batch?.finished ?? -1, phase == .active ? 1 : 0, retry]) {
            guard phase == .active, let batch, batch.finished > offset + runs.count, runs.count < 32 else { return }
            do {
                let page: [SeedResult] = try await store.monitor("batches/\(id)/\(offset)")
                try Task.checkCancellation()
                runs = page
                failed = false
            } catch {
                if !Task.isCancelled { failed = true }
            }
        }
    }

    private func changePage(to start: Int) {
        runs = []
        failed = false
        offset = start
    }
}

struct SeedDetails: View {
    let store: CompanionStore
    let run: SeedResult

    var body: some View {
        OztonList {
            LabeledContent("Seed", value: String(run.seed))
            if let trial = run.trial { LabeledContent("Trial", value: trial.variant.capitalized) }
            LabeledContent("Result", value: run.outcome)
            LabeledContent("Duration", value: "\(run.seconds.formatted()) s")
            if let contacts = run.contacts { LabeledContent("Contacts", value: String(contacts)) }
            if let captures = run.captures { LabeledContent("Captures", value: String(captures)) }
            if let releases = run.releases { LabeledContent("Releases", value: String(releases)) }
            if !run.issues.isEmpty {
                Section("Issues") {
                    ForEach(run.issues.indices, id: \.self) { index in Text(run.issues[index]) }
                }
            }
            if let pose = run.pose {
                Section("Final position") { RobotPosition(store: store, pose: pose) }
            }
        }
        .navigationTitle("Run details")
    }
}
