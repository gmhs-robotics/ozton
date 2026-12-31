import SwiftUI

struct SimulationJobs: View {
    let store: CompanionStore

    var body: some View {
        if let jobs = store.jobs {
            OztonList {
                if jobs.isEmpty {
                    ContentUnavailableView("No simulations", systemImage: "square.stack.3d.up",
                        description: Text("Active workers and finished runs will appear here."))
                }
                section("In progress", jobs.filter(\.active))
                section("Recent", jobs.filter { !$0.active })
            }
            .navigationTitle("Simulation jobs")
        } else {
            BatchListView(store: store)
        }
    }

    @ViewBuilder private func section(_ title: String, _ jobs: [SimulationJob]) -> some View {
        if !jobs.isEmpty {
            Section(title) {
                ForEach(jobs) { job in
                    NavigationLink {
                        JobDetails(store: store, id: job.id)
                    } label: {
                        JobProgress(job: job)
                    }
                }
            }
        }
    }
}

private struct JobProgress: View {
    let job: SimulationJob

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            Text(job.label).font(.headline)
            Text("\(job.state.capitalized) · \(job.completed) of \(job.total) runs")
            ProgressView(value: Double(job.completed), total: Double(job.total))
                .accessibilityLabel("Runs finished")
            if job.active {
                Text("\(job.activeWorkers) active workers")
                if let eta = job.eta {
                    Text("About \(Duration.seconds(eta).formatted(.units(allowed: [.hours, .minutes, .seconds], width: .abbreviated))) left")
                }
            }
            Text("\(job.passed) passed · \(job.failed) failed · \(job.completed - job.passed - job.failed) ungraded")
                .foregroundStyle(.secondary)
        }
        .font(.subheadline.monospacedDigit())
        .padding(.vertical, 4)
    }
}

private struct JobDetails: View {
    let store: CompanionStore
    let id: String
    @Environment(\.scenePhase) private var phase
    @State private var report: JobReport?
    @State private var selected: Int?
    @State private var confirming = false
    @State private var cancellation: String?
    @State private var sample: FieldSnapshot?
    @State private var failed = false

    private var job: SimulationJob? {
        store.isConnected ? store.jobs?.first { $0.id == id } : nil
    }

    var body: some View {
        OztonList {
            if let job {
                JobProgress(job: job)
                if job.active, store.controls {
                    Button("Cancel job…", role: .destructive) { confirming = true }
                        .confirmationDialog("Cancel \(job.label)?", isPresented: $confirming, titleVisibility: .visible) {
                            Button("Cancel job", role: .destructive) {
                                Task {
                                    do {
                                        try await store.control(FieldControl(action: .cancel, job: id))
                                        cancellation = "Cancellation requested"
                                    } catch { cancellation = "Cancellation wasn’t confirmed." }
                                }
                            }
                            Button("Keep running", role: .cancel) {}
                        }
                    if let cancellation { Text(cancellation) }
                }
                if let message = job.lastError { Text(message).textSelection(.enabled) }
                if failed {
                    Label("Can’t refresh results. Retrying…", systemImage: "wifi.exclamationmark")
                }
                if let report {
                    if job.active { live(report.workers) }
                    results(report)
                } else {
                    ProgressView("Loading results")
                }
            } else {
                ContentUnavailableView("Job unavailable", systemImage: "network.slash")
            }
        }
        .navigationTitle("Simulation")
        .navigationBarTitleDisplayMode(.inline)
        .task(id: phase == .active ? job?.state : nil) {
            guard phase == .active, let job else { return }
            while !Task.isCancelled {
                do {
                    let value: JobReport = try await store.monitor("jobs/\(id)")
                    try Task.checkCancellation()
                    report = value
                    failed = false
                    if !job.active { return }
                } catch {
                    if Task.isCancelled { return }
                    failed = true
                }
                try? await Task.sleep(for: .seconds(failed ? 2 : 1))
            }
        }
    }

    @ViewBuilder private func live(_ workers: [JobReport.Worker]) -> some View {
        if let current = workers.first(where: { $0.id == selected }) ?? workers.first {
            Section("Live simulation") {
                Picker("Watch", selection: Binding(get: { current.id }, set: { selected = $0 })) {
                    ForEach(workers) { worker in
                        Text("\(worker.route) · Run \(worker.index + 1)").tag(worker.id)
                    }
                }
                Text("Seed \(String(current.seed)) · Candidate \(current.candidate + 1)")
                if let trial = current.trial { Text(trial.variant.capitalized) }
                if let seconds = sample?.seconds ?? current.seconds {
                    Text("\(seconds, format: .number.precision(.fractionLength(1))) s simulated").monospacedDigit()
                }
                if store.robotRevision != nil {
                    RobotViewer(store: store, tags: [], pose: current.pose, job: id, worker: current.index, onSample: { sample = $0 })
                        .id(current.index)
                        .onChange(of: current.index) { sample = nil }
                } else {
                    Label("Waiting for project geometry", systemImage: "cube")
                    if let pose = current.pose { RobotPosition(store: store, pose: pose, showModel: false) }
                }
            }
        }
    }

    @ViewBuilder private func results(_ report: JobReport) -> some View {
        if !report.leaderboard.isEmpty {
            Section("Leaderboard") {
                ForEach(report.leaderboard.indices, id: \.self) { i in
                    let rank = report.leaderboard[i]
                    VStack(alignment: .leading, spacing: 4) {
                        Text("\(rank.route) · Candidate \(rank.candidate + 1)").font(.headline)
                        Text("\(rank.runs) runs · \(rank.passed) passed · \(rank.failed) failed")
                        if let rates = rank.readiness,
                           let nominal = rates.nominalPassRate, let perturbed = rates.perturbedPassRate {
                            Text("Nominal \(nominal, format: .percent) · Perturbed \(perturbed, format: .percent)")
                            if let retained = rates.retentionRate {
                                Text("Retained \(retained, format: .percent) of nominal passes")
                            }
                        }
                        if let score = rank.meanScore { Text("Mean score \(score, format: .number)") }
                        ForEach(rank.params.keys.sorted(), id: \.self) { key in
                            LabeledContent(key, value: rank.params[key] ?? "")
                        }
                    }
                }
            }
        }
        if !report.failureCounts.isEmpty {
            Section("Failures") {
                ForEach(report.failureCounts.keys.sorted(), id: \.self) { key in
                    LabeledContent(key, value: String(report.failureCounts[key] ?? 0))
                }
            }
        }
        Section("Finished runs") {
            ForEach(report.runs) { run in
                NavigationLink {
                    SeedDetails(store: store, run: run)
                } label: {
                    VStack(alignment: .leading) {
                        Text("\(run.route ?? "Run") · \(run.outcome)")
                        Text("\(run.seedLabel) · Candidate \((run.candidate ?? 0) + 1)")
                            .font(.subheadline).foregroundStyle(.secondary)
                    }
                }
            }
        }
    }
}
