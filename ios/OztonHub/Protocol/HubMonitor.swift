import Foundation

struct HubBatch: Identifiable, Codable, Hashable, Sendable {
    let id: String
    let route: String
    let field: String
    let state: String
    let total: Int
    let finished: Int
    let passed: Int
    let failed: Int
}

struct ReadinessTrial: Decodable, Sendable {
    let variant: String
}

struct SeedResult: Identifiable, Decodable, Sendable {
    let trial: ReadinessTrial?
    let id: Int
    let seed: UInt64
    let completed: Bool
    let success: Bool?
    let seconds: Double
    let route: String?
    let candidate: Int?
    let issues: [String]
    let captures: Int?
    let releases: Int?
    let contacts: Int?
    let pose: [Double]?

    var seedLabel: String {
        let label = "Seed \(String(seed))"
        if let trial { return "\(label) · \(trial.variant.capitalized)" }
        return label
    }

    var outcome: String {
        if let success { return success ? "Passed" : "Failed" }
        return completed ? "Completed" : "Stopped"
    }
}

struct FieldSnapshot: Decodable, Sendable {
    let seconds: Double
    let duration: Double
    let pose: [Double]?
    let source: String?
}

struct SimulationJob: Identifiable, Codable, Hashable, Sendable {
    let id: String
    let label: String
    let state: String
    let kind: String
    let completed: Int
    let total: Int
    let passed: Int
    let failed: Int
    let activeWorkers: Int
    let eta: Double?
    let lastError: String?
    var active: Bool { state == "queued" || state == "running" }

    enum CodingKeys: String, CodingKey {
        case id, label, state, kind, completed, total, passed, failed
        case activeWorkers = "active_workers"
        case eta = "eta_s"
        case lastError = "last_error"
    }
}

struct JobReport: Decodable, Sendable {
    struct Worker: Identifiable, Decodable, Sendable {
        let index: Int
        let trial: ReadinessTrial?
        let seed: UInt64
        let route: String
        let candidate: Int
        let seconds: Double?
        let pose: [Double]?
        var id: Int { index }
    }

    struct Readiness: Decodable, Sendable {
        let nominalPassRate: Double?
        let perturbedPassRate: Double?
        let retentionRate: Double?

        enum CodingKeys: String, CodingKey {
            case nominalPassRate = "nominal_pass_rate"
            case perturbedPassRate = "perturbed_pass_rate"
            case retentionRate = "retention_rate"
        }
    }

    struct Rank: Decodable, Sendable {
        let readiness: Readiness?
        let route: String
        let candidate: Int
        let params: [String: String]
        let runs: Int
        let passed: Int
        let failed: Int
        let meanScore: Double?

        enum CodingKeys: String, CodingKey {
            case route, candidate, params, runs, passed, failed, readiness
            case meanScore = "mean_score"
        }
    }

    let workers: [Worker]
    let runs: [SeedResult]
    let leaderboard: [Rank]
    let failureCounts: [String: Int]

    enum CodingKeys: String, CodingKey {
        case workers, runs, leaderboard
        case failureCounts = "failure_counts"
    }
}
