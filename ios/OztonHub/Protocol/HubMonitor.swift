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

struct SeedResult: Identifiable, Decodable, Sendable {
    let id: Int
    let seed: UInt64
    let completed: Bool
    let success: Bool?
    let seconds: Double
    let issues: [String]
    let captures: Int?
    let releases: Int?
    let contacts: Int?
    let pose: [Double]?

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
