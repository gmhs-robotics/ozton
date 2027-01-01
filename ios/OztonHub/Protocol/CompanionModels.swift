import Foundation

/// Connection credentials for a private Ozton Hub instance.
///
/// The pairing token is intentionally redacted from `description` and `debugDescription`
/// so credentials are never accidentally emitted to logs or diagnostics.
struct CompanionConfiguration: Sendable, CustomStringConvertible, CustomDebugStringConvertible {
    let baseURL: URL
    let token: String
    let tlsPin: CompanionTLSPin?

    init(baseURL: URL, token: String) throws(CompanionError) {
        try self.init(rawBaseURL: baseURL.absoluteString, rawToken: token)
    }

    init(rawBaseURL: String, rawToken: String, rawFingerprint: String = "") throws(CompanionError) {
        let normalizedURL = try CompanionProtocol.normalizeBaseURL(rawBaseURL)
        let trimmedToken = rawToken.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmedToken.isEmpty else { throw .emptyToken }
        let fingerprint = rawFingerprint.trimmingCharacters(in: .whitespacesAndNewlines)
        if fingerprint.isEmpty {
            tlsPin = nil
        } else {
            guard let pin = CompanionTLSPin(url: normalizedURL, fingerprint: fingerprint) else {
                throw .invalidFingerprint
            }
            tlsPin = pin
        }
        self.baseURL = normalizedURL
        self.token = trimmedToken
    }

    var description: String {
        "CompanionConfiguration(baseURL: \(baseURL.absoluteString), token: <redacted>)"
    }

    var debugDescription: String {
        description
    }
}

/// Source kind reported by `GET /v1/status`.
///
/// Unknown values are preserved rather than failing decoding so additive protocol
/// updates remain compatible with this client.
enum SessionKind: Hashable, Codable, Sendable {
    case usb
    case replay
    case simulation
    case camera
    case unknown(String)

    init(from decoder: any Decoder) throws {
        let container = try decoder.singleValueContainer()
        let rawValue = try container.decode(String.self)
        switch rawValue {
        case "usb": self = .usb
        case "replay": self = .replay
        case "simulation": self = .simulation
        case "camera": self = .camera
        default: self = .unknown(rawValue)
        }
    }

    func encode(to encoder: any Encoder) throws {
        var container = encoder.singleValueContainer()
        try container.encode(rawValue)
    }

    var rawValue: String {
        switch self {
        case .usb: "usb"
        case .replay: "replay"
        case .simulation: "simulation"
        case .camera: "camera"
        case .unknown(let value): value
        }
    }

    var displayLabel: String {
        switch self {
        case .usb: "USB"
        case .replay: "Replay"
        case .simulation: "Simulation"
        case .camera: "Camera"
        case .unknown(let value): value.capitalized
        }
    }
}

/// Read-only session descriptor returned by `GET /v1/status`.
struct HubSession: Identifiable, Hashable, Codable, Sendable {
    let id: UInt64
    let title: String
    let kind: SessionKind
    var playing: Bool?
}

/// One pending connection on the paired desktop.
struct MCPRequest: Identifiable, Hashable, Codable, Sendable {
    let id: String
    let client: String
    let readOnly: Bool

    enum CodingKeys: String, CodingKey {
        case id, client
        case readOnly = "read_only"
    }
}

/// Includes robot-mounted AprilTags configured in Ozton Hub so field scanning can
/// automatically match the robot's pose against tags placed on the 3D robot model.
struct HubStatus: Hashable, Codable, Sendable {
    let schemaVersion: Int
    let sessions: [HubSession]
    let batches: [HubBatch]?
    let jobs: [SimulationJob]?
    var mcpRequests: [MCPRequest]?
    let robotTag: ChassisTagMount?
    let robotTags: [ChassisTagMount]?
    var robotRevision: UInt64?
    var motion: Bool?
    var paper: Bool?
    var streaming: Bool?
    var controls: Bool?
    var agents: [ConnectedAgent]?
    var cameraSequence: UInt64?

    enum CodingKeys: String, CodingKey {
        case schemaVersion = "schema_version"
        case cameraSequence = "camera_sequence"
        case sessions, batches, jobs, motion, paper, streaming, controls, agents
        case mcpRequests = "mcp_requests"
        case robotTag = "robot_tag"
        case robotTags = "robot_tags"
        case robotRevision = "robot_revision"
    }

    init(
        schemaVersion: Int,
        sessions: [HubSession],
        robotTag: ChassisTagMount? = nil,
        robotTags: [ChassisTagMount]? = nil
    ) {
        self.schemaVersion = schemaVersion
        self.sessions = sessions
        self.batches = nil
        self.jobs = nil
        self.robotTag = robotTag
        self.robotTags = robotTags
    }

    /// All valid robot tag mounts published by Hub, preferring `robot_tags` and
    /// falling back to legacy single `robot_tag`.
    var validRobotTags: [ChassisTagMount] {
        let source = (robotTags?.isEmpty == false ? robotTags : nil) ?? robotTag.map { [$0] } ?? []
        var seen = Set<UInt32>()
        return source.filter { $0.isValid && seen.insert($0.id).inserted }
    }
}

struct FieldMapIdentity: Hashable, Codable, Sendable {
    let id: String
    let revision: Int
}

/// Camera basis and normalized upright camera intrinsics for Hub 3D view alignment.
///
/// Direction vectors are unit and perpendicular in Ozton field `(right, forward, up)`
/// order. `fx` and `cx` are fractions of the upright image width. `fy` and
/// `cy` are fractions of its height, measured from the top-left corner.
struct PoseProjection: Hashable, Codable, Sendable {
    let frameSequence: UInt64?
    let heightM: Double
    let forward: [Double]
    let up: [Double]
    let fx: Double
    let fy: Double
    let cx: Double
    let cy: Double
    var fieldMap: FieldMapIdentity? = nil
    var imageAspectRatio: Double? = nil

    enum CodingKeys: String, CodingKey {
        case fieldMap = "field_map"
        case frameSequence = "frame_sequence"
        case imageAspectRatio = "image_aspect_ratio"
        case heightM = "height_m"
        case forward
        case up
        case fx
        case fy
        case cx
        case cy
    }

    var isValid: Bool {
        guard frameSequence.map({ $0 >= 1 }) ?? (imageAspectRatio != nil),
              imageAspectRatio.map({ $0.isFinite && $0 > 0 }) ?? true,
              heightM.isFinite, heightM > 0, heightM <= 5.0,
              forward.count == 3, up.count == 3,
              forward.allSatisfy(\.isFinite), up.allSatisfy(\.isFinite),
              fx.isFinite, fy.isFinite, fx > 0, fy > 0,
              cx.isFinite, cy.isFinite, cx >= 0, cx <= 1, cy >= 0, cy <= 1
        else {
            return false
        }
        let fwdNorm = sqrt(forward.reduce(0.0) { $0 + $1 * $1 })
        let upNorm = sqrt(up.reduce(0.0) { $0 + $1 * $1 })
        let dot = forward[0] * up[0] + forward[1] * up[1] + forward[2] * up[2]
        return abs(fwdNorm - 1.0) <= 1e-3 && abs(upNorm - 1.0) <= 1e-3 && abs(dot) <= 1e-3
    }
}

/// External comparison pose observation inside `POST /v1/cameras/{id}/poses`.
///
/// Coordinates use meters and radians with origin at field center, +x right,
/// +y forward, and zero heading facing forward (positive turns left).
struct PoseObservation: Hashable, Codable, Sendable {
    let sequence: UInt64
    let xM: Double
    let yM: Double
    let headingRad: Double
    let projection: PoseProjection?
    let viewpoint: PoseProjection?
    let captureTimeUnixUs: Int64?
    let fieldMap: FieldMapIdentity?
    var robotReference: RobotReference?

    init(
        sequence: UInt64,
        xM: Double,
        yM: Double,
        headingRad: Double,
        projection: PoseProjection? = nil,
        viewpoint: PoseProjection? = nil,
        captureTimeUnixUs: Int64? = nil,
        fieldMap: FieldMapIdentity? = nil,
        robotReference: RobotReference? = nil
    ) {
        self.sequence = sequence
        self.xM = xM
        self.yM = yM
        self.headingRad = headingRad
        self.projection = projection
        self.viewpoint = viewpoint
        self.captureTimeUnixUs = captureTimeUnixUs
        self.fieldMap = fieldMap
        self.robotReference = robotReference
    }

    enum CodingKeys: String, CodingKey {
        case sequence
        case xM = "x_m"
        case yM = "y_m"
        case headingRad = "heading_rad"
        case projection
        case viewpoint
        case captureTimeUnixUs = "capture_time_unix_us"
        case fieldMap = "field_map"
        case robotReference = "robot_reference"
    }
}

struct PoseBatch: Codable, Sendable {
    let poses: [PoseObservation]

    var isValid: Bool {
        guard (1...CompanionProtocol.maxPosesPerBatch).contains(poses.count),
              let map = poses.first?.fieldMap else { return false }
        var previousSequence: UInt64 = 0
        var previousExposure: Int64 = 0
        for pose in poses {
            guard pose.sequence > previousSequence, pose.fieldMap == map,
                  let exposure = pose.captureTimeUnixUs, exposure > previousExposure, exposure <= (1 << 53),
                  pose.projection.map({ $0.isValid && $0.fieldMap == map }) ?? true,
                  pose.robotReference.map({ $0.captureUnixUs == exposure }) ?? true else { return false }
            previousSequence = pose.sequence
            previousExposure = exposure
        }
        return true
    }
}

/// Sanitized client and validation errors. None of these cases contain the pairing token.
enum CompanionError: Error, LocalizedError, Equatable, Sendable {
    case invalidBaseURL(String)
    case emptyToken
    case invalidFingerprint
    case untrustedHubCertificate
    case invalidCameraID
    case invalidDiagnosticBatch
    case invalidPoseBatch
    case expiredPose
    case rateLimitedLocally
    case invalidResponse
    case unauthorized(statusCode: Int)
    case staleSequence
    case capacityExceeded
    case redirectBlocked(statusCode: Int)
    case serverError(statusCode: Int)
    case networkFailure(String)
    case decodingFailure(String)

    var errorDescription: String? {
        switch self {
        case .invalidBaseURL(let message):
            message
        case .emptyToken:
            "Enter the Hub pairing token."
        case .invalidFingerprint:
            "For a private IPv4 HTTPS Hub URL, enter the listener fingerprint as 64 lowercase hex characters."
        case .untrustedHubCertificate:
            "Hub certificate did not match this pairing. Check the HTTPS address and fingerprint in Hub."
        case .invalidCameraID:
            "Camera ID must be 1–64 ASCII letters, digits, underscores, or hyphens."
        case .invalidDiagnosticBatch:
            "Diagnostic batches require 1–16 events and must fit within 8 KiB."
        case .invalidPoseBatch:
            "Pose batches require 1–16 ordered, timestamped poses with a field map and must fit within 32 KiB."
        case .expiredPose:
            "The pose expired before it could be sent."
        case .rateLimitedLocally:
            "Status polling is limited to once per second."
        case .invalidResponse:
            "Hub returned an unexpected non-HTTP response."
        case .unauthorized(let statusCode):
            "Hub rejected authorization (HTTP \(statusCode)). Check the pairing token."
        case .staleSequence:
            "Hub rejected a stale sequence number (HTTP 409). Reconnect to refresh the camera sequence."
        case .capacityExceeded:
            "Hub camera publisher limit reached (HTTP 429). Up to 8 concurrent publishers are supported."
        case .redirectBlocked(let statusCode):
            "Blocked HTTP redirect (\(statusCode)) to protect pairing token and frame data."
        case .serverError(let statusCode):
            "Hub returned HTTP \(statusCode)."
        case .networkFailure(let message):
            "Network error: \(message)"
        case .decodingFailure(let message):
            "Invalid Hub response format: \(message)"
        }
    }

    /// True when the current pairing token or publisher UUID cannot recover without user action.
    var stopsPublishing: Bool {
        switch self {
        case .unauthorized, .staleSequence, .redirectBlocked, .untrustedHubCertificate:
            true
        default:
            false
        }
    }

    /// True when the Hub rejected the pairing token.
    var isAuthorizationFailure: Bool {
        if case .unauthorized = self { return true }
        return false
    }
}

struct ConnectedAgent: Identifiable, Hashable, Codable, Sendable {
    let id: Int
    let client: String
    let working: Bool
    let readOnly: Bool
    enum CodingKeys: String, CodingKey {
        case id, client, working
        case readOnly = "read_only"
    }
}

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
