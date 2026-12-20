import Foundation

/// Connection credentials for a private Ozton Hub instance.
///
/// The pairing token is intentionally redacted from `description` and `debugDescription`
/// so credentials are never accidentally emitted to logs or diagnostics.
struct CompanionConfiguration: Sendable, CustomStringConvertible, CustomDebugStringConvertible {
    let baseURL: URL
    let token: String

    init(baseURL: URL, token: String) throws(CompanionError) {
        let normalizedURL = try CompanionProtocol.normalizeBaseURL(baseURL.absoluteString)
        let trimmedToken = token.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmedToken.isEmpty else {
            throw .emptyToken
        }
        self.baseURL = normalizedURL
        self.token = trimmedToken
    }

    init(rawBaseURL: String, rawToken: String) throws(CompanionError) {
        let normalizedURL = try CompanionProtocol.normalizeBaseURL(rawBaseURL)
        let trimmedToken = rawToken.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmedToken.isEmpty else {
            throw .emptyToken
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
}

/// Response body of `GET /v1/status`.
struct HubStatus: Hashable, Codable, Sendable {
    let schemaVersion: Int
    let sessions: [HubSession]

    enum CodingKeys: String, CodingKey {
        case schemaVersion = "schema_version"
        case sessions
    }
}

/// Optional external comparison pose observation for `POST /v1/cameras/{id}/pose`.
///
/// Coordinates use meters and radians with origin at field center, +x right,
/// +y forward, and zero heading facing forward (positive turns left).
/// Live publishing omits pose in this build until field alignment is validated.
struct PoseObservation: Hashable, Codable, Sendable {
    let sequence: UInt64
    let xM: Double
    let yM: Double
    let headingRad: Double

    enum CodingKeys: String, CodingKey {
        case sequence
        case xM = "x_m"
        case yM = "y_m"
        case headingRad = "heading_rad"
    }
}

/// Sanitized client and validation errors. None of these cases contain the pairing token.
enum CompanionError: Error, LocalizedError, Equatable, Sendable {
    case invalidBaseURL(String)
    case emptyToken
    case invalidCameraID
    case invalidSequence
    case invalidFrameSize(Int)
    case frameEncodingFailed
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
        case .invalidCameraID:
            "Camera ID must be 1–64 ASCII letters, digits, underscores, or hyphens."
        case .invalidSequence:
            "Sequence number must start at 1."
        case .invalidFrameSize(let byteCount):
            "Frame exceeds the 1 MiB limit (\(byteCount) bytes)."
        case .frameEncodingFailed:
            "Failed to encode camera frame as a bounded upright JPEG."
        case .rateLimitedLocally:
            "Status polling is limited to once per second."
        case .invalidResponse:
            "Hub returned an unexpected non-HTTP response."
        case .unauthorized(let statusCode):
            "Hub rejected authorization (HTTP \(statusCode)). Check the pairing token."
        case .staleSequence:
            "Hub rejected a stale sequence number (HTTP 409). Restart publisher with a new UUID."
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
        case .unauthorized, .staleSequence, .redirectBlocked:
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
