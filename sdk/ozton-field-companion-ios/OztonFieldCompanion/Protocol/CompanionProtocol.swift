import Foundation

/// Constants and validation helpers for Ozton Field Companion protocol v1.
enum CompanionProtocol {
    static let schemaVersion = 1
    static let apiVersionPrefix = "/v1"
    static let authorizationHeader = "Authorization"
    static let contentTypeHeader = "Content-Type"
    static let sequenceHeader = "X-Ozton-Sequence"
    static let jpegContentType = "image/jpeg"
    static let jsonContentType = "application/json"

    static let maxFrameBytes = 1_048_576
    static let maxFrameDimension = 1280
    static let targetFramesPerSecond: Double = 5.0
    static let minimumFrameInterval: TimeInterval = 1.0 / targetFramesPerSecond
    static let minimumStatusPollInterval: TimeInterval = 1.0
    static let defaultStatusPollInterval: TimeInterval = 1.5
    static let statusRequestTimeout: TimeInterval = 3.0
    static let frameRequestTimeout: TimeInterval = 2.0
    static let poseRequestTimeout: TimeInterval = 2.0

    static let maxCameraIDLength = 64

    /// Generates a fresh lowercased UUID string suitable for a publisher restart.
    static func newCameraID() -> String {
        UUID().uuidString.lowercased()
    }

    /// Validates a protocol v1 camera ID: 1-64 ASCII letters, digits, underscores, or hyphens.
    static func validateCameraID(_ rawID: String) throws(CompanionError) -> String {
        guard !rawID.isEmpty, rawID.utf8.count <= maxCameraIDLength else {
            throw .invalidCameraID
        }
        let isValid = rawID.utf8.allSatisfy { byte in
            switch byte {
            case 48...57, 65...90, 97...122, 95, 45:
                return true
            default:
                return false
            }
        }
        guard isValid else {
            throw .invalidCameraID
        }
        return rawID
    }

    /// Parses and normalizes a user-supplied private Hub base URL.
    ///
    /// Accepts `http` or `https` URLs with a non-empty host and no embedded credentials,
    /// query parameters, or fragments. Trailing slashes are removed.
    static func normalizeBaseURL(_ rawValue: String) throws(CompanionError) -> URL {
        let trimmed = rawValue.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty,
              var components = URLComponents(string: trimmed),
              let scheme = components.scheme?.lowercased(),
              scheme == "http" || scheme == "https",
              let host = components.host,
              !host.isEmpty
        else {
            throw .invalidBaseURL("Enter a valid http:// or https:// Hub URL.")
        }

        guard components.user == nil, components.password == nil else {
            throw .invalidBaseURL("Hub URL must not contain embedded credentials.")
        }
        guard components.query == nil, components.fragment == nil else {
            throw .invalidBaseURL("Hub URL must not contain query parameters or fragments.")
        }

        components.scheme = scheme
        while components.path.hasSuffix("/") {
            components.path.removeLast()
        }

        guard let url = components.url else {
            throw .invalidBaseURL("Enter a valid http:// or https:// Hub URL.")
        }
        return url
    }

    static func statusURL(baseURL: URL) -> URL {
        baseURL.appending(path: "v1/status")
    }

    static func frameURL(baseURL: URL, cameraID: String) throws(CompanionError) -> URL {
        let validID = try validateCameraID(cameraID)
        return baseURL.appending(path: "v1/cameras/\(validID)/frame")
    }

    static func poseURL(baseURL: URL, cameraID: String) throws(CompanionError) -> URL {
        let validID = try validateCameraID(cameraID)
        return baseURL.appending(path: "v1/cameras/\(validID)/pose")
    }

    /// Returns true if the URL appears to target loopback rather than a mesh address.
    static func isLoopback(_ url: URL) -> Bool {
        guard let host = url.host?.lowercased() else { return false }
        return host == "localhost" || host == "127.0.0.1" || host == "::1"
    }
}
