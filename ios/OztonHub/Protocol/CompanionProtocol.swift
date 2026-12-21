import Darwin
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

    static let maxPosesPerBatch = 16
    static let maxPoseBatchBytes = 32 * 1024
    static let maxDiagnosticEvents = 16
    static let maxDiagnosticBatchBytes = 8 * 1024
    static let maxFrameBytes = 1_048_576
    static let maxFrameDimension = 1280
    static let targetFramesPerSecond: Double = 5.0
    static let minimumFrameInterval: TimeInterval = 1.0 / targetFramesPerSecond
    static let minimumStatusPollInterval: TimeInterval = 1.0
    static let defaultStatusPollInterval: TimeInterval = 1.5
    static let statusRequestTimeout: TimeInterval = 3.0
    static let frameRequestTimeout: TimeInterval = 2.0
    static let poseRequestTimeout: TimeInterval = 2.0
    static let maxPoseStaleness: TimeInterval = 2.0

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
    /// Plaintext `http://` is restricted strictly to loopback (`localhost`, `127.0.0.0/8`,
    /// `::1`) or numeric Tailscale addresses (`100.64.0.0/10` or `fd7a:115c:a1e0::/48`).
    /// `https://` URLs remain permitted under standard TLS validation.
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

        if scheme == "http" && !isAllowedPlaintextHost(host) {
            throw .invalidBaseURL(
                "Plaintext http:// is allowed only for loopback (127.0.0.1, ::1, localhost) or numeric Tailscale IPs (100.64.0.0/10, fd7a:115c:a1e0::/48). Use https:// otherwise."
            )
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

    static func posesURL(baseURL: URL, cameraID: String) throws(CompanionError) -> URL {
        let validID = try validateCameraID(cameraID)
        return baseURL.appending(path: "v1/cameras/\(validID)/poses")
    }

    /// Returns true if the URL host is loopback (`localhost`, `127.0.0.0/8`, `::1`).
    static func isLoopback(_ url: URL) -> Bool {
        guard let host = url.host else { return false }
        return isLoopbackHost(host)
    }

    /// Returns true if `host` is permitted for plaintext `http://` transport.
    static func isAllowedPlaintextHost(_ rawHost: String) -> Bool {
        isLoopbackHost(rawHost) || isNumericTailscaleHost(rawHost)
    }

    private static func unbracketedHost(_ rawHost: String) -> String {
        let lower = rawHost.lowercased()
        if lower.hasPrefix("[") && lower.hasSuffix("]") {
            return String(lower.dropFirst().dropLast())
        }
        return lower
    }

    private static func isLoopbackHost(_ rawHost: String) -> Bool {
        let host = unbracketedHost(rawHost)
        if host == "localhost" { return true }
        if let ipv4 = parseIPv4(host) {
            return ipv4[0] == 127
        }
        if let ipv6 = parseIPv6(host) {
            return ipv6.dropLast().allSatisfy { $0 == 0 } && ipv6.last == 1
        }
        return false
    }

    private static func isNumericTailscaleHost(_ rawHost: String) -> Bool {
        let host = unbracketedHost(rawHost)
        if let ipv4 = parseIPv4(host) {
            // Tailscale CGNAT range: 100.64.0.0/10 (100.64.0.0 – 100.127.255.255).
            return ipv4[0] == 100 && (64...127).contains(ipv4[1])
        }
        if let ipv6 = parseIPv6(host) {
            // Tailscale ULA prefix: fd7a:115c:a1e0::/48.
            return ipv6[0] == 0xFD
                && ipv6[1] == 0x7A
                && ipv6[2] == 0x11
                && ipv6[3] == 0x5C
                && ipv6[4] == 0xA1
                && ipv6[5] == 0xE0
        }
        return false
    }

    static func isPrivateIPv4Host(_ host: String) -> Bool {
        guard let octets = parseIPv4(host), octets.map(String.init).joined(separator: ".") == host else {
            return false
        }
        return octets[0] == 10 ||
            (octets[0] == 172 && (16...31).contains(octets[1])) ||
            (octets[0] == 192 && octets[1] == 168)
    }

    private static func parseIPv4(_ host: String) -> [UInt8]? {
        var addr = in_addr()
        guard inet_pton(AF_INET, host, &addr) == 1 else { return nil }
        return withUnsafeBytes(of: &addr) { Array($0) }
    }

    private static func parseIPv6(_ host: String) -> [UInt8]? {
        var addr = in6_addr()
        guard inet_pton(AF_INET6, host, &addr) == 1 else { return nil }
        return withUnsafeBytes(of: &addr) { Array($0) }
    }
}
