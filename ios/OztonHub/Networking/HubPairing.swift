import Foundation
import Security

/// Keep the installation ID with its credentials so a backup restored on another phone
/// can't impersonate this camera. Never overwrite an unreadable or locked Keychain item.
struct HubPairing {
    private struct Entry: Codable {
        let url: String
        let token: String
        let fingerprint: String

        init(_ configuration: CompanionConfiguration) throws {
            guard let pin = configuration.tlsPin else { throw CompanionError.invalidFingerprint }
            url = configuration.baseURL.absoluteString
            token = configuration.token
            fingerprint = pin.fingerprintDigest.map { String(format: "%02x", $0) }.joined()
        }

        func configuration() throws -> CompanionConfiguration {
            guard !fingerprint.isEmpty else { throw CompanionError.invalidFingerprint }
            return try CompanionConfiguration(rawBaseURL: url, rawToken: token, rawFingerprint: fingerprint)
        }
    }

    private struct Directory: Codable {
        let phone: UUID
        let hubs: [Entry]
    }

    private static var query: [String: Any] {
        [
            kSecClass as String: kSecClassGenericPassword,
            kSecAttrService as String: "org.ozton.companion",
            kSecAttrAccount as String: "paired-hub"
        ]
    }

    private let phone: UUID
    var cameraID: String { phone.uuidString.lowercased() }
    private(set) var hubs: [CompanionConfiguration]

    init(data: Data? = nil) throws {
        guard let data else {
            phone = UUID()
            hubs = []
            return
        }
        let decoder = JSONDecoder()
        if let directory = try? decoder.decode(Directory.self, from: data) {
            phone = directory.phone
            hubs = try directory.hubs.map { try $0.configuration() }
        } else {
            phone = UUID()
            hubs = [try decoder.decode(Entry.self, from: data).configuration()]
        }
    }

    mutating func remember(_ configuration: CompanionConfiguration) throws {
        guard configuration.tlsPin != nil else { throw CompanionError.invalidFingerprint }
        forget(configuration.baseURL)
        hubs.insert(configuration, at: 0)
    }

    mutating func forget(_ url: URL) {
        hubs.removeAll { $0.baseURL == url }
    }

    func encoded() throws -> Data {
        try JSONEncoder().encode(Directory(phone: phone, hubs: try hubs.map(Entry.init)))
    }

    static func load() throws -> HubPairing {
        var request = query
        request[kSecReturnData as String] = true
        var item: CFTypeRef?
        let status = SecItemCopyMatching(request as CFDictionary, &item)
        if status == errSecItemNotFound { return try HubPairing() }
        guard status == errSecSuccess, let data = item as? Data else { throw CompanionError.invalidResponse }
        let pairing = try HubPairing(data: data)
        if (try? JSONDecoder().decode(Entry.self, from: data)) != nil {
            try pairing.save()
        }
        return pairing
    }

    func save() throws {
        let attributes: [String: Any] = [
            kSecValueData as String: try encoded(),
            kSecAttrAccessible as String: kSecAttrAccessibleWhenUnlockedThisDeviceOnly
        ]
        let query = Self.query
        var status = SecItemUpdate(query as CFDictionary, attributes as CFDictionary)
        if status == errSecItemNotFound {
            status = SecItemAdd(query.merging(attributes) { _, new in new } as CFDictionary, nil)
        }
        guard status == errSecSuccess else { throw CompanionError.invalidResponse }
    }
}

struct CompanionPairingCode: Sendable, CustomDebugStringConvertible {
    let configuration: CompanionConfiguration
    let fingerprint: String?

    private struct Payload: Decodable {
        let kind: String
        let version: Int
        let url: String
        let token: String
        let fingerprint: String?
    }

    init?(scanned text: String) {
        guard text.utf8.count <= 512,
              let payload = try? JSONDecoder().decode(Payload.self, from: Data(text.utf8)),
              payload.kind == "ozton-hub-pairing",
              payload.version == 1,
              payload.token.utf8.count == 48,
              payload.token.utf8.allSatisfy({ (48...57).contains($0) || (97...102).contains($0) }),
              let config = try? CompanionConfiguration(
                  rawBaseURL: payload.url, rawToken: payload.token, rawFingerprint: payload.fingerprint ?? ""
              ),
              let port = config.baseURL.port, (1...65535).contains(port),
              config.baseURL.path.isEmpty,
              !CompanionProtocol.isLoopback(config.baseURL) else { return nil }

        switch config.baseURL.scheme {
        case "https" where config.tlsPin != nil:
            break
        case "http" where payload.fingerprint == nil:
            // URL normalization and the loopback check restrict this to numeric Tailscale hosts.
            break
        default:
            return nil
        }
        self.configuration = config
        self.fingerprint = payload.fingerprint
    }

    var debugDescription: String { "CompanionPairingCode(<redacted>)" }
}
