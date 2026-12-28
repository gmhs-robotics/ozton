import Foundation
import Security

/// One validated, origin-bound pairing on this phone. Never sync the bearer to iCloud.
enum HubPairing {
    private struct Entry: Codable {
        let url: String
        let token: String
        let fingerprint: String
    }

    private static var query: [String: Any] {
        [
            kSecClass as String: kSecClassGenericPassword,
            kSecAttrService as String: "org.ozton.companion",
            kSecAttrAccount as String: "paired-hub"
        ]
    }

    static func load() -> CompanionConfiguration? {
        var request = query
        request[kSecReturnData as String] = true
        var item: CFTypeRef?
        guard SecItemCopyMatching(request as CFDictionary, &item) == errSecSuccess,
              let data = item as? Data,
              let entry = try? JSONDecoder().decode(Entry.self, from: data),
              !entry.fingerprint.isEmpty else { return nil }
        return try? CompanionConfiguration(
            rawBaseURL: entry.url, rawToken: entry.token, rawFingerprint: entry.fingerprint
        )
    }

    static func save(_ configuration: CompanionConfiguration) -> Bool {
        guard let pin = configuration.tlsPin else { return false }
        let entry = Entry(
            url: configuration.baseURL.absoluteString, token: configuration.token,
            fingerprint: pin.fingerprintDigest.map { String(format: "%02x", $0) }.joined()
        )
        guard let data = try? JSONEncoder().encode(entry) else { return false }
        let attributes: [String: Any] = [
            kSecValueData as String: data,
            kSecAttrAccessible as String: kSecAttrAccessibleWhenUnlockedThisDeviceOnly
        ]
        let status = SecItemUpdate(query as CFDictionary, attributes as CFDictionary)
        if status != errSecItemNotFound { return status == errSecSuccess }
        return SecItemAdd(query.merging(attributes) { _, new in new } as CFDictionary, nil) == errSecSuccess
    }

    static func forget() -> Bool {
        let status = SecItemDelete(query as CFDictionary)
        return status == errSecSuccess || status == errSecItemNotFound
    }
}
