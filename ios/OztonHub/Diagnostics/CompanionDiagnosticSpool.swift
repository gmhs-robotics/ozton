import CryptoKit
import Foundation
import Security

/// Only the opaque pairing identifier and sanitized events are stored. A successful
/// Hub status request is required before the current pairing can drain its entries.
actor CompanionDiagnosticSpool {
    struct Entry: Codable, Sendable {
        let id: UUID
        let pairing: Data
        let event: CameraDiagnosticEvent
    }

    static let capacity = 128
    private static let lifetimeMs: Int64 = 15 * 60 * 1_000
    private static let maxFileBytes = 256 * 1024

    private let directory: URL
    private let now: @Sendable () -> Date
    private let loadKey: @Sendable () -> SymmetricKey?
    private var key: SymmetricKey?
    private var canPersist = false
    private var dirty = false
    private var entries: [Entry] = []

    init(
        directory: URL = URL.applicationSupportDirectory.appending(path: "CompanionDiagnostics", directoryHint: .isDirectory),
        now: @escaping @Sendable () -> Date = Date.init,
        loadKey: @escaping @Sendable () -> SymmetricKey? = { DiagnosticPairingKey.loadOrCreate() }
    ) {
        self.directory = directory
        self.now = now
        self.loadKey = loadKey
    }

    func pruneExpired() {
        prepare()
        persist()
    }

    func append(_ event: CameraDiagnosticEvent, for configuration: CompanionConfiguration) {
        prepare()
        guard Self.isFresh(event, nowUnixMs: nowUnixMs), event.isValid, let key else { return }
        entries.append(Entry(id: UUID(), pairing: Self.identity(for: configuration, key: key), event: event))
        if entries.count > Self.capacity {
            entries.removeFirst(entries.count - Self.capacity)
        }
        dirty = true
        persist()
    }

    func batch(for configuration: CompanionConfiguration) -> [Entry] {
        prepare()
        persist()
        guard let key else { return [] }
        let identity = Self.identity(for: configuration, key: key)
        var batch = Array(entries.lazy.filter { $0.pairing == identity }.prefix(CompanionProtocol.maxDiagnosticEvents))
        while !batch.isEmpty, CameraDiagnosticEvent.encodedBatch(batch.map(\.event)) == nil {
            batch.removeLast()
        }
        return batch
    }

    /// The transport calls this only after the Hub has acknowledged this exact batch.
    /// New events appended during the request keep their own identity and stay queued.
    func acknowledge(_ batch: [Entry]) {
        let delivered = Set(batch.map(\.id))
        entries.removeAll { delivered.contains($0.id) }
        dirty = true
        persist()
    }

    private var file: URL { directory.appending(path: "pending.json") }

    private func prepare() {
        if key == nil {
            let storedKey = loadKey()
            key = storedKey ?? SymmetricKey(size: .bits256)
            // If Keychain is unavailable, preserve the existing disk spool and use
            // an isolated in-memory queue for this process.
            if storedKey != nil {
                do {
                    entries = try readEntries()
                    canPersist = true
                } catch {
                    // A temporarily inaccessible file must not be replaced.
                    canPersist = false
                }
            }
        }
        let count = entries.count
        let currentMs = nowUnixMs
        entries.removeAll { !Self.isFresh($0.event, nowUnixMs: currentMs) || !$0.event.isValid }
        dirty = dirty || entries.count != count
    }

    private var nowUnixMs: Int64 { Int64((now().timeIntervalSince1970 * 1_000).rounded()) }

    private static func isFresh(_ event: CameraDiagnosticEvent, nowUnixMs: Int64) -> Bool {
        event.timeUnixMs <= nowUnixMs && event.timeUnixMs >= nowUnixMs - lifetimeMs
    }

    private func readEntries() throws -> [Entry] {
        let handle: FileHandle
        do {
            handle = try FileHandle(forReadingFrom: file)
        } catch let error as CocoaError where error.code == .fileNoSuchFile || error.code == .fileReadNoSuchFile {
            return []
        }
        defer { try? handle.close() }
        let data = try handle.read(upToCount: Self.maxFileBytes + 1) ?? Data()
        guard data.count <= Self.maxFileBytes,
              let decoded = try? JSONDecoder().decode([Entry].self, from: data) else {
            dirty = true
            return []
        }
        dirty = decoded.count > Self.capacity
        return Array(decoded.suffix(Self.capacity))
    }

    private func persist() {
        guard canPersist, dirty else { return }
        do {
            if entries.isEmpty {
                do {
                    try FileManager.default.removeItem(at: file)
                } catch let error as CocoaError where error.code == .fileNoSuchFile {}
            } else {
                try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
                var protectedDirectory = directory
                var values = URLResourceValues()
                values.isExcludedFromBackup = true
                try protectedDirectory.setResourceValues(values)
                let data = try JSONEncoder().encode(entries)
                try data.write(to: file, options: [.atomic, .completeFileProtectionUntilFirstUserAuthentication])
            }
            dirty = false
        } catch {
            // Keep the bounded in-memory queue and try writing again on the next operation.
        }
    }

    private static func identity(for configuration: CompanionConfiguration, key: SymmetricKey) -> Data {
        // Hash a length-delimited encoding so interchangeable separators in a token or
        // URL cannot conflate distinct pairings. The spool never stores the bearer or fingerprint.
        var hmac = HMAC<SHA256>(key: key)
        for field in [
            Data(configuration.baseURL.absoluteString.utf8),
            Data(configuration.token.utf8),
            configuration.tlsPin?.fingerprintDigest ?? Data(),
        ] {
            var length = UInt64(field.count).bigEndian
            withUnsafeBytes(of: &length) { hmac.update(data: Data($0)) }
            hmac.update(data: field)
        }
        return Data(hmac.finalize())
    }
}

/// This device-local key identifies a pairing without persisting its bearer token.
/// It is never sent to the Hub and has no role in network authentication.
enum DiagnosticPairingKey {
    static func loadOrCreate() -> SymmetricKey? {
        let item: [String: Any] = [
            kSecClass as String: kSecClassGenericPassword,
            kSecAttrService as String: "best.eli.oztonhub.companion-diagnostics",
            kSecAttrAccount as String: "pairing-identity",
        ]
        var query = item
        query[kSecReturnData as String] = true
        query[kSecMatchLimit as String] = kSecMatchLimitOne
        var result: CFTypeRef?
        switch SecItemCopyMatching(query as CFDictionary, &result) {
        case errSecSuccess:
            guard let data = result as? Data, data.count == 32 else { return nil }
            return SymmetricKey(data: data)
        case errSecItemNotFound:
            let key = SymmetricKey(size: .bits256)
            var newItem = item
            newItem[kSecValueData as String] = key.withUnsafeBytes { Data($0) }
            newItem[kSecAttrAccessible as String] = kSecAttrAccessibleAfterFirstUnlockThisDeviceOnly
            switch SecItemAdd(newItem as CFDictionary, nil) {
            case errSecSuccess: return key
            case errSecDuplicateItem:
                guard SecItemCopyMatching(query as CFDictionary, &result) == errSecSuccess,
                      let data = result as? Data, data.count == 32 else { return nil }
                return SymmetricKey(data: data)
            default: return nil
            }
        default:
            return nil
        }
    }
}
