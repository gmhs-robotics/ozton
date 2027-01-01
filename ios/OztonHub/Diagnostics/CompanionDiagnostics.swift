import CryptoKit
import Foundation
import Security

struct CameraDiagnosticEvent: Codable, Sendable {
    enum Level: String, Codable, Sendable {
        case info = "INFO"
        case warning = "WARN"
        case error = "ERROR"
    }

    enum Component: String, Codable, Sendable {
        case scanner, connection, capture
    }

    let timeUnixMs: Int64
    let level: Level
    let component: Component
    let message: String

    init(level: Level, component: Component, message: String, at time: Date = Date()) {
        timeUnixMs = Int64((time.timeIntervalSince1970 * 1_000).rounded())
        self.level = level
        self.component = component
        let visible = message.unicodeScalars.lazy.filter { !CharacterSet.controlCharacters.contains($0) }
        self.message = String(String.UnicodeScalarView(visible.prefix(256)))
    }

    var isValid: Bool {
        timeUnixMs > 0 && !message.isEmpty && message.unicodeScalars.count <= 256 &&
            !message.unicodeScalars.contains(where: CharacterSet.controlCharacters.contains)
    }

    static func encodedBatch(_ events: [Self]) -> Data? {
        struct Batch: Encodable { let events: [CameraDiagnosticEvent] }
        guard (1...CompanionProtocol.maxDiagnosticEvents).contains(events.count), events.allSatisfy(\.isValid),
              let data = try? JSONEncoder().encode(Batch(events: events)),
              data.count <= CompanionProtocol.maxDiagnosticBatchBytes else { return nil }
        return data
    }

    enum CodingKeys: String, CodingKey {
        case timeUnixMs = "time_unix_ms"
        case level, component, message
    }
}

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

/// Serializes delivery and cancellation on the main actor. The capture caller only
/// enqueues a small event, and the spool actor owns all file and Keychain I/O.
@MainActor
final class CompanionDiagnostics {
    typealias SendBatch = @Sendable (CompanionConfiguration, String, [CameraDiagnosticEvent]) async throws -> Void

    private struct Destination {
        let configuration: CompanionConfiguration
        let id: String
    }

    private struct PendingEvent: Sendable {
        let configuration: CompanionConfiguration
        let event: CameraDiagnosticEvent
    }

    private static let minimumBatchInterval: Duration = .milliseconds(150)
    private static let initialRetry: Duration = .milliseconds(250)
    private static let maximumRetry: Duration = .seconds(8)

    private let spool: CompanionDiagnosticSpool
    private let send: SendBatch
    private let clock = ContinuousClock()
    private let input: AsyncStream<PendingEvent>.Continuation
    private var inputTask: Task<Void, Never>?
    private var deliveryTask: Task<Void, Never>?
    private var destination: Destination?
    private var generation = 0
    private var needsDrain = false
    private var blocked = false
    private var nextSendAt: ContinuousClock.Instant?

    convenience init(client: CompanionClient) {
        self.init(spool: CompanionDiagnosticSpool()) { configuration, id, events in
            try await client.uploadDiagnostics(configuration: configuration, cameraID: id, events: events)
        }
    }

    init(spool: CompanionDiagnosticSpool, send: @escaping SendBatch) {
        self.spool = spool
        self.send = send
        let (stream, continuation) = AsyncStream.makeStream(
            of: PendingEvent.self, bufferingPolicy: .bufferingNewest(CompanionDiagnosticSpool.capacity)
        )
        input = continuation
        inputTask = Task { [weak self] in
            await spool.pruneExpired()
            for await pending in stream {
                await spool.append(pending.event, for: pending.configuration)
                self?.scheduleDelivery()
            }
        }
    }

    deinit {
        input.finish()
        inputTask?.cancel()
        deliveryTask?.cancel()
    }

    var isPaired: Bool { destination != nil }

    func start(configuration: CompanionConfiguration, cameraID: String) {
        stop()
        destination = Destination(configuration: configuration, id: cameraID)
        scheduleDelivery()
    }

    func stop() {
        generation &+= 1
        destination = nil
        needsDrain = false
        blocked = false
        // Preserve the task slot until cancellation finishes so a reconnect
        // cannot race its previous request or bypass the journal rate limit.
        deliveryTask?.cancel()
    }

    func record(_ level: CameraDiagnosticEvent.Level, _ component: CameraDiagnosticEvent.Component, _ message: String) {
        guard let destination else { return }
        input.yield(PendingEvent(
            configuration: destination.configuration,
            event: CameraDiagnosticEvent(level: level, component: component, message: message)
        ))
    }

    private func scheduleDelivery() {
        guard let destination, !blocked else { return }
        needsDrain = true
        guard deliveryTask == nil else { return }

        let generation = self.generation
        deliveryTask = Task { [weak self, spool, send, clock] in
            defer {
                self?.deliveryTask = nil
                if self?.needsDrain == true { self?.scheduleDelivery() }
            }
            var retryDelay = Self.initialRetry
            while !Task.isCancelled, self?.generation == generation {
                self?.needsDrain = false
                if let nextSendAt = self?.nextSendAt {
                    do {
                        try await clock.sleep(until: nextSendAt)
                    } catch {
                        return
                    }
                }
                let batch = await spool.batch(for: destination.configuration)
                guard !batch.isEmpty, !Task.isCancelled, self?.generation == generation else { return }

                do {
                    try await send(destination.configuration, destination.id, batch.map(\.event))
                    self?.nextSendAt = clock.now + Self.minimumBatchInterval
                    await spool.acknowledge(batch)
                    retryDelay = Self.initialRetry
                } catch {
                    self?.nextSendAt = clock.now + retryDelay
                    guard !Task.isCancelled, self?.generation == generation else { return }
                    guard error is CancellationError || Self.isTransient(error) else {
                        self?.blocked = true
                        return
                    }
                    retryDelay = min(Self.maximumRetry, retryDelay * 2)
                }
            }
        }
    }

    private static func isTransient(_ error: any Error) -> Bool {
        switch error as? CompanionError {
        case .networkFailure, .capacityExceeded:
            true
        case .serverError(let statusCode):
            statusCode == 408 || (500...599).contains(statusCode)
        default:
            false
        }
    }
}
