import Foundation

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

    func start(configuration: CompanionConfiguration) {
        stop()
        destination = Destination(configuration: configuration, id: CompanionProtocol.newCameraID())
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

struct ScannerDiagnosticWindow {
    private var start = ContinuousClock.now
    private var analyzed = 0
    private var localized = 0
    private var robotFits = 0

    mutating func observe(_ frame: LiveCameraFrame) -> String? {
        analyzed += 1
        if frame.analysis.pose != nil { localized += 1 }
        if frame.tripod.reference != nil { robotFits += 1 }
        let now = ContinuousClock.now
        let elapsed = start.duration(to: now)
        guard elapsed >= .seconds(5) else { return nil }
        let seconds = Double(elapsed.components.seconds) + Double(elapsed.components.attoseconds) / 1e18
        let status = String(
            format: "window_s=%.1f analyzed=%d localized=%d robot_fits=%d capture_fps=%.1f analysis_fps=%.1f drops_total=%d busy_skips_total=%d",
            seconds, analyzed, localized, robotFits, frame.metrics.delivery?.deliveredFPS ?? 0,
            frame.metrics.analyzedFPS, frame.metrics.droppedFrames, frame.metrics.delivery?.skippedFrames ?? 0
        )
        self = Self()
        return status
    }
}
