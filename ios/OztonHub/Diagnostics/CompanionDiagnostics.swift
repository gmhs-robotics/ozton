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
        self.message = String(message.prefix(256))
    }

    enum CodingKeys: String, CodingKey {
        case timeUnixMs = "time_unix_ms"
        case level, component, message
    }
}

/// One low-rate diagnostic stream per pairing. A stalled or unsupported receiver
/// cannot queue unlimited events or hold up scanner results.
@MainActor
final class CompanionDiagnostics {
    private let client: CompanionClient
    private var destination: (configuration: CompanionConfiguration, id: String)?
    private var pending: [CameraDiagnosticEvent] = []
    private var task: Task<Void, Never>?
    private var generation = 0

    init(client: CompanionClient) {
        self.client = client
    }

    var isPaired: Bool { destination != nil }

    func start(configuration: CompanionConfiguration) {
        stop()
        destination = (configuration, CompanionProtocol.newCameraID())
    }

    func stop() {
        generation &+= 1
        task?.cancel()
        task = nil
        destination = nil
        pending.removeAll(keepingCapacity: true)
    }

    func record(_ level: CameraDiagnosticEvent.Level, _ component: CameraDiagnosticEvent.Component, _ message: String) {
        guard let destination else { return }
        if pending.count == CompanionProtocol.maxDiagnosticEvents { pending.removeFirst() }
        pending.append(CameraDiagnosticEvent(level: level, component: component, message: message))
        guard task == nil else { return }

        let generation = self.generation
        task = Task { [weak self] in
            while let self, self.generation == generation, !Task.isCancelled, !self.pending.isEmpty {
                let batch = self.pending
                self.pending.removeAll(keepingCapacity: true)
                try? await self.client.uploadDiagnostics(
                    configuration: destination.configuration, cameraID: destination.id, events: batch
                )
            }
            if self?.generation == generation { self?.task = nil }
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
