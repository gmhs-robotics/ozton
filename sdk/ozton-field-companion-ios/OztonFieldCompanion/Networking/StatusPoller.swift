import Foundation

/// Periodically polls `GET /v1/status` while keeping the rate at or below 1 Hz.
@MainActor
final class StatusPoller {
    private let interval: TimeInterval
    private var task: Task<Void, Never>?

    init(interval: TimeInterval = CompanionProtocol.defaultStatusPollInterval) {
        self.interval = max(interval, CompanionProtocol.minimumStatusPollInterval)
    }

    var isRunning: Bool {
        task != nil
    }

    func start(
        immediate: Bool = false,
        operation: @escaping @MainActor () async -> Void
    ) {
        stop()
        let sleepNanoseconds = UInt64(interval * 1_000_000_000)
        task = Task { [weak self] in
            if immediate {
                await operation()
            }
            while !Task.isCancelled {
                try? await Task.sleep(nanoseconds: sleepNanoseconds)
                guard !Task.isCancelled, self != nil else { break }
                await operation()
            }
        }
    }

    func stop() {
        task?.cancel()
        task = nil
    }

    deinit {
        task?.cancel()
    }
}
