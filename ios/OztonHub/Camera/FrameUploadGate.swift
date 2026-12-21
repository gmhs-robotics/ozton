import Foundation
import os

/// Thread-safe admission gate ensuring sequential uploads and 5 fps pacing.
final class FrameUploadGate: Sendable {
    private struct State {
        var isRunning = false
        var isUploading = false
        var generation: UInt64 = 0
        var nextSequence: UInt64 = 1
        var lastAcceptedAt: Date?
        var droppedSinceLastReport: UInt64 = 0
    }

    private let minimumInterval: TimeInterval
    private let lock = OSAllocatedUnfairLock(initialState: State())

    init(minimumInterval: TimeInterval = CompanionProtocol.minimumFrameInterval) {
        self.minimumInterval = minimumInterval
    }

    func startSession() -> UInt64 {
        lock.withLock { state in
            state.generation &+= 1
            state.isRunning = true
            state.isUploading = false
            state.nextSequence = 1
            state.lastAcceptedAt = nil
            state.droppedSinceLastReport = 0
            return state.generation
        }
    }

    func stopSession() {
        lock.withLock { state in
            state.generation &+= 1
            state.isRunning = false
            state.isUploading = false
        }
    }

    enum AcquireResult: Sendable {
        case accepted(generation: UInt64, sequence: UInt64, droppedCount: UInt64)
        case discarded
        case stopped
    }

    func tryAcquireSlot(at now: Date) -> AcquireResult {
        lock.withLock { state in
            guard state.isRunning else {
                return .stopped
            }
            if state.isUploading {
                state.droppedSinceLastReport &+= 1
                return .discarded
            }
            if let lastAcceptedAt = state.lastAcceptedAt,
               now.timeIntervalSince(lastAcceptedAt) < minimumInterval
            {
                state.droppedSinceLastReport &+= 1
                return .discarded
            }

            state.isUploading = true
            state.lastAcceptedAt = now
            let sequence = state.nextSequence
            state.nextSequence &+= 1
            let dropped = state.droppedSinceLastReport
            state.droppedSinceLastReport = 0
            return .accepted(
                generation: state.generation,
                sequence: sequence,
                droppedCount: dropped
            )
        }
    }

    func releaseSlot(generation: UInt64) {
        lock.withLock { state in
            guard state.generation == generation else { return }
            state.isUploading = false
        }
    }

    func drainDroppedCount() -> UInt64 {
        lock.withLock { state in
            let dropped = state.droppedSinceLastReport
            state.droppedSinceLastReport = 0
            return dropped
        }
    }
}
