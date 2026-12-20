import Foundation
import Observation
import os

/// Snapshot of camera publishing state and counters for the UI.
struct PublisherStats: Equatable, Sendable {
    var uploadedFrames: UInt64 = 0
    var droppedFrames: UInt64 = 0
    var failedFrames: UInt64 = 0
    var lastSequence: UInt64 = 0
    var lastFrameBytes: Int?
    var lastFrameDimensions: String?
    var lastPublishedAt: Date?
    var consecutiveFailures: Int = 0
}

/// Thread-safe admission gate ensuring sequential uploads and 5 fps pacing.
///
/// Checked before JPEG encoding so discarded frames incur zero compression cost.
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

/// Manages sequential bounded JPEG publishing for a single opt-in camera session.
///
/// Generates a fresh lowercased UUID on every `start` call, discards frames while an
/// upload is in flight, enforces the 5 fps target interval, and never retries old frames.
/// Pose observations are intentionally omitted because field alignment is unvalidated.
@MainActor
@Observable
final class CameraPublisher {
    private(set) var isPublishing = false
    private(set) var cameraID: String?
    private(set) var stats = PublisherStats()
    private(set) var lastErrorMessage: String?

    let gate: FrameUploadGate

    private let transport: any CompanionTransport
    private let now: @Sendable () -> Date
    private var configuration: CompanionConfiguration?
    private var activeGeneration: UInt64?
    private var uploadTask: Task<Void, Never>?
    private var onAuthorizationFailure: ((CompanionError) -> Void)?

    init(
        transport: any CompanionTransport,
        minimumFrameInterval: TimeInterval = CompanionProtocol.minimumFrameInterval,
        now: @escaping @Sendable () -> Date = Date.init
    ) {
        self.transport = transport
        self.gate = FrameUploadGate(minimumInterval: minimumFrameInterval)
        self.now = now
    }

    func start(
        configuration: CompanionConfiguration,
        onAuthorizationFailure: ((CompanionError) -> Void)? = nil
    ) -> String {
        stop()
        let newID = CompanionProtocol.newCameraID()
        let generation = gate.startSession()
        self.configuration = configuration
        self.cameraID = newID
        self.activeGeneration = generation
        self.onAuthorizationFailure = onAuthorizationFailure
        self.stats = PublisherStats()
        self.lastErrorMessage = nil
        self.isPublishing = true
        return newID
    }

    func stop(reason: String? = nil) {
        gate.stopSession()
        uploadTask?.cancel()
        uploadTask = nil
        activeGeneration = nil
        configuration = nil
        isPublishing = false
        if let reason {
            lastErrorMessage = reason
        }
    }

    /// Offers an already-encoded frame directly (used by unit tests and custom pipelines).
    func submitEncodedFrame(_ frame: EncodedFrame, at timestamp: Date? = nil) {
        let acquisition = gate.tryAcquireSlot(at: timestamp ?? now())
        switch acquisition {
        case .stopped:
            return
        case .discarded:
            stats.droppedFrames &+= gate.drainDroppedCount()
        case .accepted(let generation, let sequence, let droppedCount):
            stats.droppedFrames &+= droppedCount
            enqueueUpload(frame: frame, generation: generation, sequence: sequence)
        }
    }

    /// Called by the capture queue after `gate.tryAcquireSlot(at:)` accepted the slot.
    func submitAcceptedFrame(_ frame: EncodedFrame, generation: UInt64, sequence: UInt64, droppedCount: UInt64) {
        stats.droppedFrames &+= droppedCount
        enqueueUpload(frame: frame, generation: generation, sequence: sequence)
    }

    /// Reports a local encoding failure after a slot was already acquired.
    func recordEncodingFailure(generation: UInt64, droppedCount: UInt64) {
        gate.releaseSlot(generation: generation)
        guard activeGeneration == generation else { return }
        stats.droppedFrames &+= droppedCount
        stats.failedFrames &+= 1
        stats.consecutiveFailures += 1
        lastErrorMessage = CompanionError.frameEncodingFailed.errorDescription
    }

    private func enqueueUpload(frame: EncodedFrame, generation: UInt64, sequence: UInt64) {
        guard isPublishing,
              activeGeneration == generation,
              let configuration,
              let cameraID
        else {
            gate.releaseSlot(generation: generation)
            return
        }

        let transport = self.transport
        let now = self.now
        stats.lastSequence = sequence

        uploadTask = Task { [weak self] in
            defer {
                self?.gate.releaseSlot(generation: generation)
            }
            do {
                try await transport.uploadFrame(
                    configuration: configuration,
                    cameraID: cameraID,
                    sequence: sequence,
                    jpegData: frame.data
                )
                guard !Task.isCancelled, let self, self.activeGeneration == generation else { return }
                self.stats.uploadedFrames &+= 1
                self.stats.lastFrameBytes = frame.byteCount
                self.stats.lastFrameDimensions = "\(frame.width)×\(frame.height)"
                self.stats.lastPublishedAt = now()
                self.stats.consecutiveFailures = 0
                self.lastErrorMessage = nil
                self.uploadTask = nil
            } catch is CancellationError {
                guard let self, self.activeGeneration == generation else { return }
                self.uploadTask = nil
            } catch let error as CompanionError {
                guard let self, self.activeGeneration == generation else { return }
                self.uploadTask = nil
                self.stats.failedFrames &+= 1
                self.stats.consecutiveFailures += 1
                self.lastErrorMessage = error.errorDescription
                if error.stopsPublishing {
                    let callback = self.onAuthorizationFailure
                    self.stop(reason: error.errorDescription)
                    if error.isAuthorizationFailure {
                        callback?(error)
                    }
                }
            } catch {
                guard let self, self.activeGeneration == generation else { return }
                self.uploadTask = nil
                self.stats.failedFrames &+= 1
                self.stats.consecutiveFailures += 1
                self.lastErrorMessage = "Frame upload failed."
            }
        }
    }
}
