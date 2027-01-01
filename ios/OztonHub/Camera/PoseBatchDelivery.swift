import Foundation

@MainActor
enum PoseBatchDelivery {
    private static let retryDelay: Duration = .milliseconds(100)

    static func send(
        _ poses: [PoseObservation],
        configuration: CompanionConfiguration,
        cameraID: String,
        transport: any CompanionTransport,
        now: () -> Date,
        isCurrent: () -> Bool,
        isRobotReferenceVerified: (String) -> Bool
    ) async throws {
        try Task.checkCancellation()
        let sentAt = now()
        let batch = poses.map { pose -> PoseObservation in
            var pose = pose
            if let reference = pose.robotReference,
               !reference.isFresh(at: sentAt) || !isRobotReferenceVerified(reference.lockID) {
                pose.robotReference = nil
            }
            return pose
        }

        do {
            try await transport.uploadPoses(configuration: configuration, cameraID: cameraID, poses: batch)
        } catch let failure as CompanionError where isTransient(failure) {
            try await Task.sleep(for: retryDelay)
            guard isCurrent() else { throw CancellationError() }
            let retryAt = now()
            // Hub may already have stored this exact payload. Its references and
            // exposure times must still be eligible to transmit unchanged.
            let stillFresh = batch.allSatisfy { pose in
                guard let exposure = pose.captureTimeUnixUs,
                      PoseBatchQueue.isFresh(
                        Date(timeIntervalSince1970: Double(exposure) / 1_000_000), now: retryAt
                      ) else { return false }
                guard let reference = pose.robotReference else { return true }
                return reference.isFresh(at: retryAt) && isRobotReferenceVerified(reference.lockID)
            }
            guard stillFresh else { throw failure }
            try await transport.uploadPoses(configuration: configuration, cameraID: cameraID, poses: batch)
        }
    }

    private static func isTransient(_ failure: CompanionError) -> Bool {
        switch failure {
        case .networkFailure, .capacityExceeded, .serverError(408), .serverError(500),
             .serverError(502), .serverError(503), .serverError(504):
            true
        default:
            false
        }
    }
}

/// Bounded by two maximum-size requests. At 120 analyses per second 32 pending
/// samples cover about 270 ms of backpressure. Age expiry also bounds slower streams.
struct PoseBatchQueue {
    static let capacity = 2 * CompanionProtocol.maxPosesPerBatch
    private static let coalescingWindow: Duration = .milliseconds(50)

    private struct Entry {
        let pose: PoseObservation
        let capturedAt: Date
        let offeredAt: ContinuousClock.Instant
    }

    private var entries: [Entry] = []

    var count: Int { entries.count }
    var readyAt: ContinuousClock.Instant? {
        guard let oldest = entries.first else { return nil }
        // Robot references expire sooner than camera poses. Don't spend part
        // of that window waiting for another frame when the upload lane is free.
        return oldest.pose.robotReference != nil || entries.count >= CompanionProtocol.maxPosesPerBatch
            ? .now : oldest.offeredAt + Self.coalescingWindow
    }

    mutating func append(_ pose: PoseObservation, capturedAt: Date, now: Date) -> Int {
        var dropped = removeExpired(now: now)
        if entries.count == Self.capacity {
            entries.removeFirst()
            dropped += 1
        }
        entries.append(Entry(pose: pose, capturedAt: capturedAt, offeredAt: .now))
        return dropped
    }

    mutating func take(now: Date) -> (batch: [PoseObservation], expired: Int) {
        let expired = removeExpired(now: now)
        let count = min(entries.count, CompanionProtocol.maxPosesPerBatch)
        let batch = entries.prefix(count).map(\.pose)
        entries.removeFirst(count)
        return (batch, expired)
    }

    mutating func removeAll() {
        entries.removeAll(keepingCapacity: true)
    }

    static func isFresh(_ capturedAt: Date, now: Date) -> Bool {
        (0...CompanionProtocol.maxPoseStaleness).contains(now.timeIntervalSince(capturedAt))
    }

    private mutating func removeExpired(now: Date) -> Int {
        let count = entries.count
        entries.removeAll { !Self.isFresh($0.capturedAt, now: now) }
        return count - entries.count
    }
}
