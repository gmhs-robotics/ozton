import Foundation

/// Shared by one-shot and streaming sends. Each fresh, verified exposure can be sent once.
struct TripodReferenceGate {
    private var lastCaptureUs: Int64?

    mutating func take(_ candidate: RobotReference?, verified: RobotReference?, now: Date) -> RobotReference? {
        guard let candidate, candidate.isFresh(at: now),
              let verified, verified.isFresh(at: now), verified.lockID == candidate.lockID,
              candidate.captureUnixUs <= verified.captureUnixUs,
              candidate.captureUnixUs > (lastCaptureUs ?? 0) else { return nil }
        lastCaptureUs = candidate.captureUnixUs
        return candidate
    }
}
