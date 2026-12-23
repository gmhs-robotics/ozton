import Foundation

/// Live streaming and one-shot sharing consume the same exposure at most once.
struct RobotReferenceGate {
    private var lastExposure: Int64?

    mutating func reset() {
        lastExposure = nil
    }

    mutating func take(
        _ reference: RobotReference?,
        exposure: Int64?,
        sessionID: UUID?,
        now: Date = Date()
    ) -> RobotReference? {
        guard let reference, let sessionID,
              reference.lockID == sessionID.uuidString.lowercased(),
              reference.captureUnixUs == exposure,
              reference.isFresh(at: now),
              reference.captureUnixUs > (lastExposure ?? 0)
        else { return nil }
        lastExposure = reference.captureUnixUs
        return reference
    }
}
