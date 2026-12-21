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
