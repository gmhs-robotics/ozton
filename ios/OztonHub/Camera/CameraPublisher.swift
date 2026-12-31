import Foundation
import Observation

struct PublisherStats: Equatable, Sendable {
    var uploadedPoses: UInt64 = 0
    var droppedPoses: UInt64 = 0
    var failedPoses: UInt64 = 0
    var lastPoseSequence: UInt64 = 0
}

/// Owns one camera session's pose delivery. A cancelled request keeps its
/// slot until it unwinds, so reconnecting cannot overlap sends.
@MainActor
@Observable
final class CameraPublisher {
    private(set) var isPublishing = false
    private(set) var stats = PublisherStats()
    private(set) var lastErrorMessage: String?

    @ObservationIgnored private var pending = PoseBatchQueue()
    private let transport: any CompanionTransport
    private let now: @Sendable () -> Date
    private var session: Session?
    private var generation = 0
    private var sequences: [URL: UInt64] = [:]
    private(set) var cameraID = CompanionProtocol.newCameraID()
    private(set) var lastExposureUnixUs: Int64?
    @ObservationIgnored private var deliveryTask: Task<Void, Never>?
    @ObservationIgnored private var manualTask: Task<Void, Error>?

    private struct Session {
        let configuration: CompanionConfiguration
        let cameraID: String
        let isRobotReferenceVerified: (String) -> Bool
        let onAuthorizationFailure: ((CompanionError) -> Void)?
    }

    init(
        transport: any CompanionTransport,
        now: @escaping @Sendable () -> Date = Date.init
    ) {
        self.transport = transport
        self.now = now
    }

    deinit {
        deliveryTask?.cancel()
        manualTask?.cancel()
    }

    func selectCamera(_ id: String, at url: URL, lastSequence: UInt64?) {
        cameraID = id
        // Older Hubs don't report the last sequence. Seed once, then count by
        // one so recording analysis can distinguish lost observations.
        let initial = lastSequence ?? (url.scheme == "https"
            ? UInt64(max(0, now().timeIntervalSince1970 * 1_000_000)) : 0)
        sequences[url] = max(sequences[url] ?? initial, lastSequence ?? 0)
    }

    func claimManualSequence(at url: URL, exposure: Int64) -> UInt64? {
        guard !isPublishing, exposure > (lastExposureUnixUs ?? 0) else { return nil }
        lastExposureUnixUs = exposure
        return nextSequence(at: url)
    }

    func nextSequence(at url: URL) -> UInt64 {
        sequences[url, default: 0] &+= 1
        return sequences[url, default: 0]
    }

    func start(
        configuration: CompanionConfiguration,
        isRobotReferenceVerified: @escaping (String) -> Bool = { _ in true },
        onAuthorizationFailure: ((CompanionError) -> Void)? = nil
    ) -> String {
        stop()
        let id = cameraID
        session = Session(
            configuration: configuration, cameraID: id,
            isRobotReferenceVerified: isRobotReferenceVerified, onAuthorizationFailure: onAuthorizationFailure
        )
        stats = PublisherStats()
        lastErrorMessage = nil
        isPublishing = true
        return id
    }

    func stop(reason: String? = nil) {
        discardPending()
        session = nil
        isPublishing = false
        if let reason { lastErrorMessage = reason }
    }

    func discardPending() {
        generation &+= 1
        stats.droppedPoses &+= UInt64(pending.count)
        pending.removeAll()
        deliveryTask?.cancel()
        manualTask?.cancel()
    }

    func submitPoseObservation(
        _ estimate: GpsPoseEstimate,
        capturedAt: Date,
        captureTimeUnixUs: Int64?,
        takeRobotReference: (() -> RobotReference?)? = nil
    ) {
        guard let session, let pose = admit(
            estimate, destination: session.configuration.baseURL, capturedAt: capturedAt, captureTimeUnixUs: captureTimeUnixUs,
            takeRobotReference: takeRobotReference
        ) else { return }
        let dropped = pending.append(pose, capturedAt: capturedAt, now: now())
        stats.droppedPoses &+= UInt64(dropped)
        schedulePoseBatch()
    }

    /// Reserve the same POST lane as streaming. Recheck the fix when the lane opens.
    func sendManualPose(
        configuration: CompanionConfiguration,
        makeObservation: @escaping @MainActor () -> PoseObservation?
    ) async throws {
        guard manualTask == nil else { throw CompanionError.rateLimitedLocally }
        let cameraID = self.cameraID
        let preceding = deliveryTask
        let task = Task { [transport] in
            await preceding?.value
            try Task.checkCancellation()
            guard let pose = makeObservation() else { throw CompanionError.expiredPose }
            try await transport.uploadPoses(configuration: configuration, cameraID: cameraID, poses: [pose])
            try Task.checkCancellation()
        }
        manualTask = task
        defer {
            manualTask = nil
            schedulePoseBatch()
        }
        try await withTaskCancellationHandler {
            try await task.value
        } onCancel: {
            task.cancel()
        }
    }

    private func admit(
        _ estimate: GpsPoseEstimate, destination: URL,
        capturedAt: Date,
        captureTimeUnixUs: Int64?,
        takeRobotReference: (() -> RobotReference?)?
    ) -> PoseObservation? {
        guard estimate.intrinsicsSource == .captureDevice || estimate.intrinsicsSource == .manual,
              estimate.xM.isFinite, estimate.yM.isFinite, estimate.headingRad.isFinite else { return nil }
        guard estimate.fieldMap != nil, PoseBatchQueue.isFresh(capturedAt, now: now()),
              let exposure = captureTimeUnixUs, (1...(1 << 53)).contains(exposure),
              exposure > (lastExposureUnixUs ?? 0) else {
            stats.droppedPoses &+= 1
            return nil
        }
        lastExposureUnixUs = exposure
        let sequence = nextSequence(at: destination)
        stats.lastPoseSequence = sequence
        // Claim ownership while the capture is known.
        // Relay it only if it belongs to this exact exposure.
        let reference = takeRobotReference?()
        return estimate.asPoseObservation(
            sequence: sequence, captureTimeUnixUs: exposure,
            robotReference: reference?.captureUnixUs == exposure ? reference : nil
        )
    }

    private func schedulePoseBatch() {
        guard let session, deliveryTask == nil, manualTask == nil,
              let readyAt = pending.readyAt else { return }
        let generation = self.generation
        deliveryTask = Task { [weak self] in
            defer { self?.finishDelivery() }
            if readyAt > .now {
                do { try await ContinuousClock().sleep(until: readyAt) } catch { return }
            }
            guard let self, self.isCurrent(generation) else { return }
            let (batch, expired) = self.pending.take(now: self.now())
            self.stats.droppedPoses &+= UInt64(expired)
            guard !batch.isEmpty else { return }
            await self.upload(batch, session: session, generation: generation)
        }
    }

    private func upload(_ poses: [PoseObservation], session: Session, generation: Int) async {
        do {
            try await PoseBatchDelivery.send(
                poses, configuration: session.configuration, cameraID: session.cameraID, transport: transport,
                now: now, isCurrent: { self.isCurrent(generation) },
                isRobotReferenceVerified: session.isRobotReferenceVerified
            )
            guard isCurrent(generation) else { return }
            stats.uploadedPoses &+= UInt64(poses.count)
            lastErrorMessage = nil
        } catch {
            recordDeliveryError(error, poseCount: poses.count, generation: generation)
        }
    }

    private func finishDelivery() {
        deliveryTask = nil
        schedulePoseBatch()
    }

    private func isCurrent(_ generation: Int) -> Bool {
        !Task.isCancelled && session != nil && self.generation == generation
    }

    private func recordDeliveryError(_ error: any Error, poseCount: Int, generation: Int) {
        guard isCurrent(generation), !(error is CancellationError) else { return }
        let failure = error as? CompanionError
        stats.failedPoses &+= UInt64(poseCount)
        lastErrorMessage = failure?.errorDescription ?? "Pose upload failed."
        if let failure, failure.stopsPublishing {
            let callback = session?.onAuthorizationFailure
            stop(reason: failure.errorDescription)
            if failure.isAuthorizationFailure { callback?(failure) }
        }
    }
}
