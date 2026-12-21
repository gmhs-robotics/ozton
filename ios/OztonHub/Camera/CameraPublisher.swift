import Foundation
import Observation

/// Snapshot of camera and optional optical-pose publishing counters for the UI.
struct PublisherStats: Equatable, Sendable {
    var uploadedFrames: UInt64 = 0
    var droppedFrames: UInt64 = 0
    var failedFrames: UInt64 = 0
    var lastSequence: UInt64 = 0
    var lastFrameBytes: Int?
    var lastFrameDimensions: String?
    var lastPublishedAt: Date?
    var consecutiveFailures: Int = 0

    var uploadedPoses: UInt64 = 0
    var droppedPoses: UInt64 = 0
    var failedPoses: UInt64 = 0
    var lastPoseSequence: UInt64 = 0
    var lastPosePublishedAt: Date?
}

/// Owns one camera session's pose and JPEG delivery. A cancelled request keeps its
/// slot until it unwinds, so changing modes or reconnecting cannot overlap sends.
@MainActor
@Observable
final class CameraPublisher {
    private(set) var isPublishing = false
    private(set) var cameraID: String?
    private(set) var stats = PublisherStats()
    private(set) var lastErrorMessage: String?
    private(set) var lastPoseErrorMessage: String?

    @ObservationIgnored private var pending = PoseBatchQueue()
    private let gate: FrameUploadGate
    private let transport: any CompanionTransport
    private let now: @Sendable () -> Date
    private var session: Session?
    private var generation = 0
    private var previewEnabled = false
    private var nextPoseSequence: UInt64 = 1
    private var lastExposureUnixUs: Int64?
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
        minimumFrameInterval: TimeInterval = CompanionProtocol.minimumFrameInterval,
        now: @escaping @Sendable () -> Date = Date.init
    ) {
        self.transport = transport
        self.gate = FrameUploadGate(minimumInterval: minimumFrameInterval)
        self.now = now
    }

    deinit {
        deliveryTask?.cancel()
        manualTask?.cancel()
    }

    func start(
        configuration: CompanionConfiguration,
        previewEnabled: Bool = false,
        isRobotReferenceVerified: @escaping (String) -> Bool = { _ in true },
        onAuthorizationFailure: ((CompanionError) -> Void)? = nil
    ) -> String {
        stop()
        let id = CompanionProtocol.newCameraID()
        _ = gate.startSession()
        session = Session(
            configuration: configuration, cameraID: id,
            isRobotReferenceVerified: isRobotReferenceVerified, onAuthorizationFailure: onAuthorizationFailure
        )
        cameraID = id
        self.previewEnabled = previewEnabled
        nextPoseSequence = 1
        lastExposureUnixUs = nil
        stats = PublisherStats()
        lastErrorMessage = nil
        lastPoseErrorMessage = nil
        isPublishing = true
        return id
    }

    func stop(reason: String? = nil) {
        discardPending()
        gate.stopSession()
        session = nil
        isPublishing = false
        if let reason { lastErrorMessage = reason }
    }

    func setPreviewEnabled(_ enabled: Bool) {
        guard previewEnabled != enabled else { return }
        previewEnabled = enabled
        discardPending()
    }

    /// Retain the camera ID and sequence counters across preview or map changes.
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
        guard session != nil, !previewEnabled, let pose = admit(
            estimate, capturedAt: capturedAt, captureTimeUnixUs: captureTimeUnixUs,
            takeRobotReference: takeRobotReference
        ) else { return }
        let dropped = pending.append(pose, capturedAt: capturedAt, now: now())
        stats.droppedPoses &+= UInt64(dropped)
        schedulePoseBatch()
    }

    func submitEncodedFrame(
        _ frame: EncodedFrame,
        at capturedAt: Date,
        poseEstimate: GpsPoseEstimate? = nil,
        captureTimeUnixUs: Int64? = nil,
        takeRobotReference: (() -> RobotReference?)? = nil
    ) {
        guard let session, previewEnabled else { return }
        guard deliveryTask == nil, manualTask == nil else {
            stats.droppedFrames &+= 1
            return
        }
        switch gate.tryAcquireSlot(at: capturedAt) {
        case .stopped: return
        case .discarded: stats.droppedFrames &+= gate.drainDroppedCount()
        case .accepted(let slot, let sequence, let droppedCount):
            stats.droppedFrames &+= droppedCount
            stats.lastSequence = sequence
            let generation = self.generation
            deliveryTask = Task { [weak self, gate, transport] in
                defer {
                    gate.releaseSlot(generation: slot)
                    self?.finishDelivery()
                }
                do {
                    try Task.checkCancellation()
                    try await transport.uploadFrame(
                        configuration: session.configuration, cameraID: session.cameraID,
                        sequence: sequence, jpegData: frame.data
                    )
                } catch {
                    self?.recordDeliveryError(error, poseCount: nil, generation: generation)
                    return
                }
                guard let self, self.isCurrent(generation) else { return }
                self.recordFrameSuccess(frame)
                // The JPEG slot stays held until its exact-frame pose finishes.
                if let poseEstimate {
                    let projection = poseEstimate.makeProjection(
                        frameSequence: sequence, jpegWidth: frame.width, jpegHeight: frame.height
                    )
                    if let projection, let pose = self.admit(
                        poseEstimate, capturedAt: capturedAt, captureTimeUnixUs: captureTimeUnixUs,
                        projection: projection, takeRobotReference: takeRobotReference
                    ) {
                        await self.upload([pose], session: session, generation: generation)
                    }
                }
            }
        }
    }

    /// Reserve the same POST lane as streaming. Recheck the fix when the lane opens.
    func sendManualPose(
        configuration: CompanionConfiguration,
        cameraID: String,
        makeObservation: @escaping @MainActor () -> PoseObservation?
    ) async throws {
        guard manualTask == nil else { throw CompanionError.rateLimitedLocally }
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
        _ estimate: GpsPoseEstimate,
        capturedAt: Date,
        captureTimeUnixUs: Int64?,
        projection: PoseProjection? = nil,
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
        let sequence = nextPoseSequence
        nextPoseSequence &+= 1
        stats.lastPoseSequence = sequence
        // Claim ownership while the capture is known (after JPEG success in preview mode).
        // Relay it only if it belongs to this exact exposure.
        let reference = takeRobotReference?()
        return estimate.asPoseObservation(
            sequence: sequence, projection: projection, captureTimeUnixUs: exposure,
            robotReference: reference?.captureUnixUs == exposure ? reference : nil
        )
    }

    private func schedulePoseBatch() {
        guard let session, !previewEnabled, deliveryTask == nil, manualTask == nil,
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
        // Recheck reference freshness and tripod verification right before sending. Loss of a lock
        // strips references from buffered poses without discarding the camera fixes.
        let sentAt = now()
        let batch = poses.map { pose -> PoseObservation in
            var pose = pose
            if let reference = pose.robotReference,
               !reference.isFresh(at: sentAt) || !session.isRobotReferenceVerified(reference.lockID) {
                pose.robotReference = nil
            }
            return pose
        }
        do {
            try Task.checkCancellation()
            try await transport.uploadPoses(
                configuration: session.configuration, cameraID: session.cameraID, poses: batch
            )
            guard isCurrent(generation) else { return }
            stats.uploadedPoses &+= UInt64(batch.count)
            stats.lastPosePublishedAt = now()
            lastPoseErrorMessage = nil
        } catch {
            recordDeliveryError(error, poseCount: batch.count, generation: generation)
        }
    }

    private func finishDelivery() {
        deliveryTask = nil
        schedulePoseBatch()
    }

    private func isCurrent(_ generation: Int) -> Bool {
        !Task.isCancelled && session != nil && self.generation == generation
    }

    private func recordFrameSuccess(_ frame: EncodedFrame) {
        stats.uploadedFrames &+= 1
        stats.lastFrameBytes = frame.byteCount
        stats.lastFrameDimensions = "\(frame.width)×\(frame.height)"
        stats.lastPublishedAt = now()
        stats.consecutiveFailures = 0
        lastErrorMessage = nil
    }

    private func recordDeliveryError(_ error: any Error, poseCount: Int?, generation: Int) {
        guard isCurrent(generation), !(error is CancellationError) else { return }
        let failure = error as? CompanionError
        if let poseCount {
            stats.failedPoses &+= UInt64(poseCount)
            lastPoseErrorMessage = failure?.errorDescription ?? "Pose upload failed."
        } else {
            stats.failedFrames &+= 1
            stats.consecutiveFailures += 1
            lastErrorMessage = failure?.errorDescription ?? "Frame upload failed."
        }
        if let failure, failure.stopsPublishing {
            let callback = session?.onAuthorizationFailure
            stop(reason: failure.errorDescription)
            if failure.isAuthorizationFailure { callback?(failure) }
        }
    }
}
