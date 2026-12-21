import Foundation
import Observation
import os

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

/// Manages sequential bounded JPEG publishing and optional validated optical GPS pose
/// publishing for a single opt-in camera session.
///
/// Generates a fresh lowercased UUID on every `start` call, resets both frame and pose
/// sequences to 1, discards frames/poses while an upload is in flight, enforces the 5 fps
/// target interval, and never retries old observations.
@MainActor
@Observable
final class CameraPublisher {
    private(set) var isPublishing = false
    private(set) var cameraID: String?
    private(set) var stats = PublisherStats()
    private(set) var lastErrorMessage: String?
    private(set) var lastPoseErrorMessage: String?


    let gate: FrameUploadGate

    private let minimumPoseInterval: TimeInterval
    private let transport: any CompanionTransport
    private let now: @Sendable () -> Date
    private var configuration: CompanionConfiguration?
    private var activeGeneration: UInt64?
    private var nextPoseSequence: UInt64 = 1
    private var lastPoseOffer: Date?
    private var isPoseUploading = false
    private var uploadTask: Task<Void, Never>?
    private var poseUploadTask: Task<Void, Never>?
    private var onAuthorizationFailure: ((CompanionError) -> Void)?

    init(
        transport: any CompanionTransport,
        minimumFrameInterval: TimeInterval = CompanionProtocol.minimumFrameInterval,
        now: @escaping @Sendable () -> Date = Date.init
    ) {
        self.transport = transport
        self.gate = FrameUploadGate(minimumInterval: minimumFrameInterval)
        self.minimumPoseInterval = minimumFrameInterval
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
        self.nextPoseSequence = 1
        self.lastPoseOffer = nil
        self.isPoseUploading = false
        self.onAuthorizationFailure = onAuthorizationFailure
        self.stats = PublisherStats()
        self.lastErrorMessage = nil
        self.lastPoseErrorMessage = nil
        self.isPublishing = true
        return newID
    }

    func stop(reason: String? = nil) {
        gate.stopSession()
        uploadTask?.cancel()
        uploadTask = nil
        poseUploadTask?.cancel()
        poseUploadTask = nil
        isPoseUploading = false
        activeGeneration = nil
        configuration = nil
        isPublishing = false
        if let reason {
            lastErrorMessage = reason
        }
    }

    /// Offers an already-encoded frame directly (used by unit tests and custom pipelines).
    func submitEncodedFrame(
        _ frame: EncodedFrame,
        at timestamp: Date? = nil,
        poseEstimate: GpsPoseEstimate? = nil,
        captureTimeUnixUs: Int64? = nil,
        takeRobotReference: (@MainActor () -> RobotReference?)? = nil
    ) {
        let captureTime = timestamp ?? now()
        let acquisition = gate.tryAcquireSlot(at: captureTime)
        switch acquisition {
        case .stopped:
            return
        case .discarded:
            stats.droppedFrames &+= gate.drainDroppedCount()
        case .accepted(let generation, let sequence, let droppedCount):
            stats.droppedFrames &+= droppedCount
            enqueueUpload(
                frame: frame,
                generation: generation,
                sequence: sequence,
                poseEstimate: poseEstimate,
                capturedAt: captureTime,
                captureTimeUnixUs: captureTimeUnixUs,
                takeRobotReference: takeRobotReference
            )
        }
    }

    /// Called by the capture queue after `gate.tryAcquireSlot(at:)` accepted the slot.
    func submitAcceptedFrame(
        _ frame: EncodedFrame,
        generation: UInt64,
        sequence: UInt64,
        droppedCount: UInt64,
        poseEstimate: GpsPoseEstimate? = nil,
        capturedAt: Date? = nil,
        captureTimeUnixUs: Int64? = nil,
        takeRobotReference: (@MainActor () -> RobotReference?)? = nil
    ) {
        stats.droppedFrames &+= droppedCount
        enqueueUpload(
            frame: frame,
            generation: generation,
            sequence: sequence,
            poseEstimate: poseEstimate,
            capturedAt: capturedAt,
            captureTimeUnixUs: captureTimeUnixUs,
            takeRobotReference: takeRobotReference
        )
    }

    /// Publishes a freshly solved, calibrated optical GPS pose observation if enabled.
    ///
    /// Rejects non-calibrated, stale, or non-finite estimates. Discards observations while
    /// a previous pose upload is in flight so only fresh observations are transmitted.
    /// Callers must pass `projection` only when its `frameSequence` matches an already
    /// uploaded JPEG from the exact same capture.
    func submitPoseObservation(
        _ estimate: GpsPoseEstimate,
        capturedAt: Date,
        captureTimeUnixUs: Int64? = nil,
        projection: PoseProjection? = nil,
        generation: UInt64? = nil,
        takeRobotReference: (@MainActor () -> RobotReference?)? = nil
    ) {
        guard let task = startPoseUploadTask(
            estimate,
            capturedAt: capturedAt,
            captureTimeUnixUs: captureTimeUnixUs,
            projection: projection,
            generation: generation,
            takeRobotReference: takeRobotReference
        ) else {
            return
        }
        poseUploadTask = task
    }

    private func startPoseUploadTask(
        _ estimate: GpsPoseEstimate,
        capturedAt: Date,
        captureTimeUnixUs: Int64?,
        projection: PoseProjection?,
        generation: UInt64?,
        takeRobotReference: (@MainActor () -> RobotReference?)? = nil
    ) -> Task<Void, Never>? {
        guard isPublishing,
              let activeGeneration,
              generation == nil || generation == activeGeneration,
              let configuration,
              let cameraID
        else {
            return nil
        }

        // Only transmit poses computed from real calibrated camera intrinsics.
        guard estimate.intrinsicsSource == .captureDevice || estimate.intrinsicsSource == .manual else {
            return nil
        }
        guard estimate.xM.isFinite, estimate.yM.isFinite, estimate.headingRad.isFinite else {
            return nil
        }
        guard now().timeIntervalSince(capturedAt) <= CompanionProtocol.maxPoseStaleness else {
            stats.droppedPoses &+= 1
            return nil
        }
        guard !isPoseUploading else {
            stats.droppedPoses &+= 1
            return nil
        }

        if projection == nil, let lastPoseOffer,
           capturedAt.timeIntervalSince(lastPoseOffer) < minimumPoseInterval {
            return nil
        }
        lastPoseOffer = capturedAt
        let validatedProjection = (projection?.isValid == true) ? projection : nil
        let sequence = nextPoseSequence
        nextPoseSequence &+= 1
        isPoseUploading = true
        stats.lastPoseSequence = sequence

        let transport = self.transport
        let now = self.now
        let sessionGen = activeGeneration

        let task = Task { [weak self] in
            defer {
                if let self, self.activeGeneration == sessionGen {
                    self.isPoseUploading = false
                }
            }
            do {
                guard !Task.isCancelled, self?.activeGeneration == sessionGen else { return }
                let reference = estimate.fieldMap == nil ? nil : takeRobotReference?()
                let observation = estimate.asPoseObservation(
                    sequence: sequence,
                    projection: validatedProjection,
                    captureTimeUnixUs: captureTimeUnixUs,
                    robotReference: reference.flatMap { $0.isFresh(at: now()) ? $0 : nil }
                )
                try await transport.uploadPose(
                    configuration: configuration,
                    cameraID: cameraID,
                    pose: observation
                )
                guard !Task.isCancelled, let self, self.activeGeneration == sessionGen else { return }
                self.stats.uploadedPoses &+= 1
                self.stats.lastPosePublishedAt = now()
                self.lastPoseErrorMessage = nil
                self.poseUploadTask = nil
            } catch is CancellationError {
                guard let self, self.activeGeneration == sessionGen else { return }
                self.poseUploadTask = nil
            } catch let error as CompanionError {
                guard let self, self.activeGeneration == sessionGen else { return }
                self.poseUploadTask = nil
                self.stats.failedPoses &+= 1
                self.lastPoseErrorMessage = error.errorDescription
                if error.stopsPublishing {
                    let callback = self.onAuthorizationFailure
                    self.stop(reason: error.errorDescription)
                    if error.isAuthorizationFailure {
                        callback?(error)
                    }
                }
            } catch {
                guard let self, self.activeGeneration == sessionGen else { return }
                self.poseUploadTask = nil
                self.stats.failedPoses &+= 1
                self.lastPoseErrorMessage = "Pose upload failed."
            }
        }
        return task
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

    private func enqueueUpload(
        frame: EncodedFrame,
        generation: UInt64,
        sequence: UInt64,
        poseEstimate: GpsPoseEstimate?,
        capturedAt: Date?,
        captureTimeUnixUs: Int64?,
        takeRobotReference: (@MainActor () -> RobotReference?)? = nil
    ) {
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

                // Keep the FrameUploadGate slot held until the paired pose POST finishes
                // so a subsequent JPEG can never overtake this capture's pose on the Hub.
                if let poseEstimate, let capturedAt {
                    let projection = poseEstimate.makeProjection(
                        frameSequence: sequence,
                        jpegWidth: frame.width,
                        jpegHeight: frame.height
                    )
                    if (poseEstimate.fieldMap == nil || projection != nil),
                       let poseTask = self.startPoseUploadTask(
                        poseEstimate,
                        capturedAt: capturedAt,
                        captureTimeUnixUs: captureTimeUnixUs,
                        projection: projection,
                        generation: generation,
                        takeRobotReference: takeRobotReference
                    ) {
                        self.poseUploadTask = poseTask
                        await poseTask.value
                    }
                }
                if self.activeGeneration == generation {
                    self.uploadTask = nil
                }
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
