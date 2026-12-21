import Foundation
import XCTest
@testable import OztonHub

@MainActor
final class CameraPublisherTests: XCTestCase {
    private func makeConfig() throws -> CompanionConfiguration {
        try CompanionConfiguration(rawBaseURL: "http://127.0.0.1:8080", rawToken: "test-token")
    }

    private func makeFrame() throws -> EncodedFrame {
        let data = try FixtureLoader.loadData(named: "frame.jpg")
        return EncodedFrame(data: data, width: 160, height: 120)
    }

    func testSequentialUploadDiscardsWhileInFlightAndNeverSendsPose() async throws {
        let config = try makeConfig()
        let frame = try makeFrame()
        let transport = FakeCompanionTransport()
        let publisher = CameraPublisher(transport: transport, minimumFrameInterval: 0.2)

        let id1 = publisher.start(configuration: config, previewEnabled: true)
        let t0 = Date(timeIntervalSince1970: 1_000)

        publisher.submitEncodedFrame(frame, at: t0)
        // Arrives while first upload is suspended -> must be discarded.
        publisher.submitEncodedFrame(frame, at: t0.addingTimeInterval(0.3))
        publisher.submitEncodedFrame(frame, at: t0.addingTimeInterval(0.6))

        let started = await transport.waitForUploadStart(count: 1)
        XCTAssertTrue(started)

        await transport.finishNextUpload(with: .success(()))
        try await waitUntil { publisher.stats.uploadedFrames == 1 }

        // Too soon after t0 (< 0.2s) -> discarded.
        publisher.submitEncodedFrame(frame, at: t0.addingTimeInterval(0.1))
        // After 0.2s -> accepted with sequence 2.
        publisher.submitEncodedFrame(frame, at: t0.addingTimeInterval(0.25))
        let secondStarted = await transport.waitForUploadStart(count: 2)
        XCTAssertTrue(secondStarted)
        await transport.finishNextUpload(with: .success(()))
        try await waitUntil { publisher.stats.uploadedFrames == 2 }

        let records = await transport.uploadedFrames
        let poseCount = await transport.poseUploadCount
        XCTAssertEqual(records.map(\.sequence), [1, 2])
        XCTAssertEqual(records.map(\.cameraID), [id1, id1])
        XCTAssertEqual(poseCount, 0)
        XCTAssertEqual(publisher.stats.droppedFrames, 3)

        // Restarting assigns a fresh lowercased UUID and resets sequence to 1.
        let id2 = publisher.start(configuration: config, previewEnabled: true)
        XCTAssertNotEqual(id1, id2)
        XCTAssertEqual(id2, id2.lowercased())

        publisher.submitEncodedFrame(frame, at: t0.addingTimeInterval(1.0))
        let thirdStarted = await transport.waitForUploadStart(count: 3)
        XCTAssertTrue(thirdStarted)
        await transport.finishNextUpload(with: .success(()))
        try await waitUntil { publisher.stats.uploadedFrames == 1 }

        let finalRecords = await transport.uploadedFrames
        XCTAssertEqual(finalRecords.last?.cameraID, id2)
        XCTAssertEqual(finalRecords.last?.sequence, 1)
    }

    func testStopsOnUnauthorizedAndStaleSequence() async throws {
        let config = try makeConfig()
        let frame = try makeFrame()
        let transport = FakeCompanionTransport()
        let publisher = CameraPublisher(transport: transport, minimumFrameInterval: 0.0)

        var authCallbackCalled = false
        _ = publisher.start(configuration: config, previewEnabled: true, onAuthorizationFailure: { _ in
            authCallbackCalled = true
        })
        publisher.submitEncodedFrame(frame, at: Date(timeIntervalSince1970: 1_000))
        _ = await transport.waitForUploadStart(count: 1)
        await transport.finishNextUpload(with: .failure(CompanionError.unauthorized(statusCode: 401)))
        try await waitUntil { !publisher.isPublishing }
        XCTAssertTrue(authCallbackCalled)
        XCTAssertEqual(publisher.stats.failedFrames, 1)

        _ = publisher.start(configuration: config, previewEnabled: true)
        publisher.submitEncodedFrame(frame, at: Date(timeIntervalSince1970: 1_001))
        _ = await transport.waitForUploadStart(count: 2)
        await transport.finishNextUpload(with: .failure(CompanionError.staleSequence))
        try await waitUntil { !publisher.isPublishing }
        XCTAssertEqual(publisher.stats.failedFrames, 1)
    }

    func testTransientCapacityErrorDoesNotStopPublisher() async throws {
        let config = try makeConfig()
        let frame = try makeFrame()
        let transport = FakeCompanionTransport()
        let publisher = CameraPublisher(transport: transport, minimumFrameInterval: 0.0)

        _ = publisher.start(configuration: config, previewEnabled: true)
        publisher.submitEncodedFrame(frame, at: Date(timeIntervalSince1970: 1_000))
        _ = await transport.waitForUploadStart(count: 1)
        await transport.finishNextUpload(with: .failure(CompanionError.capacityExceeded))
        try await waitUntil { publisher.stats.failedFrames == 1 }

        XCTAssertTrue(publisher.isPublishing)
        XCTAssertNotNil(publisher.lastErrorMessage)
    }

    func testUploadsMappedPoseOnlyAfterMatchingJPEG() async throws {
        let config = try makeConfig()
        let frame = try makeFrame()
        let transport = FakeCompanionTransport()
        let now = Date(timeIntervalSince1970: 1_000)
        let publisher = CameraPublisher(transport: transport, minimumFrameInterval: 0, now: { now })
        let map = FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
        let intrinsics = CameraIntrinsics(fx: 130, fy: 130, cx: 80, cy: 60,
                                          width: 160, height: 120, source: .captureDevice)
        let pose = GpsPoseEstimate(xM: 0.25, yM: 0, zM: 0.95, headingRad: 0,
                                   reprojectionRMSEPx: 0.3, inlierRatio: 1,
                                   pointCount: 16, stripIDs: [1, 2], intrinsicsSource: .captureDevice,
                                   intrinsics: intrinsics, fieldMap: map)
        _ = publisher.start(configuration: config, previewEnabled: true)

        let reference = RobotReference(
            lockID: UUID().uuidString.lowercased(), tagID: 200, captureUnixUs: 1_000_000_000,
            xM: 0.42, yM: -0.31, headingRad: 0.6, confidence: 0.8, reprojectionRMSEPx: 0.9
        )
        @MainActor
        final class Verification {
            var active = true
            var consumptionCount = 0
        }
        let verification = Verification()
        let take: @MainActor () -> RobotReference? = {
            verification.consumptionCount += 1
            return verification.active ? reference : nil
        }
        publisher.submitEncodedFrame(
            frame, at: now, poseEstimate: pose, captureTimeUnixUs: reference.captureUnixUs, takeRobotReference: take
        )
        _ = await transport.waitForUploadStart(count: 1)
        let awaitingJPEG = await transport.uploadedPoses
        XCTAssertTrue(awaitingJPEG.isEmpty)
        XCTAssertEqual(verification.consumptionCount, 0)
        await transport.finishNextUpload(with: .failure(CompanionError.capacityExceeded))
        try await waitUntil { publisher.stats.failedFrames == 1 }
        XCTAssertEqual(verification.consumptionCount, 0)

        publisher.submitEncodedFrame(
            frame, at: now, poseEstimate: pose, captureTimeUnixUs: reference.captureUnixUs, takeRobotReference: take
        )
        _ = await transport.waitForUploadStart(count: 2)
        await transport.finishNextUpload(with: .success(()))
        try await waitUntil { publisher.stats.uploadedPoses == 1 }
        let posts = await transport.uploadedPoses
        let paired = try XCTUnwrap(posts.first)
        XCTAssertEqual(paired.projection?.frameSequence, 2)
        XCTAssertEqual(paired.projection?.fieldMap, map)
        XCTAssertEqual(paired.robotReference, reference)
        let json = try XCTUnwrap(JSONSerialization.jsonObject(with: JSONEncoder().encode(paired)) as? [String: Any])
        let robot = try XCTUnwrap(json["robot_reference"] as? [String: Any])
        XCTAssertEqual(robot["capture_unix_us"] as? Int64, reference.captureUnixUs)
        XCTAssertEqual(robot["lock_id"] as? String, reference.lockID)

        publisher.submitEncodedFrame(
            frame, at: now, poseEstimate: pose, captureTimeUnixUs: reference.captureUnixUs + 1, takeRobotReference: take
        )
        _ = await transport.waitForUploadStart(count: 3)
        verification.active = false
        await transport.finishNextUpload(with: .success(()))
        try await waitUntil { publisher.stats.uploadedPoses == 2 }
        let afterUnlock = await transport.uploadedPoses
        XCTAssertEqual(afterUnlock.last?.projection?.frameSequence, 3)
        XCTAssertNil(afterUnlock.last?.robotReference)
    }

    func testPoseAndRobotReferenceUploadWithoutJPEG() async throws {
        let config = try makeConfig()
        let transport = FakeCompanionTransport()
        let now = Date(timeIntervalSince1970: 1_000)
        let publisher = CameraPublisher(transport: transport, now: { now })
        let map = FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
        let pose = GpsPoseEstimate(
            xM: 0.25, yM: 0, zM: 0.95, headingRad: 0, reprojectionRMSEPx: 0.3,
            inlierRatio: 1, pointCount: 16, stripIDs: [1, 2], intrinsicsSource: .captureDevice,
            intrinsics: CameraIntrinsics(fx: 130, fy: 130, cx: 80, cy: 60,
                                         width: 160, height: 120, source: .captureDevice),
            fieldMap: map
        )
        let exposure: Int64 = 999_950_000
        let reference = RobotReference(
            lockID: UUID().uuidString.lowercased(), tagID: 200, captureUnixUs: exposure,
            xM: 0.42, yM: -0.31, headingRad: 0.6, confidence: 0.8, reprojectionRMSEPx: 0.9
        )
        _ = publisher.start(configuration: config)
        publisher.submitPoseObservation(
            pose, capturedAt: Date(timeIntervalSince1970: 999.95), captureTimeUnixUs: exposure,
            takeRobotReference: { reference }
        )
        try await waitUntil { publisher.stats.uploadedPoses == 1 }
        let posts = await transport.uploadedPoses
        let observation = try XCTUnwrap(posts.first)
        XCTAssertNil(observation.projection)
        let viewpoint = try XCTUnwrap(observation.viewpoint)
        XCTAssertNil(viewpoint.frameSequence)
        XCTAssertEqual(viewpoint.imageAspectRatio, 4.0 / 3.0)
        XCTAssertEqual(viewpoint.fx, 130.0 / 160.0)
        XCTAssertEqual(viewpoint.fieldMap, map)
        XCTAssertEqual(observation.fieldMap, map)
        XCTAssertEqual(observation.robotReference, reference)
        XCTAssertEqual(observation.captureTimeUnixUs, exposure)
        XCTAssertEqual(publisher.stats.lastSequence, 0)
        let json = try XCTUnwrap(JSONSerialization.jsonObject(with: JSONEncoder().encode(observation)) as? [String: Any])
        XCTAssertEqual(json["capture_time_unix_us"] as? Int64, exposure)
        XCTAssertNotNil(json["field_map"])
        XCTAssertNil(json["projection"])
        let encodedViewpoint = try XCTUnwrap(json["viewpoint"] as? [String: Any])
        XCTAssertNil(encodedViewpoint["frame_sequence"])
        XCTAssertEqual(encodedViewpoint["image_aspect_ratio"] as? Double, 4.0 / 3.0)
    }

    private func waitUntil(
        timeout: TimeInterval = 2.0,
        condition: @escaping @MainActor () -> Bool
    ) async throws {
        let deadline = Date().addingTimeInterval(timeout)
        while !condition() {
            if Date() >= deadline {
                XCTFail("Timed out waiting for publisher state change")
                return
            }
            try await Task.sleep(nanoseconds: 10_000_000)
        }
    }
}

private actor FakeCompanionTransport: CompanionTransport {
    struct UploadedFrame: Sendable {
        let cameraID: String
        let sequence: UInt64
        let byteCount: Int
    }

    private(set) var uploadedFrames: [UploadedFrame] = []
    private(set) var uploadedPoses: [PoseObservation] = []
    var poseUploadCount: Int { uploadedPoses.count }
    private var pendingContinuation: CheckedContinuation<Void, Error>?
    private var waitContinuations: [(count: Int, continuation: CheckedContinuation<Bool, Never>)] = []

    func fetchStatus(configuration: CompanionConfiguration) async throws -> HubStatus {
        HubStatus(schemaVersion: 1, sessions: [])
    }

    func uploadFrame(
        configuration: CompanionConfiguration,
        cameraID: String,
        sequence: UInt64,
        jpegData: Data
    ) async throws {
        uploadedFrames.append(UploadedFrame(cameraID: cameraID, sequence: sequence, byteCount: jpegData.count))
        let count = uploadedFrames.count
        let ready = waitContinuations.filter { count >= $0.count }
        waitContinuations.removeAll { count >= $0.count }
        for item in ready {
            item.continuation.resume(returning: true)
        }
        try await withCheckedThrowingContinuation { continuation in
            pendingContinuation = continuation
        }
    }

    func uploadPoses(
        configuration: CompanionConfiguration,
        cameraID: String,
        poses: [PoseObservation]
    ) async throws {
        uploadedPoses.append(contentsOf: poses)
    }

    func waitForUploadStart(count: Int) async -> Bool {
        if uploadedFrames.count >= count {
            return true
        }
        return await withCheckedContinuation { continuation in
            waitContinuations.append((count: count, continuation: continuation))
        }
    }

    func finishNextUpload(with result: Result<Void, Error>) {
        let continuation = pendingContinuation
        pendingContinuation = nil
        switch result {
        case .success:
            continuation?.resume()
        case .failure(let error):
            continuation?.resume(throwing: error)
        }
    }
}
