import Foundation
import simd
import XCTest
@testable import OztonHub

final class GpsFieldGeometryTests: XCTestCase {
    func testCodeMatchesToggleSpecificationsDrawingFromMarkersRs() {
        let code = GpsFieldGeometry.code
        XCTAssertEqual(code.count, 510)
        // Bottom row of the Toggle Specifications elevation, left to right (from markers.rs).
        let drawing = Array("10010110011010100101010101100110")
        let expected = drawing.map { $0 == "1" }

        let found = (0..<code.count).contains { start in
            expected.enumerated().allSatisfy { offset, darkBottom in
                !code[(start + offset) % code.count] == darkBottom
            }
        }
        XCTAssertTrue(found, "Generated Manchester LFSR code must match markers.rs reference sequence.")
    }

    func testStripCoordinatesMatchOztonFieldAxes() {
        let w = GpsFieldGeometry.innerWallM
        let p = GpsFieldGeometry.wallPlaneM

        let s1 = GpsFieldGeometry.strip(id: 1)!
        XCTAssertEqual(s1.phase, 80)
        XCTAssertEqual(s1.startTopCorner.x, p, accuracy: 1e-9)
        XCTAssertEqual(s1.startTopCorner.y, w, accuracy: 1e-9)
        XCTAssertEqual(s1.columnTangent, SIMD3(0, -1, 0))
        XCTAssertEqual(s1.inwardNormal, SIMD3(-1, 0, 0))

        let s2 = GpsFieldGeometry.strip(id: 2)!
        XCTAssertEqual(s2.phase, 207)
        XCTAssertEqual(s2.startTopCorner.x, w, accuracy: 1e-9)
        XCTAssertEqual(s2.startTopCorner.y, -p, accuracy: 1e-9)
        XCTAssertEqual(s2.columnTangent, SIMD3(-1, 0, 0))
        XCTAssertEqual(s2.inwardNormal, SIMD3(0, 1, 0))

        let s3 = GpsFieldGeometry.strip(id: 3)!
        XCTAssertEqual(s3.phase, 334)
        XCTAssertEqual(s3.startTopCorner.x, -p, accuracy: 1e-9)
        XCTAssertEqual(s3.startTopCorner.y, -w, accuracy: 1e-9)
        XCTAssertEqual(s3.columnTangent, SIMD3(0, 1, 0))

        let s4 = GpsFieldGeometry.strip(id: 4)!
        XCTAssertEqual(s4.phase, 461)
        XCTAssertEqual(s4.startTopCorner.x, -w, accuracy: 1e-9)
        XCTAssertEqual(s4.startTopCorner.y, p, accuracy: 1e-9)
        XCTAssertEqual(s4.columnTangent, SIMD3(1, 0, 0))
    }

    func testHeadingConventions() {
        XCTAssertEqual(GpsFieldGeometry.headingRad(fromForwardVector: SIMD3(0, 1, 0))!, 0, accuracy: 1e-9)
        XCTAssertEqual(GpsFieldGeometry.headingRad(fromForwardVector: SIMD3(-1, 0, 0))!, .pi / 2, accuracy: 1e-9)
        XCTAssertEqual(GpsFieldGeometry.headingRad(fromForwardVector: SIMD3(1, 0, 0))!, -.pi / 2, accuracy: 1e-9)
        XCTAssertNil(GpsFieldGeometry.headingRad(fromForwardVector: SIMD3(0, 0, -1)))
    }

    func testMatchBitsAcceptsUniqueAndRejectsShortOrCorrupted() {
        let strip2 = GpsFieldGeometry.strip(id: 2)!
        let slice = Array(strip2.bits[10..<42])
        if case .matched(let match) = GpsFieldGeometry.matchBits(slice) {
            XCTAssertEqual(match.stripID, 2)
            XCTAssertEqual(match.startColumn, 10)
            XCTAssertEqual(match.startPhase, 217)
            XCTAssertEqual(match.matchedBits, 32)
            XCTAssertGreaterThanOrEqual(match.marginBits, 3)
        } else {
            XCTFail("Expected exact match for strip #2 cols 10..41")
        }

        // Short run rejected.
        let shortRun = Array(strip2.bits[10..<20])
        if case .rejected = GpsFieldGeometry.matchBits(shortRun) {
            // Expected
        } else {
            XCTFail("Expected short run rejection")
        }

        // Corrupted run rejected.
        var noisy = Array(strip2.bits[10..<42])
        for i in stride(from: 0, to: noisy.count, by: 2) {
            noisy[i].toggle()
        }
        if case .rejected = GpsFieldGeometry.matchBits(noisy) {
            // Expected
        } else {
            XCTFail("Expected low-agreement run rejection")
        }
    }

    @MainActor
    func testPublisherPoseSequenceSeparateMonotonicAndRejectsUncalibrated() async throws {
        let config = try CompanionConfiguration(rawBaseURL: "http://127.0.0.1:8080", rawToken: "tok")
        let transport = PoseRecordingTransport()
        let publisher = CameraPublisher(transport: transport, minimumFrameInterval: 0)

        let id1 = publisher.start(configuration: config)
        let now = Date()

        let syntheticPose = GpsPoseEstimate(
            xM: -1.0,
            yM: 1.0,
            zM: 0.9,
            headingRad: -2.2,
            reprojectionRMSEPx: 0.4,
            inlierRatio: 1.0,
            pointCount: 40,
            stripIDs: [1, 2],
            intrinsicsSource: .synthetic
        )
        // Must NOT transmit non-device/non-manual intrinsics guesses.
        publisher.submitPoseObservation(syntheticPose, capturedAt: now, captureTimeUnixUs: 1)
        XCTAssertEqual(publisher.stats.lastPoseSequence, 0)

        let livePose = GpsPoseEstimate(
            xM: -1.0,
            yM: 1.0,
            zM: 0.9,
            headingRad: -2.2,
            reprojectionRMSEPx: 0.4,
            inlierRatio: 1.0,
            pointCount: 40,
            stripIDs: [1, 2],
            intrinsicsSource: .captureDevice,
            fieldMap: FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
        )
        // Stale pose must be discarded without incrementing sequence.
        publisher.submitPoseObservation(livePose, capturedAt: now.addingTimeInterval(-5.0), captureTimeUnixUs: 1)
        XCTAssertEqual(publisher.stats.lastPoseSequence, 0)
        XCTAssertEqual(publisher.stats.droppedPoses, 1)

        publisher.submitPoseObservation(livePose, capturedAt: now, captureTimeUnixUs: 2)
        publisher.submitPoseObservation(livePose, capturedAt: now, captureTimeUnixUs: 3)
        try await Task.sleep(for: .milliseconds(100))

        let recorded1 = await transport.poses
        XCTAssertEqual(recorded1.count, 2)
        XCTAssertEqual(recorded1.map(\.0), [id1, id1])
        XCTAssertEqual(recorded1.map(\.1.sequence), [1, 2])
        XCTAssertEqual(publisher.stats.uploadedPoses, 2)

        // Restart resets pose sequence to 1 under a new UUID.
        let id2 = publisher.start(configuration: config)
        XCTAssertNotEqual(id1, id2)
        publisher.submitPoseObservation(livePose, capturedAt: Date(), captureTimeUnixUs: 4)
        try await Task.sleep(for: .milliseconds(100))

        let recorded2 = await transport.poses
        XCTAssertEqual(recorded2.last?.0, id2)
        XCTAssertEqual(recorded2.last?.1.sequence, 1)
        XCTAssertNil(recorded2.last?.1.projection)
    }

    @MainActor
    func testProjectionOnlySentAfterSameCaptureFrameUploadSucceeds() async throws {
        let config = try CompanionConfiguration(rawBaseURL: "http://127.0.0.1:8080", rawToken: "tok")
        let transport = PoseRecordingTransport()
        let publisher = CameraPublisher(transport: transport, minimumFrameInterval: 0.0)
        _ = publisher.start(configuration: config, previewEnabled: true)

        let intrinsics = CameraIntrinsics(
            fx: 920, fy: 1140, cx: 310, cy: 540, width: 720, height: 1280, source: .captureDevice
        )
        let estimate = GpsPoseEstimate(
            xM: 0.0, yM: -3.0, zM: 2.0, headingRad: 0.0,
            reprojectionRMSEPx: 0.3, inlierRatio: 1.0, pointCount: 36,
            stripIDs: [1, 2], intrinsicsSource: .captureDevice,
            forwardVector: SIMD3(0, 0.8, -0.6), upVector: SIMD3(0, 0.6, 0.8),
            intrinsics: intrinsics, fieldMap: FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
        )
        let frame = EncodedFrame(data: Data([0xFF, 0xD8, 0xFF, 0xD9]), width: 720, height: 1280)

        // Frame 1 succeeds -> pose 1 uploaded AFTER frame 1 with projection.frameSequence == 1.
        publisher.submitEncodedFrame(frame, at: Date(), poseEstimate: estimate, captureTimeUnixUs: 1)
        try await Task.sleep(nanoseconds: 80_000_000)

        let events1 = await transport.events
        XCTAssertEqual(events1, ["frame:1", "pose:1:frame=1"])

        // Frame 2 fails -> no pose uploaded for frame 2!
        await transport.setFailNextFrame(true)
        publisher.submitEncodedFrame(frame, at: Date(), poseEstimate: estimate, captureTimeUnixUs: 2)
        try await Task.sleep(nanoseconds: 80_000_000)

        let events2 = await transport.events
        XCTAssertEqual(events2, ["frame:1", "pose:1:frame=1", "frame-fail:2"])
        XCTAssertEqual(publisher.stats.uploadedPoses, 1)
    }

    @MainActor
    func testFrameGateHeldUntilPairedPoseCompletes() async throws {
        let config = try CompanionConfiguration(rawBaseURL: "http://127.0.0.1:8080", rawToken: "tok")
        let transport = PoseRecordingTransport()
        let publisher = CameraPublisher(transport: transport, minimumFrameInterval: 0.0)
        _ = publisher.start(configuration: config, previewEnabled: true)

        let intrinsics = CameraIntrinsics(
            fx: 920, fy: 1140, cx: 310, cy: 540, width: 720, height: 1280, source: .captureDevice
        )
        let estimate = GpsPoseEstimate(
            xM: 0.0, yM: -3.0, zM: 2.0, headingRad: 0.0,
            reprojectionRMSEPx: 0.3, inlierRatio: 1.0, pointCount: 36,
            stripIDs: [1, 2], intrinsicsSource: .captureDevice,
            forwardVector: SIMD3(0, 0.8, -0.6), upVector: SIMD3(0, 0.6, 0.8),
            intrinsics: intrinsics, fieldMap: FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
        )
        let frame = EncodedFrame(data: Data([0xFF, 0xD8, 0xFF, 0xD9]), width: 720, height: 1280)

        await transport.setHoldNextPose(true)
        publisher.submitEncodedFrame(frame, at: Date(), poseEstimate: estimate, captureTimeUnixUs: 1)

        let poseStarted = await transport.waitForPoseStart()
        XCTAssertTrue(poseStarted)

        // Newer frame offered while pose 1 is still in flight MUST be discarded.
        publisher.submitEncodedFrame(frame, at: Date(), poseEstimate: nil)
        XCTAssertEqual(publisher.stats.droppedFrames, 1)
        let eventsWhileHeld = await transport.events
        XCTAssertEqual(eventsWhileHeld, ["frame:1", "pose-start:1:frame=1"])

        // Release stalled pose 1; subsequent frame must now be accepted.
        await transport.releaseHeldPose()
        try await Task.sleep(nanoseconds: 50_000_000)

        publisher.submitEncodedFrame(frame, at: Date(), poseEstimate: nil)
        try await Task.sleep(nanoseconds: 50_000_000)

        let finalEvents = await transport.events
        XCTAssertEqual(finalEvents, ["frame:1", "pose-start:1:frame=1", "pose:1:frame=1", "frame:2"])
        XCTAssertEqual(publisher.stats.uploadedFrames, 2)
        XCTAssertEqual(publisher.stats.uploadedPoses, 1)
        XCTAssertEqual(publisher.stats.droppedFrames, 1)
    }
}

private actor PoseRecordingTransport: CompanionTransport {
    private(set) var poses: [(String, PoseObservation)] = []
    private(set) var events: [String] = []
    private var failNextFrame = false
    private var holdNextPose = false
    private var poseStarted = false
    private var poseStartWaiter: CheckedContinuation<Bool, Never>?
    private var heldPoseContinuation: CheckedContinuation<Void, Never>?

    func setFailNextFrame(_ fail: Bool) {
        failNextFrame = fail
    }

    func setHoldNextPose(_ hold: Bool) {
        holdNextPose = hold
    }

    func waitForPoseStart() async -> Bool {
        if poseStarted { return true }
        return await withCheckedContinuation { continuation in
            poseStartWaiter = continuation
        }
    }

    func releaseHeldPose() {
        let cont = heldPoseContinuation
        heldPoseContinuation = nil
        cont?.resume()
    }

    func fetchStatus(configuration: CompanionConfiguration) async throws -> HubStatus {
        HubStatus(schemaVersion: 1, sessions: [])
    }

    func uploadFrame(
        configuration: CompanionConfiguration,
        cameraID: String,
        sequence: UInt64,
        jpegData: Data
    ) async throws {
        if failNextFrame {
            failNextFrame = false
            events.append("frame-fail:\(sequence)")
            throw CompanionError.serverError(statusCode: 503)
        }
        events.append("frame:\(sequence)")
    }

    func uploadPoses(
        configuration: CompanionConfiguration,
        cameraID: String,
        poses batch: [PoseObservation]
    ) async throws {
        for pose in batch {
            let projTag = pose.projection?.frameSequence.map { ":frame=\($0)" } ?? ":no-proj"
            if holdNextPose {
                holdNextPose = false
                poseStarted = true
                events.append("pose-start:\(pose.sequence)\(projTag)")
                let waiter = poseStartWaiter
                poseStartWaiter = nil
                waiter?.resume(returning: true)
                await withCheckedContinuation { continuation in
                    heldPoseContinuation = continuation
                }
            }
            events.append("pose:\(pose.sequence)\(projTag)")
            poses.append((cameraID, pose))
        }
    }
}
