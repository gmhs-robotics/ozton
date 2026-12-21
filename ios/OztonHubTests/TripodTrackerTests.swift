import CoreMedia
import XCTest
@testable import OztonHub

final class TripodTrackerTests: XCTestCase {
    private let k = CameraIntrinsics(fx: 860, fy: 860, cx: 640, cy: 360,
                                     width: 1280, height: 720, source: .captureDevice)
    private let map = FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
    private let mount = ChassisTagMount(id: 200, sizeM: 0.15, heightM: 0.22,
                                        rightM: 0.1, forwardM: 0, topYawRad: 0.5)
    private let first: Int64 = 1_797_789_600_000_000

    func testStationaryLockWithholdsWithoutVerificationAndCannotRecoverAfterMovement() throws {
        var tracker = TripodTracker()
        let request = TripodRequest(id: UUID(), mount: mount)
        tracker.setRequest(request)

        for i in 0..<7 {
            _ = tracker.observe(analysis: frame(walls: [1]), intrinsics: k, orientation: .up,
                                captureUnixUs: first + Int64(i) * 100_000)
        }
        XCTAssertNil(tracker.anchor)
        for i in 7...12 {
            _ = tracker.observe(analysis: frame(), intrinsics: k, orientation: .up,
                                captureUnixUs: first + Int64(i) * 100_000)
        }
        XCTAssertEqual(tracker.anchor?.request.id, request.id)
        let fitted = frame(fit: RobotTagFit(xM: 0.42, yM: -0.31, headingRad: 0.6,
                                           confidence: 0.8, reprojectionRMSEPx: 0.9))
        let verified = tracker.observe(analysis: fitted, intrinsics: k, orientation: .up,
                                       captureUnixUs: first + 1_300_000)
        let reference = try XCTUnwrap(verified.reference)
        XCTAssertEqual(reference.lockID, request.id.uuidString.lowercased())
        XCTAssertEqual(reference.captureUnixUs, first + 1_300_000)

        XCTAssertNil(tracker.observe(analysis: fitted, intrinsics: k, orientation: .up,
                                     captureUnixUs: first + 1_300_000).reference)
        XCTAssertNil(tracker.observe(analysis: .unavailable, intrinsics: nil, orientation: .up,
                                     captureUnixUs: first + 1_400_000).reference)
        XCTAssertNotNil(tracker.anchor)
        guard case .invalidated(request.id) = tracker.observe(
            analysis: frame(x: 0.1), intrinsics: k, orientation: .up, captureUnixUs: first + 1_500_000
        ) else { return XCTFail("Verified motion must invalidate the lock") }
        XCTAssertNil(tracker.anchor)
        XCTAssertNil(tracker.observe(analysis: fitted, intrinsics: k, orientation: .up,
                                     captureUnixUs: first + 1_600_000).reference)
        tracker.setRequest(nil)
        XCTAssertNil(tracker.observe(analysis: fitted, intrinsics: k, orientation: .up,
                                     captureUnixUs: first + 1_700_000).id)
    }

    func testOrientationChangeInvalidatesEvenWithoutAGPSFix() {
        var tracker = TripodTracker()
        tracker.setRequest(TripodRequest(id: UUID(), mount: mount))
        for i in 0...5 {
            _ = tracker.observe(analysis: frame(), intrinsics: k, orientation: .up,
                                captureUnixUs: first + Int64(i) * 100_000)
        }
        XCTAssertNotNil(tracker.anchor)
        guard case .invalidated = tracker.observe(analysis: .unavailable, intrinsics: nil, orientation: .right,
                                                  captureUnixUs: first + 600_000) else {
            return XCTFail("A capture orientation change must invalidate the lock")
        }
    }

    func testExposureUsesPresentationTimeAndRejectsStaleClock() {
        let now = Date(timeIntervalSince1970: 1_797_789_600)
        var clock = CameraExposureClock()
        let first = clock.unixMicroseconds(for: CMTime(seconds: 9.95, preferredTimescale: 1_000),
                                           hostNow: CMTime(seconds: 10, preferredTimescale: 1_000), wallNow: now)
        XCTAssertEqual(first, 1_797_789_599_950_000)
        let next = clock.unixMicroseconds(for: CMTime(seconds: 10.05, preferredTimescale: 1_000),
                                          hostNow: CMTime(seconds: 10.1, preferredTimescale: 1_000),
                                          wallNow: now.addingTimeInterval(0.1))
        XCTAssertEqual(next, 1_797_789_600_050_000)
        XCTAssertNil(clock.unixMicroseconds(for: CMTime(seconds: 9, preferredTimescale: 1_000),
                                            hostNow: CMTime(seconds: 10.1, preferredTimescale: 1_000), wallNow: now))
    }

    func testReferenceGateRejectsStaleRepeatedOutOfOrderAndInvalidatedCaptures() {
        let lock = UUID().uuidString.lowercased()
        let now = Date(timeIntervalSince1970: Double(first + 200_000) / 1_000_000)
        func sample(_ capture: Int64, id: String = lock) -> RobotReference {
            RobotReference(lockID: id, tagID: 200, captureUnixUs: capture,
                           xM: 0.42, yM: -0.31, headingRad: 0.6, confidence: 0.8, reprojectionRMSEPx: 0.9)
        }
        let older = sample(first)
        let current = sample(first + 100_000)
        var gate = TripodReferenceGate()
        XCTAssertNil(gate.take(older, verified: nil, now: now))
        XCTAssertNil(gate.take(current, verified: older, now: now))
        XCTAssertNil(gate.take(older, verified: sample(first + 100_000, id: UUID().uuidString.lowercased()), now: now))
        XCTAssertEqual(gate.take(current, verified: current, now: now), current)
        XCTAssertNil(gate.take(older, verified: current, now: now))
        XCTAssertNil(gate.take(current, verified: current, now: now))
        XCTAssertNil(gate.take(sample(first + 200_000), verified: sample(first + 200_000),
                               now: now.addingTimeInterval(1)))
    }

    func testRobotReferenceFixtureRoundTripAndPoseObservation() throws {
        let fixtureURL = URL(fileURLWithPath: #filePath)
            .deletingLastPathComponent() // OztonHubTests
            .deletingLastPathComponent() // ios
            .deletingLastPathComponent() // repo root
            .appending(path: "hub/ozton-hub/companion/v1/robot-reference.json")
        let data = try Data(contentsOf: fixtureURL)
        let ref = try JSONDecoder().decode(RobotReference.self, from: data)
        XCTAssertEqual(ref.lockID, "c1a460f0-8693-4204-8362-e93eaaceaade")
        XCTAssertEqual(ref.tagID, 200)
        XCTAssertEqual(ref.captureUnixUs, 1_797_789_600_000_000)
        XCTAssertEqual(ref.xM, 0.42, accuracy: 1e-6)
        XCTAssertEqual(ref.yM, -0.31, accuracy: 1e-6)
        XCTAssertEqual(ref.headingRad, 0.6, accuracy: 1e-6)
        XCTAssertEqual(ref.confidence, 0.8, accuracy: 1e-6)
        XCTAssertEqual(ref.reprojectionRMSEPx, 0.9, accuracy: 1e-6)
        XCTAssertTrue(ref.isFresh(at: Date(timeIntervalSince1970: 1_797_789_600.1)))
        XCTAssertFalse(ref.isFresh(at: Date(timeIntervalSince1970: 1_797_789_601.0)))

        let obs = PoseObservation(
            sequence: 7,
            xM: -1.1,
            yM: -1.2,
            headingRad: -0.5,
            projection: PoseProjection(
                frameSequence: 7,
                heightM: 1.35,
                forward: [0.6, 0.8, 0.0],
                up: [0.0, 0.0, 1.0],
                fx: 0.6,
                fy: 1.06,
                cx: 0.5,
                cy: 0.5,
                fieldMap: FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
            ),
            robotReference: ref
        )
        let encoded = try JSONEncoder().encode(obs)
        let decoded = try JSONDecoder().decode(PoseObservation.self, from: encoded)
        XCTAssertEqual(decoded, obs)
    }

    private func frame(x: Double = 0, walls: [Int] = [1, 2], fit: RobotTagFit? = nil) -> FieldAnalysis {
        FieldAnalysis(outlines: [], pose: GpsPoseEstimate(
            xM: x, yM: 0, zM: 1, headingRad: 0, reprojectionRMSEPx: 0.6, inlierRatio: 1,
            pointCount: 8, stripIDs: walls, intrinsicsSource: .captureDevice, intrinsics: k, fieldMap: map
        ), status: .localized, robotFit: fit)
    }
}
