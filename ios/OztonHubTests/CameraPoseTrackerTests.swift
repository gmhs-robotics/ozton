import XCTest
@testable import OztonHub

final class CameraPoseTrackerTests: XCTestCase {
    // Capture at 30 fps and use offsets so duplicate timestamps are easy to exercise.
    private let frameInterval: UInt64 = 33_333
    private let start: UInt64 = 1_000_000

    func testIsolatedPoseJumpDoesNotMoveTheTrackedField() throws {
        var tracker = CameraPoseTracker()
        XCTAssertNil(tracker.observe(pose(), at: start))
        XCTAssertNil(tracker.observe(pose(), at: time(1)))
        XCTAssertNil(tracker.observe(pose(), at: time(1)))
        XCTAssertNotNil(tracker.observe(pose(), at: time(2)))
        XCTAssertNil(tracker.observe(pose(x: 3.39, heading: 0.9), at: time(3)))
        XCTAssertNil(tracker.observe(nil, at: time(4)))
        let recovered = try XCTUnwrap(tracker.observe(pose(x: 0.02), at: time(5)))
        XCTAssertLessThan(abs(recovered.xM), 0.02)
    }

    func testSustainedChangeAcquiresNewLockWithoutInterpolatingAcrossTheGap() throws {
        var tracker = CameraPoseTracker()
        for frame in 0...2 {
            _ = tracker.observe(pose(), at: time(frame))
        }
        XCTAssertNil(tracker.observe(nil, at: time(7)))
        XCTAssertNil(tracker.observe(pose(x: 2), at: time(8)))
        XCTAssertNil(tracker.observe(pose(x: 2.02), at: time(9)))
        let reacquired = try XCTUnwrap(tracker.observe(pose(x: 2.01), at: time(10)))
        XCTAssertEqual(reacquired.xM, 2.01, accuracy: 1e-9)
    }

    func testAlternatingFixesCannotAcquireAFalseLock() {
        var tracker = CameraPoseTracker()
        for frame in 0...12 {
            XCTAssertNil(tracker.observe(pose(x: frame.isMultiple(of: 2) ? 0 : 1), at: time(frame)))
        }
    }

    func testStationaryJitterIsSmoothedAcrossHeadingWrap() throws {
        var tracker = CameraPoseTracker()
        for frame in 0...2 {
            _ = tracker.observe(pose(heading: .pi), at: time(frame))
        }
        for frame in 3...20 {
            let sign = frame.isMultiple(of: 2) ? -1.0 : 1.0
            let fix = pose(x: sign * 0.085, heading: .pi + sign * 0.02)
            let tracked = try XCTUnwrap(tracker.observe(fix, at: time(frame)))
            XCTAssertLessThan(abs(tracked.xM), 0.04)
            XCTAssertLessThan(abs(abs(tracked.headingRad) - .pi), 0.01)
        }
    }

    func testSmoothingAdaptsToCameraMotion() throws {
        var tracker = CameraPoseTracker()
        for frame in 0...2 {
            _ = tracker.observe(pose(), at: time(frame))
        }
        for frame in 3...19 {
            let motion = Double(frame - 2)
            _ = tracker.observe(pose(x: motion * 0.02, heading: motion * 0.07), at: time(frame))
        }
        let tracked = try XCTUnwrap(tracker.observe(pose(x: 0.36, heading: 1.26), at: time(20)))
        XCTAssertEqual(tracked.xM, 0.36, accuracy: 0.06)
        XCTAssertEqual(tracked.headingRad, 1.26, accuracy: 0.09)
    }

    private func time(_ frame: Int) -> UInt64 {
        start + UInt64(frame) * frameInterval
    }

    private func pose(x: Double = 0, heading: Double = 0) -> GpsPoseEstimate {
        GpsPoseEstimate(
            xM: x, yM: 0, zM: 1, headingRad: heading,
            reprojectionRMSEPx: 0.4, inlierRatio: 1, pointCount: 12,
            stripIDs: [1], intrinsicsSource: .synthetic,
            forwardVector: SIMD3(-sin(heading), cos(heading), 0)
        )
    }
}
