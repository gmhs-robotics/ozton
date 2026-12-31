import Foundation
import ImageIO
import simd
import XCTest
@testable import OztonHub

final class TripodCalibrationTests: XCTestCase {
    private let fieldMap = GPSField.portable.identity

    private func makeIntrinsics(
        width: Int = 1920,
        height: Int = 1080,
        fx: Double = 1400,
        fy: Double = 1400,
        cx: Double = 960,
        cy: Double = 540,
        source: IntrinsicsSource = .captureDevice
    ) -> CameraIntrinsics {
        CameraIntrinsics(fx: fx, fy: fy, cx: cx, cy: cy, width: width, height: height, source: source)
    }

    private func makePose(
        x: Double = 0.25,
        y: Double = -0.80,
        z: Double = 1.15,
        headingRad: Double = 0.0,
        rmse: Double = 0.6,
        stripIDs: [Int] = [1, 2],
        pointCount: Int = 16,
        intrinsics: CameraIntrinsics? = nil,
        fieldMap: FieldMapIdentity? = nil,
        source: IntrinsicsSource = .captureDevice
    ) -> GpsPoseEstimate {
        // Heading 0 faces +Y; positive turns left toward -X.
        let forward = simd_normalize(SIMD3(-sin(headingRad), cos(headingRad), 0.0))
        let up = SIMD3<Double>(0, 0, 1)
        let k = intrinsics ?? makeIntrinsics(source: source)
        return GpsPoseEstimate(
            xM: x,
            yM: y,
            zM: z,
            headingRad: headingRad,
            reprojectionRMSEPx: rmse,
            inlierRatio: 1.0,
            pointCount: pointCount,
            stripIDs: stripIDs,
            intrinsicsSource: source,
            forwardVector: forward,
            upVector: up,
            intrinsics: k,
            fieldMap: fieldMap ?? self.fieldMap
        )
    }

    private func attitude(yawRad: Double) -> CameraAttitude {
        guard let value = CameraAttitude(quaternion: simd_quatd(angle: yawRad, axis: SIMD3(0, 0, 1))) else {
            fatalError("Expected valid quaternion")
        }
        return value
    }

    func testConvergesFromStablePosesOverTime() throws {
        var calibrator = TripodGPSCalibrator()
        let startUs: Int64 = 1_700_000_000_000_000
        let profile = CameraCaptureProfile(width: 1920, height: 1080, fps: 30, pixelFormat: 0)
        var locked: LockedCameraCalibration?

        for i in 0..<10 {
            let jitter = Double(i % 2 == 0 ? 1 : -1) * 0.004
            let heading = 0.15 + Double(i % 2 == 0 ? 1 : -1) * 0.002
            let stripIDs = i % 2 == 0 ? [1] : [2]
            let exposure = startUs + Int64(i) * 100_000
            let outcome = calibrator.observe(
                pose: makePose(x: 0.30 + jitter, y: -0.90 - jitter, z: 1.20, headingRad: heading, stripIDs: stripIDs),
                orientation: .right,
                exposureUnixUs: exposure,
                capturedAt: Date(timeIntervalSince1970: Double(exposure) / 1_000_000),
                expectedFieldMap: fieldMap,
                captureProfile: profile,
                attitude: attitude(yawRad: 0.0)
            )
            if case .converged(let result) = outcome {
                locked = result
                break
            }
        }

        let result = try XCTUnwrap(locked)
        XCTAssertEqual(result.sampleCount, 9)
        XCTAssertEqual(result.spanSeconds, 0.8, accuracy: 1e-6)
        XCTAssertEqual(result.pose.xM, 0.30, accuracy: 0.005)
        XCTAssertEqual(result.pose.yM, -0.90, accuracy: 0.005)
        XCTAssertEqual(result.pose.zM, 1.20, accuracy: 1e-6)
        XCTAssertEqual(result.pose.headingRad, 0.15, accuracy: 0.005)
        XCTAssertEqual(result.pose.stripIDs, [1, 2])
        XCTAssertEqual(result.orientation, .right)
        XCTAssertEqual(result.fieldMap, fieldMap)
        XCTAssertEqual(result.intrinsics.width, 1920)
        XCTAssertEqual(result.intrinsics.height, 1080)
        XCTAssertLessThanOrEqual(result.positionStdM, TripodGPSCalibrator.defaultMaxPositionStdM)
        XCTAssertLessThanOrEqual(result.angularStdRad, TripodGPSCalibrator.defaultMaxAngularStdRad)
        XCTAssertEqual(simd_length(result.pose.forwardVector), 1.0, accuracy: 1e-9)
        XCTAssertEqual(simd_length(result.pose.upVector), 1.0, accuracy: 1e-9)
        XCTAssertEqual(simd_dot(result.pose.forwardVector, result.pose.upVector), 0.0, accuracy: 1e-9)
    }

    func testUprightTagsRecoverSameChassisPoseFromBothSidesAndRear() throws {
        // A level camera views a vertical print head-on from 2.5 m away.
        // Use independent, known field offsets for the two sides and rear.
        let k = makeIntrinsics()
        let distance = 2.5
        let mounts: [(Double, Double, Double, Double, Double)] = [
            (-0.10, -0.08, -.pi / 2, -distance, 0),
            (0.10, -0.08, .pi / 2, distance, 0),
            (0.05, -0.20, 0, 0, -distance)
        ]
        for (right, forward, yaw, dx, dy) in mounts {
            let mount = ChassisTagMount(
                id: 204, sizeM: 0.0635, heightM: 0.4, rightM: right, forwardM: forward,
                topYawRad: yaw, sideMount: true
            )
            let camera = makePose(x: right + dx, y: forward + dy, z: 1.15, headingRad: yaw)
            let half = mount.sizeM / 2
            func corner(_ x: Double, _ up: Double) -> CGPoint {
                let u = k.cx + k.fx * x / distance
                let v = k.cy + k.fy * (camera.zM - mount.heightM - up) / distance
                return CGPoint(x: (u + 0.5) / Double(k.width), y: (v + 0.5) / Double(k.height))
            }
            let tag = FieldOutline(kind: .robotTag, id: mount.id, corners: [
                corner(-half, half), corner(half, half), corner(half, -half), corner(-half, -half)
            ])
            let result = try XCTUnwrap(RobotPoseComposer.fitBest(
                cameraPose: camera, tagOutlines: [tag], intrinsics: k, mounts: [mount]
            ))
            XCTAssertEqual(result.xM, 0, accuracy: 1e-6)
            XCTAssertEqual(result.yM, 0, accuracy: 1e-6)
            XCTAssertEqual(result.headingRad, 0, accuracy: 1e-6)
        }
    }

    func testObliqueSideMountRefinesYawInPixelsAndRejectsInconsistentCorners() throws {
        let camera = makePose(x: 0, y: 0)
        let intrinsics = makeIntrinsics()
        let angle = 0.65
        let mount = ChassisTagMount(
            id: 204, sizeM: 0.08, heightM: 0.4, rightM: -0.15, forwardM: -0.1,
            topYawRad: angle, sideMount: true
        )
        func fit(verticalError: Double) -> RobotTagFit? {
            func corner(_ side: Double, _ top: Double) -> CGPoint {
                let x = 0.45 + side * cos(angle) * mount.sizeM / 2
                let depth = 2.5 + side * sin(angle) * mount.sizeM / 2
                let down = camera.zM - mount.heightM - top * mount.sizeM / 2
                let u = intrinsics.cx + intrinsics.fx * x / depth
                let v = intrinsics.cy + intrinsics.fy * down / depth + side * verticalError
                return CGPoint(
                    x: (u + 0.5) / Double(intrinsics.width),
                    y: (v + 0.5) / Double(intrinsics.height)
                )
            }
            let tag = FieldOutline(kind: .robotTag, id: mount.id, corners: [
                corner(-1, 1), corner(1, 1), corner(1, -1), corner(-1, -1)
            ])
            return RobotPoseComposer.fit(
                cameraPose: camera, tagOutlines: [tag], intrinsics: intrinsics, mount: mount
            )
        }

        let result = try XCTUnwrap(fit(verticalError: 1.36))
        XCTAssertLessThan(result.reprojectionRMSEPx, 1.3)
        XCTAssertEqual(result.headingRad, 0, accuracy: 0.03)
        XCTAssertEqual(result.xM, 0.60, accuracy: 0.005)
        XCTAssertEqual(result.yM, 2.60, accuracy: 0.005)
        XCTAssertNil(fit(verticalError: 4))
    }

    func testRespectsMinimumSpanAndSampleIntervalAtHighFrameRate() {
        var calibrator = TripodGPSCalibrator()
        let startUs: Int64 = 1_700_000_000_000_000
        let frameStepUs: Int64 = 8_333 // ~120 fps

        var lastProgress: CalibrationProgress?
        for i in 0..<40 {
            let exposure = startUs + Int64(i) * frameStepUs
            let outcome = calibrator.observe(
                pose: makePose(),
                orientation: .up,
                exposureUnixUs: exposure,
                capturedAt: Date(timeIntervalSince1970: Double(exposure) / 1_000_000),
                expectedFieldMap: fieldMap,
                captureProfile: nil
            )
            if case .converged = outcome {
                XCTFail("Should not converge before minimum 0.75s span (frame \(i))")
            } else if case .collecting(let progress) = outcome {
                lastProgress = progress
            }
        }
        // ~0.325 s elapsed at 120 fps should be downsampled by minSampleInterval (50 ms).
        XCTAssertLessThan(lastProgress?.sampleCount ?? 0, 8)
        XCTAssertLessThan(lastProgress?.spanSeconds ?? 0, 0.75)
    }

    func testDoesNotConvergeWhenPoseJitterExceedsStabilityBounds() {
        var calibrator = TripodGPSCalibrator()
        let startUs: Int64 = 1_700_000_000_000_000

        for i in 0..<20 {
            let offset = i % 2 == 0 ? 0.04 : -0.04
            let exposure = startUs + Int64(i) * 100_000
            let outcome = calibrator.observe(
                pose: makePose(x: offset, y: -0.80),
                orientation: .up,
                exposureUnixUs: exposure,
                capturedAt: Date(timeIntervalSince1970: Double(exposure) / 1_000_000),
                expectedFieldMap: fieldMap,
                captureProfile: nil
            )
            if case .converged = outcome {
                XCTFail("Should not lock on ±4 cm oscillating poses")
            }
        }
    }

    func testRejectsInvalidSamplesAndNonIncreasingExposure() {
        var calibrator = TripodGPSCalibrator()
        let startUs: Int64 = 1_700_000_000_000_000

        let invalidPoses: [GpsPoseEstimate] = [
            makePose(source: .synthetic),
            makePose(fieldMap: FieldMapIdentity(id: "other", revision: 1)),
            makePose(z: 0.0),
            makePose(z: 6.0),
            makePose(x: .nan),
            makePose(pointCount: 3),
        ]
        for (idx, bad) in invalidPoses.enumerated() {
            let exposure = startUs + Int64(idx + 1) * 100_000
            let outcome = calibrator.observe(
                pose: bad,
                orientation: .up,
                exposureUnixUs: exposure,
                capturedAt: Date(timeIntervalSince1970: Double(exposure) / 1_000_000),
                expectedFieldMap: fieldMap,
                captureProfile: nil
            )
            guard case .collecting(let progress) = outcome else {
                return XCTFail("Invalid sample \(idx) must not converge")
            }
            XCTAssertEqual(progress.sampleCount, 0)
        }

        // One valid sample followed by non-increasing exposure should stay at 1.
        let validExposure = startUs + 1_000_000
        _ = calibrator.observe(
            pose: makePose(),
            orientation: .up,
            exposureUnixUs: validExposure,
            capturedAt: Date(timeIntervalSince1970: Double(validExposure) / 1_000_000),
            expectedFieldMap: fieldMap,
            captureProfile: nil
        )
        let dup = calibrator.observe(
            pose: makePose(),
            orientation: .up,
            exposureUnixUs: validExposure,
            capturedAt: Date(timeIntervalSince1970: Double(validExposure) / 1_000_000),
            expectedFieldMap: fieldMap,
            captureProfile: nil
        )
        guard case .collecting(let progress) = dup else {
            return XCTFail("Duplicate exposure must not converge")
        }
        XCTAssertEqual(progress.sampleCount, 1)
    }

    func testResetsWindowOnPoseJumpAndAttitudeShift() {
        var calibrator = TripodGPSCalibrator()
        let startUs: Int64 = 1_700_000_000_000_000

        for i in 0..<5 {
            let exposure = startUs + Int64(i) * 100_000
            _ = calibrator.observe(
                pose: makePose(x: 0.0, y: -0.8),
                orientation: .up,
                exposureUnixUs: exposure,
                capturedAt: Date(timeIntervalSince1970: Double(exposure) / 1_000_000),
                expectedFieldMap: fieldMap,
                captureProfile: nil,
                attitude: attitude(yawRad: 0.0)
            )
        }
        XCTAssertEqual(calibrator.currentProgress().sampleCount, 5)

        let jumped = calibrator.observe(
            pose: makePose(x: 0.25, y: -0.8),
            orientation: .up,
            exposureUnixUs: startUs + 500_000,
            capturedAt: Date(timeIntervalSince1970: Double(startUs + 500_000) / 1_000_000),
            expectedFieldMap: fieldMap,
            captureProfile: nil,
            attitude: attitude(yawRad: 0.0)
        )
        guard case .collecting(let afterJump) = jumped else {
            return XCTFail("Pose jump must reset window")
        }
        XCTAssertEqual(afterJump.sampleCount, 1)
        XCTAssertNotNil(afterJump.notice)

        let rotated = calibrator.observeAttitude(attitude(yawRad: 4.0 * .pi / 180.0))
        XCTAssertEqual(rotated?.sampleCount, 0)
        XCTAssertNotNil(rotated?.notice)
    }

    func testResetsWindowOnConfigurationChange() {
        var calibrator = TripodGPSCalibrator()
        let startUs: Int64 = 1_700_000_000_000_000

        for i in 0..<4 {
            let exposure = startUs + Int64(i) * 100_000
            _ = calibrator.observe(
                pose: makePose(intrinsics: makeIntrinsics(width: 1920, height: 1080)),
                orientation: .up,
                exposureUnixUs: exposure,
                capturedAt: Date(timeIntervalSince1970: Double(exposure) / 1_000_000),
                expectedFieldMap: fieldMap,
                captureProfile: nil
            )
        }
        XCTAssertEqual(calibrator.currentProgress().sampleCount, 4)

        let resized = calibrator.observe(
            pose: makePose(intrinsics: makeIntrinsics(width: 3840, height: 2160, fx: 2800, fy: 2800, cx: 1920, cy: 1080)),
            orientation: .up,
            exposureUnixUs: startUs + 400_000,
            capturedAt: Date(timeIntervalSince1970: Double(startUs + 400_000) / 1_000_000),
            expectedFieldMap: fieldMap,
            captureProfile: nil
        )
        guard case .collecting(let progress) = resized else {
            return XCTFail("Resolution change must reset window")
        }
        XCTAssertEqual(progress.sampleCount, 1)
        XCTAssertEqual(progress.notice, "Resolution changed — restarting calibration.")
    }

    func testLockedCalibrationValidateRules() {
        let baseK = makeIntrinsics(width: 1920, height: 1080, fx: 1400, fy: 1400, cx: 960, cy: 540)
        let lock = LockedCameraCalibration(
            id: UUID(),
            lockedAt: Date(),
            pose: makePose(intrinsics: baseK),
            intrinsics: baseK,
            orientation: .right,
            fieldMap: fieldMap,
            sampleCount: 9,
            spanSeconds: 0.8,
            positionStdM: 0.005,
            angularStdRad: 0.002,
            maxPositionDeviationM: 0.01,
            maxAngularDeviationRad: 0.004,
            captureProfile: nil
        )

        // Small autofocus breathing passes.
        let breathingK = makeIntrinsics(width: 1920, height: 1080, fx: 1414, fy: 1414, cx: 964, cy: 536)
        XCTAssertNil(lock.validate(frameWidth: 1920, frameHeight: 1080, orientation: .right, intrinsics: breathingK, fieldMap: fieldMap))

        // Changes invalidate with explicit reasons.
        XCTAssertEqual(
            lock.validate(frameWidth: 1280, frameHeight: 720, orientation: .right, intrinsics: baseK, fieldMap: fieldMap),
            .cameraFormatChanged
        )
        XCTAssertEqual(
            lock.validate(frameWidth: 1920, frameHeight: 1080, orientation: .up, intrinsics: baseK, fieldMap: fieldMap),
            .orientationChanged
        )
        XCTAssertEqual(
            lock.validate(frameWidth: 1920, frameHeight: 1080, orientation: .right, intrinsics: nil, fieldMap: fieldMap),
            .intrinsicsUnavailable
        )
        let shiftedFocalK = makeIntrinsics(width: 1920, height: 1080, fx: 1460, fy: 1400, cx: 960, cy: 540)
        XCTAssertEqual(
            lock.validate(frameWidth: 1920, frameHeight: 1080, orientation: .right, intrinsics: shiftedFocalK, fieldMap: fieldMap),
            .intrinsicsChanged
        )
        let shiftedPrincipalK = makeIntrinsics(width: 1920, height: 1080, fx: 1400, fy: 1400, cx: 1000, cy: 540)
        XCTAssertEqual(
            lock.validate(frameWidth: 1920, frameHeight: 1080, orientation: .right, intrinsics: shiftedPrincipalK, fieldMap: fieldMap),
            .intrinsicsChanged
        )
        XCTAssertEqual(
            lock.validate(frameWidth: 1920, frameHeight: 1080, orientation: .right, intrinsics: baseK, fieldMap: FieldMapIdentity(id: "other", revision: 2)),
            .fieldMapChanged
        )
    }

    func testCameraAttitudeShortestAngleAndInvalidQuaternion() {
        XCTAssertNil(CameraAttitude(quaternion: simd_quatd(ix: 0, iy: 0, iz: 0, r: 0)))
        let a = attitude(yawRad: 0.0)
        let negated = CameraAttitude(quaternion: simd_quatd(vector: -a.quaternion.vector))!
        XCTAssertEqual(a.angle(to: negated), 0.0, accuracy: 1e-9)
        let quarterTurn = attitude(yawRad: .pi / 2.0)
        XCTAssertEqual(a.angle(to: quarterTurn), .pi / 2.0, accuracy: 1e-9)
    }
}
