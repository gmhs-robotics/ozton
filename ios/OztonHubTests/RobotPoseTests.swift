import CoreGraphics
import CoreVideo
import simd
import XCTest
@testable import OztonHub

final class RobotPoseTests: MetalFieldVisionTestCase {
    func testHorizontalTagComposesRobotPoseWithoutTripodLockOrChangingGPS() throws {
        let vision = try makeVision()
        let field = GPSField.portable
        let k = CameraIntrinsics(fx: 860, fy: 860, cx: 640, cy: 360,
                                 width: 1280, height: 720, source: .synthetic)
        let eye = SIMD3(-1.05, 0.95, 0.92), target = SIMD3(0.80, -0.80, 0.25)
        let forward = simd_normalize(target - eye)
        let right = simd_normalize(simd_cross(forward, SIMD3(0, 0, 1)))
        let up = simd_cross(right, forward)
        let camera = GpsPoseEstimate(
            xM: eye.x, yM: eye.y, zM: eye.z, headingRad: 0,
            reprojectionRMSEPx: 0, inlierRatio: 1, pointCount: 8,
            stripIDs: [1, 2], intrinsicsSource: .synthetic, forwardVector: forward,
            upVector: up, intrinsics: k, fieldMap: field.identity
        )
        let mount = ChassisTagMount(id: 200, sizeM: 0.28, heightM: 0.22,
                                    rightM: 0.11, forwardM: -0.08, topYawRad: 0.48)
        let origin = SIMD2(-0.05, -0.10)

        for (index, heading) in [0.61, -2.78, .pi].enumerated() {
            let frame = try renderSyntheticGPSField(
                field: field, width: k.width, height: k.height,
                intrinsics: k, eye: eye, lookAt: target, visibleStripIDs: [1, 2]
            )
            try paintTag(in: frame, camera: camera, origin: origin, heading: heading, mount: mount)

            let gpsOnly = vision.analyze(frame, orientation: .up, intrinsics: k, detectRobotTags: false)
            XCTAssertFalse(vision.isAprilTagPipelineLoaded, "Standby GPS-only path must not load AprilTag.")
            XCTAssertNil(gpsOnly.robotFit)

            let result = vision.analyze(
                frame, orientation: .up, intrinsics: k, detectRobotTags: true, robotTagMount: mount
            )
            XCTAssertTrue(vision.isAprilTagPipelineLoaded)
            XCTAssertEqual(result.pose, gpsOnly.pose)
            XCTAssertEqual(result.outlines.filter { $0.kind == .robotTag }.map(\.id), [200])
            let fit = try XCTUnwrap(result.robotFit)
            XCTAssertEqual(fit.xM, origin.x, accuracy: 0.015)
            XCTAssertEqual(fit.yM, origin.y, accuracy: 0.015)
            let angleError = atan2(sin(fit.headingRad - heading), cos(fit.headingRad - heading))
            XCTAssertEqual(angleError, 0, accuracy: 0.045)
            XCTAssertTrue((-Double.pi...Double.pi).contains(fit.headingRad))
            XCTAssertLessThan(fit.reprojectionRMSEPx, 1.2)
            XCTAssertGreaterThan(fit.confidence, 0)
            XCTAssertLessThanOrEqual(fit.confidence, 1)

            // Wrong mount size and missing calibration must withhold robot pose.
            let wrongMount = ChassisTagMount(
                id: 200, sizeM: 0.4, heightM: mount.heightM,
                rightM: mount.rightM, forwardM: mount.forwardM, topYawRad: mount.topYawRad
            )
            XCTAssertNil(vision.analyze(
                frame, orientation: .up, intrinsics: k, detectRobotTags: true, robotTagMount: wrongMount
            ).robotFit)
            XCTAssertNil(vision.analyze(
                frame, orientation: .up, intrinsics: nil, detectRobotTags: true, robotTagMount: mount
            ).robotFit)

            if index == 0 {
                let processor = CameraFrameProcessor()
                let liveK = CameraIntrinsics(fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy,
                                             width: k.width, height: k.height, source: .captureDevice)
                let sessionID = UUID()
                let capture: Int64 = 1_797_789_600_000_000
                // Robot pose is composed on the same valid exposure with no 500 ms tripod lock wait.
                let live = try XCTUnwrap(processor.process(
                    frame, orientation: .up, intrinsics: liveK, detectRobotTags: true,
                    encodeJPEGForStreaming: false, robotTagMount: mount, robotTagSessionID: sessionID,
                    exposureUnixUs: capture, trackingTimeUs: 0
                ))
                XCTAssertNil(live.jpeg)
                XCTAssertNotNil(live.rawAnalysis.pose)
                let reference = try XCTUnwrap(live.robotReference)
                XCTAssertEqual(reference.lockID, sessionID.uuidString.lowercased())
                XCTAssertEqual(reference.captureUnixUs, capture)
                XCTAssertEqual(reference.xM, origin.x, accuracy: 0.025)
                XCTAssertEqual(reference.yM, origin.y, accuracy: 0.025)
                XCTAssertEqual(reference.headingRad, heading, accuracy: 0.055)

                let missingTimestamp = try XCTUnwrap(processor.process(
                    frame, orientation: .up, intrinsics: liveK, detectRobotTags: true,
                    encodeJPEGForStreaming: false, robotTagMount: mount, robotTagSessionID: sessionID,
                    trackingTimeUs: 100_000
                ))
                XCTAssertNil(missingTimestamp.robotReference)
                XCTAssertNotNil(missingTimestamp.rawAnalysis.pose)
            }

            // Duplicate tag #200 must withhold robot pose while keeping GPS pose intact.
            try paintTag(in: frame, camera: camera, origin: origin + SIMD2(0.48, 0.33), heading: heading, mount: mount)
            let duplicate = vision.analyze(
                frame, orientation: .up, intrinsics: k, detectRobotTags: true, robotTagMount: mount
            )
            XCTAssertNotNil(duplicate.pose)
            XCTAssertNil(duplicate.robotFit)
            XCTAssertFalse(duplicate.outlines.contains { $0.kind == .robotTag && $0.id == 200 })
        }
    }

    func testUprightFullRange420fSkipsLumaCopyAnd4KPortraitSolvesBoth() throws {
        let vision = try makeVision()
        let field = GPSField.portable
        let k = CameraIntrinsics(fx: 2580, fy: 2580, cx: 1920, cy: 1080,
                                 width: 3840, height: 2160, source: .captureDevice)
        let eye = SIMD3(-1.05, 0.95, 0.92), target = SIMD3(0.80, -0.80, 0.25)
        let forward = simd_normalize(target - eye)
        let right = simd_normalize(simd_cross(forward, SIMD3(0, 0, 1)))
        let up = simd_cross(right, forward)
        let camera = GpsPoseEstimate(
            xM: eye.x, yM: eye.y, zM: eye.z, headingRad: 0, reprojectionRMSEPx: 0,
            inlierRatio: 1, pointCount: 8, stripIDs: [1, 2], intrinsicsSource: .captureDevice,
            forwardVector: forward, upVector: up, intrinsics: k, fieldMap: field.identity
        )
        let mount = ChassisTagMount(id: 200, sizeM: 0.28, heightM: 0.22,
                                    rightM: 0.11, forwardM: -0.08, topYawRad: 0.48)
        let frame = try renderSyntheticGPSField(
            field: field, width: k.width, height: k.height, intrinsics: k,
            eye: eye, lookAt: target, visibleStripIDs: [1, 2]
        )
        let origin = SIMD2(-0.05, -0.10)
        try paintTag(in: frame, camera: camera, origin: origin, heading: 0.61, mount: mount)

        // 1. Upright full-range 420f bypasses fieldLuma copy entirely.
        let fullRange = try biPlanarBuffer(from: frame, fullRange: true)
        let directResult = vision.analyze(
            fullRange, orientation: .up, intrinsics: k, detectRobotTags: true, robotTagMount: mount
        )
        XCTAssertFalse(vision.lastLumaConverted, "Upright 420f should read plane 0 directly with zero copy.")
        let directPose = try XCTUnwrap(directResult.pose)
        XCTAssertEqual(Set(directPose.stripIDs), [1, 2])
        XCTAssertEqual(directPose.xM, eye.x, accuracy: 0.025)
        XCTAssertEqual(directPose.yM, eye.y, accuracy: 0.025)
        let directRobot = try XCTUnwrap(directResult.robotFit)
        XCTAssertEqual(directRobot.xM, origin.x, accuracy: 0.015)
        XCTAssertEqual(directRobot.yM, origin.y, accuracy: 0.015)
        XCTAssertEqual(directRobot.headingRad, 0.61, accuracy: 0.045)

        // 2. Rotated video-range 420v runs fieldLuma into .r8Unorm and solves both cleanly.
        let videoRange = try biPlanarBuffer(from: frame, fullRange: false)
        let portrait = k.oriented(.right)
        let result = vision.analyze(
            videoRange, orientation: .right, intrinsics: portrait, detectRobotTags: true, robotTagMount: mount
        )
        XCTAssertTrue(vision.lastLumaConverted)
        let pose = try XCTUnwrap(result.pose)
        XCTAssertEqual(Set(pose.stripIDs), [1, 2])
        XCTAssertEqual(pose.xM, eye.x, accuracy: 0.025)
        XCTAssertEqual(pose.yM, eye.y, accuracy: 0.025)
        let robot = try XCTUnwrap(result.robotFit)
        XCTAssertEqual(robot.xM, origin.x, accuracy: 0.015)
        XCTAssertEqual(robot.yM, origin.y, accuracy: 0.015)
        XCTAssertEqual(robot.headingRad, 0.61, accuracy: 0.045)
    }

    func testRobotReferenceWireFixtureRoundTripAndPoseObservation() throws {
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
                fieldMap: GPSField.portable.identity
            ),
            robotReference: ref
        )
        let encoded = try JSONEncoder().encode(obs)
        let decoded = try JSONDecoder().decode(PoseObservation.self, from: encoded)
        XCTAssertEqual(decoded, obs)
    }

    private func biPlanarBuffer(from source: CVPixelBuffer, fullRange: Bool) throws -> CVPixelBuffer {
        let width = CVPixelBufferGetWidth(source)
        let height = CVPixelBufferGetHeight(source)
        let format = fullRange
            ? kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
            : kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange
        let attrs: [CFString: Any] = [
            kCVPixelBufferIOSurfacePropertiesKey: [:] as [String: Any],
            kCVPixelBufferMetalCompatibilityKey: true,
        ]
        var output: CVPixelBuffer?
        XCTAssertEqual(CVPixelBufferCreate(nil, width, height, format, attrs as CFDictionary, &output), kCVReturnSuccess)
        let native = try XCTUnwrap(output)
        CVPixelBufferLockBaseAddress(source, .readOnly)
        CVPixelBufferLockBaseAddress(native, [])
        defer {
            CVPixelBufferUnlockBaseAddress(native, [])
            CVPixelBufferUnlockBaseAddress(source, .readOnly)
        }
        let src = try XCTUnwrap(CVPixelBufferGetBaseAddress(source)).assumingMemoryBound(to: UInt8.self)
        let dst = try XCTUnwrap(CVPixelBufferGetBaseAddressOfPlane(native, 0)).assumingMemoryBound(to: UInt8.self)
        let srcStride = CVPixelBufferGetBytesPerRow(source)
        let dstStride = CVPixelBufferGetBytesPerRowOfPlane(native, 0)
        for y in 0..<height {
            for x in 0..<width {
                let p = src.advanced(by: y * srcStride + x * 4)
                let luma = (Int(p[0]) * 18 + Int(p[1]) * 183 + Int(p[2]) * 55) / 256
                dst[y * dstStride + x] = fullRange ? UInt8(luma) : UInt8(16 + luma * 219 / 255)
            }
        }
        let chroma = try XCTUnwrap(CVPixelBufferGetBaseAddressOfPlane(native, 1))
        memset(chroma, 128, CVPixelBufferGetBytesPerRowOfPlane(native, 1) * height / 2)
        return native
    }

    private func paintTag(in frame: CVPixelBuffer, camera: GpsPoseEstimate,
                          origin: SIMD2<Double>, heading: Double, mount: ChassisTagMount) throws {
        let k = try XCTUnwrap(camera.intrinsics)
        let tagAngle = heading + mount.topYawRad
        let center = origin + SIMD2(
            cos(heading) * mount.rightM - sin(heading) * mount.forwardM,
            sin(heading) * mount.rightM + cos(heading) * mount.forwardM
        )
        let eye = SIMD3(camera.xM, camera.yM, camera.zM)
        let screenRight = simd_cross(camera.forwardVector, camera.upVector)
        let cellSize = mount.sizeM / 8

        func project(_ x: Int, _ y: Int) -> CGPoint {
            let u = (Double(x) - 4) * cellSize
            let v = (4 - Double(y)) * cellSize
            let xy = center + SIMD2(cos(tagAngle) * u - sin(tagAngle) * v,
                                    sin(tagAngle) * u + cos(tagAngle) * v)
            let d = SIMD3(xy.x, xy.y, mount.heightM) - eye
            let z = simd_dot(d, camera.forwardVector)
            return CGPoint(x: k.fx * simd_dot(d, screenRight) / z + k.cx + 0.5,
                           y: Double(k.height) - (k.cy - k.fy * simd_dot(d, camera.upVector) / z + 0.5))
        }

        try draw(frame) { ctx in
            func fill(_ x: Int, _ y: Int, size: Int, gray: CGFloat) {
                ctx.setFillColor(gray: gray, alpha: 1)
                ctx.beginPath()
                ctx.addLines(between: [project(x, y), project(x + size, y),
                              project(x + size, y + size), project(x, y + size)])
                ctx.closePath()
                ctx.fillPath()
            }
            fill(-1, -1, size: 10, gray: 1)
            fill(0, 0, size: 8, gray: 0)
            let code: UInt64 = 0x99f2532ad
            for (index, cell) in RobotTagFamily.bitCells.enumerated() where code & (1 << (35 - index)) != 0 {
                fill(Int(cell.x), Int(cell.y), size: 1, gray: 1)
            }
        }
    }
}
