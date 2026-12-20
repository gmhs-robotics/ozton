import CoreGraphics
import CoreImage
import CoreVideo
import ImageIO
import Metal
import XCTest
@testable import OztonFieldCompanion

final class MetalFieldVisionTests: XCTestCase {
    func testBundledMapMatchesRevisionTwo() throws {
        let map = try FieldLandmarkMap.load()
        XCTAssertEqual(map.id, "ozton-vex-practice")
        XCTAssertEqual(map.revision, 2)
        XCTAssertEqual(map.apriltag.tags.map(\.id), Array(100...107))
        XCTAssertEqual(map.apriltag.robotIdRange, [200, 255])
        XCTAssertEqual(map.gps.pattern.map { $0 == 1 }, GpsFieldGeometry.code)
        XCTAssertEqual(MemoryLayout<MetalObservation>.stride, 112)
        XCTAssertEqual(MemoryLayout<MetalPose>.stride, 64)
    }

    func testDualWallFixtureRunsTheMetalPipeline() throws {
        let root = try mixedFixtureDirectory()
        let data = try Data(contentsOf: root.appending(path: "optical-mixed-v1.json"))
        let fixture = try JSONDecoder().decode(MixedFixture.self, from: data)
        let vision = try makeVision()
        let frame = try loadFrame(root.appending(path: "optical-mixed-v1.jpg"), maxSize: 1280)
        let k = fixture.intrinsics
        let intrinsics = CameraIntrinsics(fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy,
                                          width: k.width, height: k.height, source: .synthetic)
        let analysis = vision.analyze(frame, orientation: .up, intrinsics: intrinsics)
        let tags = analysis.outlines.filter { $0.kind == .aprilTag }
        let strips = analysis.outlines.filter { $0.kind == .gps }
        print("Metal \(vision.deviceName): tags \(tags.map(\.id)), GPS \(strips.map(\.id)), \(analysis.status)")
        print("Metal command GPU duration: \(vision.lastGPUTime ?? -1) s")
        XCTAssertNotNil(vision.lastGPUTime)
        XCTAssertEqual(Set(tags.map(\.id)), Set(fixture.apriltags.map(\.id)))
        XCTAssertEqual(Set(strips.map(\.id)), Set(fixture.gpsStrips.map(\.id)))
        for tag in tags {
            let expected = try XCTUnwrap(fixture.apriltags.first { $0.id == tag.id })
            for (actual, truth) in zip(tag.corners, expected.corners) {
                XCTAssertEqual(actual.x * Double(k.width) - 0.5, truth[0], accuracy: 2)
                XCTAssertEqual(actual.y * Double(k.height) - 0.5, truth[1], accuracy: 2)
            }
        }

        let uncalibrated = vision.analyze(frame, orientation: .up, intrinsics: nil)
        XCTAssertEqual(uncalibrated.status, .noCalibration)
        XCTAssertEqual(uncalibrated.outlines, analysis.outlines)
        XCTAssertNil(uncalibrated.pose)

        let pose = try XCTUnwrap(analysis.pose)
        print("Metal pose (\(pose.xM), \(pose.yM), \(pose.zM)), RMSE \(pose.reprojectionRMSEPx) px, \(pose.pointCount) inlier corners")
        XCTAssertEqual(pose.xM, fixture.camera.position[0], accuracy: 0.10)
        XCTAssertEqual(pose.yM, fixture.camera.position[1], accuracy: 0.10)
        XCTAssertEqual(pose.zM, fixture.camera.position[2], accuracy: 0.10)
        for index in 0..<3 {
            XCTAssertEqual(pose.forwardVector[index], fixture.camera.forward[index], accuracy: 0.035)
            XCTAssertEqual(pose.upVector[index], fixture.camera.up[index], accuracy: 0.035)
        }
        let projection = try XCTUnwrap(pose.makeProjection(frameSequence: fixture.frameSequence,
                                                          jpegWidth: k.width, jpegHeight: k.height))
        XCTAssertTrue(projection.isValid)
        XCTAssertEqual(projection.forward, [pose.forwardVector.x, pose.forwardVector.y, pose.forwardVector.z])
        XCTAssertEqual(projection.up, [pose.upVector.x, pose.upVector.y, pose.upVector.z])
        XCTAssertEqual(projection.fieldMap, FieldMapIdentity(id: "ozton-vex-practice", revision: 2))
        XCTAssertEqual(projection.frameSequence, 42)

        let observation = pose.asPoseObservation(sequence: 1, projection: projection)
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]
        let payload = try encoder.encode(observation)
        XCTAssertEqual(try JSONDecoder().decode(PoseObservation.self, from: payload), observation)
        print("Synthetic Metal pose POST body: \(String(decoding: payload, as: UTF8.self))")
    }

    func testRotatedCaptureUsesTheSameUprightCoordinates() throws {
        let root = try mixedFixtureDirectory()
        let vision = try makeVision()
        let frame = try loadFrame(root.appending(path: "optical-mixed-v1.jpg"), maxSize: 1280)
        let upright = vision.analyze(frame, orientation: .up, intrinsics: nil)
        let raw = try allocateFrame(width: CVPixelBufferGetHeight(frame), height: CVPixelBufferGetWidth(frame))
        CIContext().render(CIImage(cvPixelBuffer: frame).oriented(.left), to: raw)
        let rotated = vision.analyze(raw, orientation: .right, intrinsics: nil)
        XCTAssertEqual(rotated.status, .noCalibration)
        XCTAssertEqual(rotated.outlines.map(\.id), upright.outlines.map(\.id))
        XCTAssertEqual(upright.outlines.count, 4)
        for (transformed, original) in zip(rotated.outlines, upright.outlines) {
            for (a, b) in zip(transformed.corners, original.corners) {
                XCTAssertEqual(a.x, b.x, accuracy: 0.003)
                XCTAssertEqual(a.y, b.y, accuracy: 0.003)
            }
        }
    }

    func testRobotTagAndBlankFrameCannotConstrainCameraPose() throws {
        let vision = try makeVision()
        let map = try FieldLandmarkMap.load()
        let frame = try allocateFrame(width: 320, height: 240)
        let intrinsics = CameraIntrinsics(fx: 230, fy: 230, cx: 160, cy: 120,
                                          width: 320, height: 240, source: .synthetic)
        try draw(frame) { ctx in
            ctx.setFillColor(gray: 1, alpha: 1)
            ctx.fill(CGRect(x: 0, y: 0, width: 320, height: 240))
            ctx.setFillColor(gray: 0, alpha: 1)
            ctx.fill(CGRect(x: 112, y: 72, width: 96, height: 96))
            ctx.setFillColor(gray: 1, alpha: 1)
            // Independent codeword for AprilRobotics tag36h11 #200.
            let code: UInt64 = 0x99f2532ad
            for (index, cell) in map.apriltag.bitCells.enumerated() where code & (1 << (35 - index)) != 0 {
                ctx.fill(CGRect(x: 112 + Int(cell[0]) * 12, y: 72 + (7 - Int(cell[1])) * 12, width: 12, height: 12))
            }
        }
        let robot = vision.analyze(frame, orientation: .up, intrinsics: intrinsics)
        XCTAssertEqual(robot.outlines.count, 1)
        XCTAssertEqual(robot.outlines.first?.id, 200)
        XCTAssertEqual(robot.outlines.first?.kind, .robotTag)
        XCTAssertNil(robot.pose)
        XCTAssertEqual(robot.status, .noSupport)

        let blank = try allocateFrame(width: 320, height: 240)
        try draw(blank) { ctx in
            ctx.setFillColor(gray: 1, alpha: 1)
            ctx.fill(CGRect(x: 0, y: 0, width: 320, height: 240))
        }
        let empty = vision.analyze(blank, orientation: .up, intrinsics: intrinsics)
        XCTAssertTrue(empty.outlines.isEmpty)
        XCTAssertNil(empty.pose)
        XCTAssertEqual(empty.status, .noSupport)
    }

    func testPrivatePhotosProduceGPSOutlinesWithoutPose() throws {
        guard let path = ProcessInfo.processInfo.environment["OZTON_GPS_SAMPLE_DIR"], !path.isEmpty else {
            throw XCTSkip("Set TEST_RUNNER_OZTON_GPS_SAMPLE_DIR to run private photo checks.")
        }
        // Failures in the app-facing photo entry point are distinct from fixture decoding failures.
        let vision = try makeVision()
        for name in ["IMG_3898.jpg", "IMG_3899.jpg"] {
            let url = URL(fileURLWithPath: path, isDirectory: true).appending(path: name)
            let frame = try XCTUnwrap(FieldPhotoAnalysis.inspect(Data(contentsOf: url)))
            let analysis = frame.analysis
            let ids = analysis.outlines.filter { $0.kind == .gps }.map(\.id)
            print("Metal \(vision.deviceName), \(name): GPS \(ids), \(analysis.status)")
            XCTAssertEqual(Set(ids), [1, 2], name)
            XCTAssertEqual(analysis.status, .noCalibration)
            XCTAssertNil(analysis.pose)
        }
    }
}
