import CoreGraphics
import CoreImage
import CoreVideo
import ImageIO
import Metal
import XCTest
@testable import OztonFieldCompanion

final class MetalFieldVisionTests: XCTestCase {
    func testBundledMapIsStockGPSOnly() throws {
        let map = try FieldLandmarkMap.load()
        XCTAssertEqual(map.id, "ozton-vex-gps")
        XCTAssertEqual(map.revision, 1)
        XCTAssertEqual(map.gps.strips.map(\.id), [1, 2, 3, 4])
        XCTAssertTrue(map.apriltag.tags.isEmpty)
        XCTAssertEqual(map.apriltag.robotIdRange, [200, 255])
        XCTAssertEqual(map.gps.pattern.map { $0 == 1 }, GpsFieldGeometry.code)
        XCTAssertEqual(MemoryLayout<MetalObservation>.stride, 112)
        XCTAssertEqual(MemoryLayout<MetalPose>.stride, 64)
    }

    func testMovingGPSOnlySequenceCoversAllWallsLossAndReacquisition() throws {
        let root = try sequenceFixtureDirectory()
        let data = try Data(contentsOf: root.appending(path: "gps-sequence-v1.json"))
        let fixture = try JSONDecoder().decode(SequenceFixture.self, from: data)
        let vision = try makeVision()
        let k = fixture.intrinsics
        let intrinsics = CameraIntrinsics(fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy,
                                          width: k.width, height: k.height, source: .synthetic)
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]

        var coveredWalls = Set<UInt32>()
        var poseSeq: UInt64 = 0
        var sawLoss = false
        var sawReacquisition = false

        for spec in fixture.frames {
            let frame = try loadFrame(root.appending(path: spec.image), maxSize: 1280)
            let analysis = vision.analyze(frame, orientation: .up, intrinsics: intrinsics)
            let strips = analysis.outlines.filter { $0.kind == .gps }
            let robotTags = analysis.outlines.filter { $0.kind == .robotTag }
            let gpuTime = try XCTUnwrap(vision.lastGPUTime)
            print("Metal \(vision.deviceName) seq \(spec.frameSequence) (\(spec.label)): GPS \(strips.map(\.id)), robotTags \(robotTags.map(\.id)), \(analysis.status), GPU \(String(format: "%.3f", gpuTime * 1000)) ms")

            XCTAssertEqual(Set(strips.map(\.id)), Set(spec.gpsStrips.map(\.id)), spec.label)
            XCTAssertEqual(Set(robotTags.map(\.id)), Set(spec.robotTags.map(\.id)), spec.label)
            for tag in robotTags {
                let expected = try XCTUnwrap(spec.robotTags.first { $0.id == tag.id })
                for (actual, truth) in zip(tag.corners, expected.corners) {
                    XCTAssertEqual(actual.x * Double(k.width) - 0.5, truth[0], accuracy: 2.5, spec.label)
                    XCTAssertEqual(actual.y * Double(k.height) - 0.5, truth[1], accuracy: 2.5, spec.label)
                }
            }

            if spec.expectFix {
                if sawLoss { sawReacquisition = true }
                coveredWalls.formUnion(strips.map(\.id))
                let pose = try XCTUnwrap(analysis.pose, spec.label)
                XCTAssertEqual(analysis.status, .localized, spec.label)
                XCTAssertEqual(pose.pointCount, 8, spec.label)
                XCTAssertEqual(Set(pose.stripIDs), Set(spec.gpsStrips.map { Int($0.id) }), spec.label)
                print("  pose (\(String(format: "%.4f", pose.xM)), \(String(format: "%.4f", pose.yM)), \(String(format: "%.4f", pose.zM))), RMSE \(String(format: "%.3f", pose.reprojectionRMSEPx)) px")
                XCTAssertEqual(pose.xM, spec.camera.position[0], accuracy: 0.12, spec.label)
                XCTAssertEqual(pose.yM, spec.camera.position[1], accuracy: 0.12, spec.label)
                XCTAssertEqual(pose.zM, spec.camera.position[2], accuracy: 0.12, spec.label)
                for index in 0..<3 {
                    XCTAssertEqual(pose.forwardVector[index], spec.camera.forward[index], accuracy: 0.04, spec.label)
                    XCTAssertEqual(pose.upVector[index], spec.camera.up[index], accuracy: 0.04, spec.label)
                }
                let projection = try XCTUnwrap(pose.makeProjection(frameSequence: spec.frameSequence,
                                                                   jpegWidth: k.width, jpegHeight: k.height))
                XCTAssertTrue(projection.isValid, spec.label)
                XCTAssertEqual(projection.forward, [pose.forwardVector.x, pose.forwardVector.y, pose.forwardVector.z])
                XCTAssertEqual(projection.up, [pose.upVector.x, pose.upVector.y, pose.upVector.z])
                XCTAssertEqual(projection.fieldMap, FieldMapIdentity(id: "ozton-vex-gps", revision: 1))
                XCTAssertEqual(projection.frameSequence, spec.frameSequence)

                poseSeq += 1
                let observation = pose.asPoseObservation(sequence: poseSeq, projection: projection)
                let payload = try encoder.encode(observation)
                XCTAssertEqual(try JSONDecoder().decode(PoseObservation.self, from: payload), observation)
                print("GPS_SEQ_POSE_JSON[\(spec.frameSequence)]=\(String(decoding: payload, as: UTF8.self))")

                if spec.frameSequence == 1 {
                    let uncalibrated = vision.analyze(frame, orientation: .up, intrinsics: nil)
                    XCTAssertEqual(uncalibrated.status, .noCalibration)
                    XCTAssertEqual(uncalibrated.outlines, analysis.outlines)
                    XCTAssertNil(uncalibrated.pose)
                }
            } else {
                sawLoss = true
                XCTAssertNil(analysis.pose, spec.label)
                XCTAssertEqual(analysis.status, .noSupport, spec.label)
            }
        }

        XCTAssertEqual(coveredWalls, [1, 2, 3, 4])
        XCTAssertTrue(sawLoss)
        XCTAssertTrue(sawReacquisition)
    }

    func testRotatedCaptureUsesTheSameUprightCoordinates() throws {
        let root = try sequenceFixtureDirectory()
        let vision = try makeVision()
        let frame = try loadFrame(root.appending(path: "gps-seq-01.jpg"), maxSize: 1280)
        let upright = vision.analyze(frame, orientation: .up, intrinsics: nil)
        let raw = try allocateFrame(width: CVPixelBufferGetHeight(frame), height: CVPixelBufferGetWidth(frame))
        CIContext().render(CIImage(cvPixelBuffer: frame).oriented(.left), to: raw)
        let rotated = vision.analyze(raw, orientation: .right, intrinsics: nil)
        XCTAssertEqual(rotated.status, .noCalibration)
        XCTAssertEqual(rotated.outlines.map(\.id), upright.outlines.map(\.id))
        XCTAssertEqual(upright.outlines.count, 2)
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
        let expectedByFile: [(String, Set<UInt32>)] = [
            ("IMG_3898.jpg", [1, 2]),
            ("IMG_3899.jpg", [1, 2]),
            ("IMG_3895.jpg", [1, 2]),
        ]
        for (name, minimumStrips) in expectedByFile {
            let url = URL(fileURLWithPath: path, isDirectory: true).appending(path: name)
            guard FileManager.default.fileExists(atPath: url.path()) else {
                if name == "IMG_3895.jpg" { continue }
                XCTFail("Missing sample photo \(name)")
                continue
            }
            let frame = try XCTUnwrap(FieldPhotoAnalysis.inspect(Data(contentsOf: url)))
            let analysis = frame.analysis
            let ids = analysis.outlines.filter { $0.kind == .gps }.map(\.id)
            print("Metal \(vision.deviceName), \(name) (full-res): GPS \(ids), \(analysis.status)")
            XCTAssertTrue(minimumStrips.isSubset(of: Set(ids)), "\(name): got \(ids)")
            XCTAssertEqual(analysis.status, .noCalibration, name)
            XCTAssertNil(analysis.pose, name)
        }
    }
}
