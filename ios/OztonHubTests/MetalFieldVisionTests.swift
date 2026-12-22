import CoreGraphics
import CoreImage
import CoreVideo
import ImageIO
import Metal
import simd
import XCTest
@testable import OztonHub

final class MetalFieldVisionTests: MetalFieldVisionTestCase {
    func testPortableFieldConstantsAndMetalABIStrides() throws {
        let field = GPSField.portable
        XCTAssertEqual(field.id, "ozton-vex-gps")
        XCTAssertEqual(field.revision, 1)
        XCTAssertEqual(field.strips.map(\.id), [1, 2, 3, 4])
        XCTAssertEqual(field.pattern.map { $0 == 1 }, GpsFieldGeometry.code)
        XCTAssertEqual(RobotTagFamily.name, "tag36h11")
        XCTAssertEqual(RobotTagFamily.robotIDRange, 200...255)
        XCTAssertEqual(RobotTagFamily.bitCells.count, 36)
        XCTAssertEqual(RobotTagFamily.codes.count, 56)
        XCTAssertEqual(MemoryLayout<MetalObservation>.stride, 112)
        XCTAssertEqual(MemoryLayout<MetalPose>.stride, 80)
        XCTAssertEqual(MemoryLayout<MetalVerifiedStrip>.stride, 48)
        XCTAssertEqual(MemoryLayout<MetalGPSJunction>.stride, 32)
        XCTAssertEqual(MemoryLayout<MetalActiveGPSTile>.stride, 16)
        XCTAssertEqual(MemoryLayout<MetalTagLandmark>.stride, 16)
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
            let wantRobotTags = !spec.robotTags.isEmpty
            let analysis = vision.analyze(frame, orientation: .up, intrinsics: intrinsics, detectRobotTags: wantRobotTags)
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

            // Frame 3 is a well-resolved single wall (Wall 3); partial/single-wall localization
            // now anchors full-field pose on it, while Frame 4 (floor only) tests true loss of fix.
            let expectLocalized = spec.expectFix || spec.frameSequence == 3
            if expectLocalized {
                if sawLoss { sawReacquisition = true }
                coveredWalls.formUnion(strips.map(\.id))
                let pose = try XCTUnwrap(analysis.pose, spec.label)
                XCTAssertEqual(analysis.status, .localized, spec.label)
                XCTAssertGreaterThanOrEqual(pose.pointCount, spec.gpsStrips.count * 4, spec.label)
                XCTAssertEqual(Set(pose.stripIDs), Set(spec.gpsStrips.map { Int($0.id) }), spec.label)
                print("  pose (\(String(format: "%.4f", pose.xM)), \(String(format: "%.4f", pose.yM)), \(String(format: "%.4f", pose.zM))), RMSE \(String(format: "%.3f", pose.reprojectionRMSEPx)) px")
                let posTol = spec.gpsStrips.count == 1 ? 0.35 : 0.12
                XCTAssertEqual(pose.xM, spec.camera.position[0], accuracy: posTol, spec.label)
                XCTAssertEqual(pose.yM, spec.camera.position[1], accuracy: posTol, spec.label)
                if spec.gpsStrips.count >= 2 {
                    XCTAssertEqual(pose.zM, spec.camera.position[2], accuracy: 0.12, spec.label)
                    for index in 0..<3 {
                        XCTAssertEqual(pose.forwardVector[index], spec.camera.forward[index], accuracy: 0.04, spec.label)
                        XCTAssertEqual(pose.upVector[index], spec.camera.up[index], accuracy: 0.04, spec.label)
                    }
                } else {
                    XCTAssertGreaterThan(pose.zM, 0.04, spec.label)
                    XCTAssertLessThan(pose.zM, 2.5, spec.label)
                    XCTAssertEqual(pose.forwardVector.x, spec.camera.forward[0], accuracy: 0.15, spec.label)
                    XCTAssertEqual(pose.forwardVector.y, spec.camera.forward[1], accuracy: 0.15, spec.label)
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

                if spec.frameSequence == 1 {
                    let uncalibrated = vision.analyze(frame, orientation: .up, intrinsics: nil)
                    XCTAssertEqual(uncalibrated.status, .noCalibration)
                    XCTAssertEqual(Set(uncalibrated.outlines.filter { $0.kind == .gps }.map(\.id)),
                                   Set(spec.gpsStrips.map(\.id)))
                    XCTAssertNil(uncalibrated.pose)
                }
                if wantRobotTags {
                    // Verify default live GPS hot path skips robot tag detection while keeping GPS pose intact.
                    let gpsOnly = vision.analyze(frame, orientation: .up, intrinsics: intrinsics, detectRobotTags: false)
                    XCTAssertTrue(gpsOnly.outlines.allSatisfy { $0.kind == .gps })
                    XCTAssertNotNil(gpsOnly.pose)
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

    func test1080pWarmThroughputAndColdStart() throws {
        let root = try sequenceFixtureDirectory()
        let data = try Data(contentsOf: root.appending(path: "gps-sequence-v1.json"))
        let fixture = try JSONDecoder().decode(SequenceFixture.self, from: data)
        let firstSpec = try XCTUnwrap(fixture.frames.first)
        let url = root.appending(path: firstSpec.image)
        let source = try XCTUnwrap(CGImageSourceCreateWithURL(url as CFURL, nil))
        let cgImage = try XCTUnwrap(CGImageSourceCreateImageAtIndex(source, 0, nil))
        let hdFrame = try allocateFrame(width: 1920, height: 1080)
        try draw(hdFrame) { ctx in
            ctx.interpolationQuality = .high
            ctx.draw(cgImage, in: CGRect(x: 0, y: 0, width: 1920, height: 1080))
        }
        let k = fixture.intrinsics
        let hdIntrinsics = CameraIntrinsics(fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy,
                                            width: k.width, height: k.height, source: .synthetic)
            .scaled(toWidth: 1920, height: 1080)

        let vision = try makeVision()
        let cold = vision.analyze(hdFrame, orientation: .up, intrinsics: hdIntrinsics)
        let coldMs = try XCTUnwrap(vision.lastGPUTime) * 1000.0
        print("Metal 1080p cold: GPS \(cold.outlines.map(\.id)), status \(cold.status), GPU \(String(format: "%.3f", coldMs)) ms")
        XCTAssertEqual(cold.status, .localized)
        let pose = try XCTUnwrap(cold.pose)
        XCTAssertEqual(pose.xM, firstSpec.camera.position[0], accuracy: 0.12)
        XCTAssertEqual(pose.yM, firstSpec.camera.position[1], accuracy: 0.12)

        var warmTimes: [Double] = []
        for _ in 0..<10 {
            let warm = vision.analyze(hdFrame, orientation: .up, intrinsics: hdIntrinsics)
            XCTAssertEqual(warm.status, .localized)
            warmTimes.append(try XCTUnwrap(vision.lastGPUTime) * 1000.0)
        }
        let avgWarmMs = warmTimes.reduce(0, +) / Double(warmTimes.count)
        print("Metal 1080p GPS-only: cold \(String(format: "%.3f", coldMs)) ms, warm avg \(String(format: "%.3f", avgWarmMs)) ms (\(vision.deviceName))")
    }

    func testPortraitAndLandscapeOrientationsUseMatchingUprightCoordinates() throws {
        let root = try sequenceFixtureDirectory()
        let vision = try makeVision()
        let frame = try loadFrame(root.appending(path: "gps-seq-01.jpg"), maxSize: 1280)
        let upright = vision.analyze(frame, orientation: .up, intrinsics: nil)
        XCTAssertEqual(Set(upright.outlines.map(\.id)), [1, 2])

        // Portrait (.right = 90° CW)
        let portraitRaw = try allocateFrame(width: CVPixelBufferGetHeight(frame), height: CVPixelBufferGetWidth(frame))
        CIContext().render(CIImage(cvPixelBuffer: frame).oriented(.left), to: portraitRaw)
        let portrait = vision.analyze(portraitRaw, orientation: .right, intrinsics: nil)
        XCTAssertEqual(portrait.status, .noCalibration)
        XCTAssertEqual(Set(portrait.outlines.map(\.id)), Set(upright.outlines.map(\.id)))
        for id in Set(upright.outlines.map(\.id)) {
            let orig = try XCTUnwrap(upright.outlines.first { $0.id == id })
            let rot = try XCTUnwrap(portrait.outlines.first { $0.id == id })
            for (a, b) in zip(rot.corners, orig.corners) {
                XCTAssertEqual(a.x, b.x, accuracy: 0.004)
                XCTAssertEqual(a.y, b.y, accuracy: 0.004)
            }
        }

        // Landscape Left (.down = 180°)
        let downRaw = try allocateFrame(width: CVPixelBufferGetWidth(frame), height: CVPixelBufferGetHeight(frame))
        CIContext().render(CIImage(cvPixelBuffer: frame).oriented(.down), to: downRaw)
        let down = vision.analyze(downRaw, orientation: .down, intrinsics: nil)
        XCTAssertEqual(down.status, .noCalibration)
        XCTAssertEqual(Set(down.outlines.map(\.id)), Set(upright.outlines.map(\.id)))
        for id in Set(upright.outlines.map(\.id)) {
            let orig = try XCTUnwrap(upright.outlines.first { $0.id == id })
            let rot = try XCTUnwrap(down.outlines.first { $0.id == id })
            for (a, b) in zip(rot.corners, orig.corners) {
                XCTAssertEqual(a.x, b.x, accuracy: 0.004)
                XCTAssertEqual(a.y, b.y, accuracy: 0.004)
            }
        }
    }

    func testRobotTagAndBlankFrameCannotConstrainCameraPose() throws {
        let vision = try makeVision()
        XCTAssertFalse(vision.isAprilTagPipelineLoaded, "AprilTag pipeline must stay unloaded in standby.")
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
            for (index, cell) in RobotTagFamily.bitCells.enumerated() where code & (1 << (35 - index)) != 0 {
                ctx.fill(CGRect(x: 112 + Int(cell.x) * 12, y: 72 + (7 - Int(cell.y)) * 12, width: 12, height: 12))
            }
        }
        // Standby GPS-only pass must never load or invoke the AprilTag pipeline.
        let gpsStandby = vision.analyze(frame, orientation: .up, intrinsics: intrinsics, detectRobotTags: false)
        XCTAssertFalse(vision.isAprilTagPipelineLoaded)
        XCTAssertTrue(gpsStandby.outlines.isEmpty)
        XCTAssertNil(gpsStandby.pose)

        let robot = vision.analyze(frame, orientation: .up, intrinsics: intrinsics, detectRobotTags: true)
        XCTAssertTrue(vision.isAprilTagPipelineLoaded)
        XCTAssertEqual(robot.outlines.count, 1)
        XCTAssertEqual(robot.outlines.first?.id, 200)
        XCTAssertEqual(robot.outlines.first?.kind, .robotTag)
        XCTAssertNil(robot.pose)
        XCTAssertEqual(robot.status, .noSupport)

        let tagOnly = try vision.detectAprilTagsOnly(frame, orientation: .up)
        XCTAssertEqual(tagOnly.map(\.id), [200])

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

    func testPartialSingleWallChunkObliqueAngleAndAmbiguousRejection() throws {
        let root = try sequenceFixtureDirectory()
        let data = try Data(contentsOf: root.appending(path: "gps-sequence-v1.json"))
        let fixture = try JSONDecoder().decode(SequenceFixture.self, from: data)
        let vision = try makeVision()
        let k = fixture.intrinsics
        let intrinsics = CameraIntrinsics(fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy,
                                          width: k.width, height: k.height, source: .synthetic)

        // 1. Partial chunk of Wall 3 (~35% of the strip visible, rest occluded).
        let seq3Spec = try XCTUnwrap(fixture.frames.first { $0.frameSequence == 3 })
        let seq3URL = root.appending(path: seq3Spec.image)
        let seq3Img = try XCTUnwrap(CGImageSourceCreateWithURL(seq3URL as CFURL, nil)
            .flatMap { CGImageSourceCreateImageAtIndex($0, 0, nil) })
        let partialWall3 = try allocateFrame(width: k.width, height: k.height)
        try draw(partialWall3) { ctx in
            ctx.draw(seq3Img, in: CGRect(x: 0, y: 0, width: k.width, height: k.height))
            ctx.setFillColor(gray: 0.15, alpha: 1)
            ctx.fill(CGRect(x: 0, y: 0, width: 420, height: k.height))
            ctx.fill(CGRect(x: 860, y: 0, width: k.width - 860, height: k.height))
        }
        let partialRes = vision.analyze(partialWall3, orientation: .up, intrinsics: intrinsics)
        print("Metal partial Wall 3 chunk: GPS \(partialRes.outlines.map(\.id)), status \(partialRes.status), pose \(partialRes.pose != nil)")
        XCTAssertEqual(partialRes.outlines.first?.id, 3)
        XCTAssertTrue(partialRes.outlines.allSatisfy { $0.id == 3 })
        XCTAssertEqual(partialRes.status, .localized)
        let partialPose = try XCTUnwrap(partialRes.pose)
        XCTAssertEqual(partialPose.stripIDs, [3])
        XCTAssertEqual(partialPose.xM, seq3Spec.camera.position[0], accuracy: 0.35)
        XCTAssertEqual(partialPose.yM, seq3Spec.camera.position[1], accuracy: 0.35)
        XCTAssertEqual(partialPose.zM, seq3Spec.camera.position[2], accuracy: 0.20)

        // 2. Oblique single wall (Wall 1 alone from Corner 1+2 with Wall 2 masked out).
        let seq1Spec = try XCTUnwrap(fixture.frames.first { $0.frameSequence == 1 })
        let seq1URL = root.appending(path: seq1Spec.image)
        let seq1Img = try XCTUnwrap(CGImageSourceCreateWithURL(seq1URL as CFURL, nil)
            .flatMap { CGImageSourceCreateImageAtIndex($0, 0, nil) })
        let obliqueWall1 = try allocateFrame(width: k.width, height: k.height)
        try draw(obliqueWall1) { ctx in
            ctx.draw(seq1Img, in: CGRect(x: 0, y: 0, width: k.width, height: k.height))
            ctx.setFillColor(gray: 0.15, alpha: 1)
            ctx.fill(CGRect(x: 640, y: 0, width: k.width - 640, height: k.height))
        }
        let obliqueRes = vision.analyze(obliqueWall1, orientation: .up, intrinsics: intrinsics)
        print("Metal oblique Wall 1 alone: GPS \(obliqueRes.outlines.map(\.id)), status \(obliqueRes.status), pose \(obliqueRes.pose != nil)")
        XCTAssertEqual(obliqueRes.outlines.first?.id, 1)
        XCTAssertTrue(obliqueRes.outlines.allSatisfy { $0.id == 1 })
        XCTAssertEqual(obliqueRes.status, .localized)
        let obliquePose = try XCTUnwrap(obliqueRes.pose)
        XCTAssertEqual(obliquePose.stripIDs, [1])
        XCTAssertEqual(obliquePose.xM, seq1Spec.camera.position[0], accuracy: 0.45)
        XCTAssertEqual(obliquePose.yM, seq1Spec.camera.position[1], accuracy: 0.45)
        XCTAssertEqual(obliquePose.zM, seq1Spec.camera.position[2], accuracy: 0.20)

        let observed = try XCTUnwrap(obliqueRes.outlines.first)
        let truth = try XCTUnwrap(seq1Spec.gpsStrips.first { $0.id == 1 }).corners
        let maximumEdgeError = try XCTUnwrap(observed.corners.enumerated().map { index, point in
            let a = truth[index < 2 ? 0 : 3], b = truth[index < 2 ? 1 : 2]
            let dx = b[0] - a[0], dy = b[1] - a[1]
            let x = point.x * Double(k.width) - 0.5 - a[0]
            let y = point.y * Double(k.height) - 0.5 - a[1]
            return abs(dx * y - dy * x) / hypot(dx, dy)
        }.max())
        print("Metal oblique Wall 1 maximum edge error \(maximumEdgeError) px")
        XCTAssertLessThan(maximumEdgeError, 2.0)

        // 3. Tiny unidentifiable sliver (~70 px wide, < 8 columns) must NEVER invent a pose.
        let tinySliver = try allocateFrame(width: k.width, height: k.height)
        try draw(tinySliver) { ctx in
            ctx.draw(seq3Img, in: CGRect(x: 0, y: 0, width: k.width, height: k.height))
            ctx.setFillColor(gray: 0.15, alpha: 1)
            ctx.fill(CGRect(x: 0, y: 0, width: 600, height: k.height))
            ctx.fill(CGRect(x: 670, y: 0, width: k.width - 670, height: k.height))
        }
        let sliverRes = vision.analyze(tinySliver, orientation: .up, intrinsics: intrinsics)
        XCTAssertTrue(sliverRes.outlines.isEmpty)
        XCTAssertNil(sliverRes.pose)
        XCTAssertNotEqual(sliverRes.status, .localized)
    }

    func testSidewaysAndUpsideDownBuffersStillDetectAndLocalize() throws {
        let root = try sequenceFixtureDirectory()
        let data = try Data(contentsOf: root.appending(path: "gps-sequence-v1.json"))
        let fixture = try JSONDecoder().decode(SequenceFixture.self, from: data)
        let firstSpec = try XCTUnwrap(fixture.frames.first)
        let vision = try makeVision()
        let frame = try loadFrame(root.appending(path: firstSpec.image), maxSize: 1280)
        let k = fixture.intrinsics
        let baseK = CameraIntrinsics(fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy,
                                     width: k.width, height: k.height, source: .synthetic)

        // Simulate holding the iPhone sideways (both sides) and upside-down while the buffer
        // stays unrotated (e.g. Portrait Orientation Lock active): strips are 90°/270°/180° in luma.
        let cases: [(String, CGImagePropertyOrientation, CameraIntrinsics, Int, Int)] = [
            ("sideways-90CW", .right, baseK.rotatedClockwise90(), k.height, k.width),
            ("sideways-90CCW", .left, baseK.rotatedCounterClockwise90(), k.height, k.width),
            ("upside-down-180", .down, baseK.rotated180(), k.width, k.height),
        ]
        for (label, ciOrient, rotK, w, h) in cases {
            let rotated = try allocateFrame(width: w, height: h)
            CIContext().render(CIImage(cvPixelBuffer: frame).oriented(ciOrient), to: rotated)
            let analysis = vision.analyze(rotated, orientation: .up, intrinsics: rotK)
            print("Metal \(label) (360-deg roll): GPS \(analysis.outlines.map(\.id)), status \(analysis.status)")
            XCTAssertEqual(Set(analysis.outlines.map(\.id)), [1, 2], label)
            XCTAssertEqual(analysis.status, .localized, label)
            let pose = try XCTUnwrap(analysis.pose, label)
            XCTAssertEqual(pose.xM, firstSpec.camera.position[0], accuracy: 0.12, label)
            XCTAssertEqual(pose.yM, firstSpec.camera.position[1], accuracy: 0.12, label)
            XCTAssertEqual(pose.zM, firstSpec.camera.position[2], accuracy: 0.12, label)
        }
    }

    func testPrivatePhotosProduceGPSOutlinesWithoutPose() throws {
        guard let path = ProcessInfo.processInfo.environment["OZTON_GPS_SAMPLE_DIR"], !path.isEmpty else {
            throw XCTSkip("Set TEST_RUNNER_OZTON_GPS_SAMPLE_DIR to run private photo checks.")
        }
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
            let buffer = try loadFrame(url, maxSize: 4096)
            let analysis = vision.analyze(buffer, orientation: .up, intrinsics: nil)
            let gpuMs = (vision.lastGPUTime ?? 0) * 1000.0
            let ids = analysis.outlines.filter { $0.kind == .gps }.map(\.id)
            print("Metal \(vision.deviceName), \(name) (\(CVPixelBufferGetWidth(buffer))x\(CVPixelBufferGetHeight(buffer))): GPS \(ids), \(analysis.status), GPU \(String(format: "%.3f", gpuMs)) ms")
            XCTAssertTrue(minimumStrips.isSubset(of: Set(ids)), "\(name): got \(ids)")
            XCTAssertEqual(analysis.status, .noCalibration, name)
            XCTAssertNil(analysis.pose, name)
        }

        // Single-wall partial crops of real photo IMG_3898.jpg (left half = Strip 1, right half = Strip 2).
        let img3898 = URL(fileURLWithPath: path, isDirectory: true).appending(path: "IMG_3898.jpg")
        if FileManager.default.fileExists(atPath: img3898.path()),
           let src = CGImageSourceCreateWithURL(img3898 as CFURL, nil),
           let cg = CGImageSourceCreateImageAtIndex(src, 0, nil) {
            let w = cg.width, h = cg.height
            let leftHalf = try allocateFrame(width: w, height: h)
            try draw(leftHalf) { ctx in
                ctx.draw(cg, in: CGRect(x: 0, y: 0, width: w, height: h))
                ctx.setFillColor(gray: 0.1, alpha: 1)
                ctx.fill(CGRect(x: w / 2, y: 0, width: w - w / 2, height: h))
            }
            let leftRes = vision.analyze(leftHalf, orientation: .up, intrinsics: nil)
            print("Metal IMG_3898 left-half crop: GPS \(leftRes.outlines.map(\.id)), \(leftRes.status)")
            XCTAssertTrue(leftRes.outlines.contains { $0.id == 1 })
            XCTAssertTrue(leftRes.outlines.allSatisfy { $0.id == 1 })
            XCTAssertEqual(leftRes.status, .noCalibration)

            let rightHalf = try allocateFrame(width: w, height: h)
            try draw(rightHalf) { ctx in
                ctx.draw(cg, in: CGRect(x: 0, y: 0, width: w, height: h))
                ctx.setFillColor(gray: 0.1, alpha: 1)
                ctx.fill(CGRect(x: 0, y: 0, width: w / 2, height: h))
            }
            let rightRes = vision.analyze(rightHalf, orientation: .up, intrinsics: nil)
            print("Metal IMG_3898 right-half crop: GPS \(rightRes.outlines.map(\.id)), \(rightRes.status)")
            XCTAssertTrue(rightRes.outlines.contains { $0.id == 2 })
            XCTAssertTrue(rightRes.outlines.allSatisfy { $0.id == 2 })
            XCTAssertEqual(rightRes.status, .noCalibration)
        }
    }
}
