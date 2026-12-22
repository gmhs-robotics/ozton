import CoreGraphics
import CoreImage
import simd
import XCTest
@testable import OztonHub

final class MetalFieldVisionSceneTests: MetalFieldVisionTestCase {
    func testLiveProcessorUsesOnlyTheCurrentCaptureForStationaryMotionAndLoss() throws {
        _ = try makeVision()
        let root = try sequenceFixtureDirectory()
        let fixture = try JSONDecoder().decode(
            SequenceFixture.self, from: Data(contentsOf: root.appending(path: "gps-sequence-v1.json"))
        )
        let k = fixture.intrinsics
        let calibration = CameraIntrinsics(fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy,
                                           width: k.width, height: k.height, source: .synthetic)
        let processor = CameraFrameProcessor()
        var frameIDs: [UInt64] = []
        var poses: [GpsPoseEstimate?] = []
        for sequence in [1, 1, 2, 4, 2] {
            let spec = try XCTUnwrap(fixture.frames.first { $0.frameSequence == UInt64(sequence) })
            let image = try loadFrame(root.appending(path: spec.image), maxSize: 1280)
            let frame = try XCTUnwrap(processor.process(
                image, orientation: .up, intrinsics: calibration,
                detectRobotTags: false, encodeJPEGForStreaming: false
            ))
            frameIDs.append(frame.id)
            poses.append(frame.analysis.pose)
            XCTAssertNil(frame.jpeg)
            if sequence == 4 {
                XCTAssertNil(frame.analysis.pose)
                XCTAssertEqual(frame.analysis.diagnosticReason, .noDecode)
                XCTAssertTrue(frame.analysis.outlines.isEmpty)
            } else {
                let pose = try XCTUnwrap(frame.analysis.pose)
                let actual = SIMD3(pose.xM, pose.yM, pose.zM)
                let expected = SIMD3(spec.camera.position[0], spec.camera.position[1], spec.camera.position[2])
                XCTAssertLessThan(simd_distance(actual, expected), 0.10)
            }
        }
        XCTAssertEqual(frameIDs, [1, 2, 3, 4, 5])
        XCTAssertEqual(poses[0], poses[1])
        XCTAssertNotEqual(poses[1], poses[2])
        XCTAssertEqual(poses[2], poses[4])
    }

    func testStationaryCornerRecoversAfterIntermittentLoss() throws {
        _ = try makeVision()
        let root = try sequenceFixtureDirectory()
        let fixture = try JSONDecoder().decode(
            SequenceFixture.self, from: Data(contentsOf: root.appending(path: "gps-sequence-v1.json"))
        )
        let k = fixture.intrinsics
        let intrinsics = CameraIntrinsics(fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy,
                                         width: k.width, height: k.height, source: .synthetic)
        let corner = try XCTUnwrap(fixture.frames.first { $0.frameSequence == 2 })
        let loss = try XCTUnwrap(fixture.frames.first { $0.frameSequence == 4 })
        let visible = try loadFrame(root.appending(path: corner.image), maxSize: 1280)
        let obscured = try loadFrame(root.appending(path: loss.image), maxSize: 1280)
        let processor = CameraFrameProcessor()
        var reference: GpsPoseEstimate?
        for (index, hasObservations) in [true, true, true, false, true, false, true].enumerated() {
            let frame = try XCTUnwrap(processor.process(
                hasObservations ? visible : obscured, orientation: .up, intrinsics: intrinsics,
                detectRobotTags: false, encodeJPEGForStreaming: false
            ))
            XCTAssertEqual(frame.id, UInt64(index + 1))
            guard hasObservations else {
                XCTAssertNil(frame.analysis.pose)
                XCTAssertTrue(frame.analysis.outlines.isEmpty)
                XCTAssertEqual(frame.analysis.diagnosticReason, .noDecode)
                continue
            }
            let pose = try XCTUnwrap(frame.analysis.pose)
            XCTAssertEqual(Set(pose.stripIDs), [2, 3])
            let expected = corner.camera.position
            XCTAssertLessThan(simd_distance(SIMD3(pose.xM, pose.yM, pose.zM),
                                            SIMD3(expected[0], expected[1], expected[2])), 0.10)
            if let reference {
                XCTAssertEqual(pose.xM, reference.xM, accuracy: 1e-9)
                XCTAssertEqual(pose.yM, reference.yM, accuracy: 1e-9)
                XCTAssertEqual(pose.zM, reference.zM, accuracy: 1e-9)
                XCTAssertEqual(pose.headingRad, reference.headingRad, accuracy: 1e-6)
            } else {
                reference = pose
            }
        }
    }

    func testThreeWallsOpposingWallsAndOccludedSameWallLocalize() throws {
        let field = GPSField.portable
        let vision = try makeVision()
        let width = 1920, height = 1080
        let k = CameraIntrinsics(fx: 780, fy: 780, cx: 960, cy: 540,
                                 width: width, height: height, source: .synthetic)
        let eye = SIMD3<Double>(0.0, -1.55, 1.05)
        let lookAt = SIMD3<Double>(0.0, 1.60, 0.22)

        // 1. Three walls simultaneously (Wall 1 + Wall 3 + Wall 4)
        let threeWallFrame = try renderSyntheticGPSField(
            field: field, width: width, height: height, intrinsics: k,
            eye: eye, lookAt: lookAt, visibleStripIDs: [1, 3, 4]
        )
        let threeRes = vision.analyze(threeWallFrame, orientation: .up, intrinsics: k)
        let threeMs = (vision.lastGPUTime ?? 0) * 1000.0
        print("Metal 3-wall (1+3+4): strips \(threeRes.pose?.stripIDs ?? []), pts \(threeRes.pose?.pointCount ?? 0), RMSE \(String(format: "%.3f", threeRes.pose?.reprojectionRMSEPx ?? -1)) px, GPU \(String(format: "%.3f", threeMs)) ms")
        XCTAssertEqual(threeRes.status, .localized)
        let threePose = try XCTUnwrap(threeRes.pose)
        XCTAssertEqual(threePose.stripIDs, [1, 3, 4])
        XCTAssertEqual(threePose.xM, eye.x, accuracy: 0.08)
        XCTAssertEqual(threePose.yM, eye.y, accuracy: 0.08)
        XCTAssertEqual(threePose.zM, eye.z, accuracy: 0.08)
        XCTAssertLessThan(threePose.reprojectionRMSEPx, 1.2)

        // 2. Opposing walls (Wall 1 + Wall 3 only, Wall 4 occluded)
        let opposingFrame = try renderSyntheticGPSField(
            field: field, width: width, height: height, intrinsics: k,
            eye: eye, lookAt: lookAt, visibleStripIDs: [1, 3]
        )
        let oppRes = vision.analyze(opposingFrame, orientation: .up, intrinsics: k)
        print("Metal opposing walls (1+3): strips \(oppRes.pose?.stripIDs ?? []), pts \(oppRes.pose?.pointCount ?? 0), RMSE \(String(format: "%.3f", oppRes.pose?.reprojectionRMSEPx ?? -1)) px")
        XCTAssertEqual(oppRes.status, .localized)
        let oppPose = try XCTUnwrap(oppRes.pose)
        XCTAssertEqual(oppPose.stripIDs, [1, 3])
        XCTAssertEqual(oppPose.xM, eye.x, accuracy: 0.10)
        XCTAssertEqual(oppPose.yM, eye.y, accuracy: 0.10)
        XCTAssertEqual(oppPose.zM, eye.z, accuracy: 0.10)

        // 3. Single wall with center occluded -> two non-overlapping segments on Wall 1
        let singleEye = SIMD3<Double>(-0.20, 0.10, 0.95)
        let singleLook = SIMD3<Double>(1.80, 0.10, 0.25)
        let occludedFrame = try renderSyntheticGPSField(
            field: field, width: width, height: height, intrinsics: k,
            eye: singleEye, lookAt: singleLook, visibleStripIDs: [1],
            occludeColumnRanges: [1: 48...74]
        )
        let occRes = vision.analyze(occludedFrame, orientation: .up, intrinsics: k, collectDiagnostics: true)
        print("Metal occluded single wall (Wall 1, 2 chunks): outlines \(occRes.outlines.map(\.id)), \(occRes.diagnosticReason), pts \(occRes.pose?.pointCount ?? 0), z=\(String(format: "%.3f", occRes.pose?.zM ?? -1)) m, RMSE \(String(format: "%.3f", occRes.pose?.reprojectionRMSEPx ?? -1)) px")
        XCTAssertEqual(occRes.status, .localized)
        let occPose = try XCTUnwrap(occRes.pose)
        XCTAssertEqual(occPose.stripIDs, [1])
        XCTAssertEqual(occRes.outlines.count, 2)
        let occDiagnostics = try XCTUnwrap(occRes.diagnostics)
        XCTAssertEqual(occDiagnostics.gpsSlots.filter(\.acceptedInlier).count, 2)
        let junctionPoints = occDiagnostics.gpsJunctionInliers.reduce(0) { $0 + Int($1.points) }
        XCTAssertGreaterThan(junctionPoints, 0)
        XCTAssertEqual(occPose.pointCount, 8 + junctionPoints)
        // Must stay in the physical above-strip basin (never mirror-reflected under strip into floor)
        XCTAssertGreaterThan(occPose.zM, 0.50)
        XCTAssertLessThan(occPose.forwardVector.z, 0.0)
        XCTAssertEqual(occPose.xM, singleEye.x, accuracy: 0.20)
        XCTAssertEqual(occPose.yM, singleEye.y, accuracy: 0.20)
    }

    func testShowsReadableStripWithUnreliableOuterEdges() throws {
        let field = GPSField.portable
        let vision = try makeVision()
        let k = CameraIntrinsics(fx: 780, fy: 780, cx: 960, cy: 540,
                                 width: 1920, height: 1080, source: .synthetic)
        let eye = SIMD3<Double>(0, -1.55, 1.05)
        let lookAt = SIMD3<Double>(0, 1.60, 0.22)

        // The third strip retains its printed center code. Its extended edges
        // make the independently measured quadrilateral unsuitable for pose.
        let visibleStrips: [Set<UInt32>] = [[1, 3, 4], [1, 4], [1, 3, 4]]
        for strips in visibleStrips {
            let frame = try renderSyntheticGPSField(
                field: field, width: k.width, height: k.height, intrinsics: k, eye: eye, lookAt: lookAt,
                visibleStripIDs: strips, extendOuterEdgesFor: [3]
            )
            let result = vision.analyze(frame, orientation: .up, intrinsics: k, collectDiagnostics: true)
            let pose = try XCTUnwrap(result.pose)
            XCTAssertEqual(Set(pose.stripIDs), Set(strips.map(Int.init)))
            XCTAssertLessThan(simd_distance(SIMD3(pose.xM, pose.yM, pose.zM), eye), 0.10)
            XCTAssertEqual(Set(result.outlines.map(\.id)), strips)
            let diagnostics = try XCTUnwrap(result.diagnostics)
            XCTAssertEqual(Set(diagnostics.gpsSlots.filter(\.acceptedInlier).map(\.stripID)), [1, 4])
            XCTAssertEqual(Set(diagnostics.gpsJunctionInliers.map(\.stripID)), strips)
            let verified = diagnostics.verifiedGPSOutlines
            XCTAssertEqual(verified.contains { $0.stripID == 3 }, strips.contains(3))
            let longestDecoded = diagnostics.gpsSlots.filter { $0.stripID == 4 }.map(\.bits).max() ?? 0
            XCTAssertTrue(verified.contains { $0.stripID == 4 && Int($0.bits) > longestDecoded })
        }
    }

    func testFarStripContributesWhenGlareErasesSomeColumns() throws {
        let field = GPSField.portable
        let vision = try makeVision()
        let k = CameraIntrinsics(fx: 1560, fy: 1560, cx: 1920, cy: 1080,
                                 width: 3840, height: 2160, source: .synthetic)
        let eye = SIMD3<Double>(0, -1.55, 1.05)
        let lookAt = SIMD3<Double>(0, 1.60, 0.22)
        let farStrip = try XCTUnwrap(field.strips.first { $0.id == 3 })
        let origin = SIMD3<Double>(Double(farStrip.startTopCornerM.x), Double(farStrip.startTopCornerM.y),
                                   Double(farStrip.startTopCornerM.z))
        let column = SIMD3<Double>(Double(farStrip.columnTangent.x), Double(farStrip.columnTangent.y),
                                   Double(farStrip.columnTangent.z)) * Double(field.columnWidth)
        let down = SIMD3(0, 0, -2 * Double(field.rowHeightM))
        var reference: SIMD3<Double>?
        for offset in [0, 5] {
            // No 22-column stretch is complete, but a longer stock word
            // uniquely identifies the strip despite the missing contrast.
            let glare = Set(stride(from: offset, to: field.columnsPerStrip, by: 10))
            let frame = try renderSyntheticGPSField(
                field: field, width: k.width, height: k.height, intrinsics: k, eye: eye, lookAt: lookAt,
                visibleStripIDs: [1, 3, 4], erasedColumns: [3: glare], extendOuterEdgesFor: [3]
            )
            let result = vision.analyze(frame, orientation: .up, intrinsics: k, collectDiagnostics: true)
            let pose = try XCTUnwrap(result.pose)
            let diagnostics = try XCTUnwrap(result.diagnostics)
            XCTAssertEqual(Set(diagnostics.gpsSlots.filter(\.acceptedInlier).map(\.stripID)), [1, 4])
            XCTAssertEqual(Set(pose.stripIDs), [1, 3, 4])
            XCTAssertTrue(diagnostics.gpsJunctionInliers.contains { $0.stripID == 3 && $0.points > 0 })
            let position = SIMD3(pose.xM, pose.yM, pose.zM)
            XCTAssertLessThan(simd_distance(position, eye), 0.08)
            if let reference { XCTAssertLessThan(simd_distance(position, reference), 0.02) }
            reference = position

            // Strip 3 has no accepted decoded seed, so its outlines are all verified projections.
            let spans = diagnostics.verifiedGPSOutlines.filter { $0.stripID == 3 }
            let outlines = result.outlines.filter { $0.kind == .gps && $0.id == 3 }
            XCTAssertFalse(spans.isEmpty)
            XCTAssertEqual(spans.count, outlines.count)
            let right = simd_cross(pose.forwardVector, pose.upVector)
            for (span, outline) in zip(spans, outlines) {
                let a = origin + Double(span.column) * column
                let b = a + Double(span.bits) * column
                for (world, corner) in zip([a, b, b + down, a + down], outline.corners) {
                    let delta = world - position
                    let cameraPoint = SIMD3(simd_dot(delta, right), simd_dot(delta, -pose.upVector),
                                            simd_dot(delta, pose.forwardVector))
                    let projected = try XCTUnwrap(k.project(cameraPoint: cameraPoint))
                    XCTAssertEqual(corner.x * CGFloat(k.width) - 0.5, projected.x, accuracy: 0.05)
                    XCTAssertEqual(corner.y * CGFloat(k.height) - 0.5, projected.y, accuracy: 0.05)
                }
            }
        }

        // Illumination ramp into genuine shadow (sep drops to 0.10, below the legacy 0.12
        // fixed contrast gate) plus clipped glare erasures: Wall 3 must remain recovered
        // into the shadowed section using local black/white reference normalization.
        let rampClipped = Set([10, 40, 70, 100])
        let rampFrame = try renderSyntheticGPSField(
            field: field, width: k.width, height: k.height, intrinsics: k, eye: eye, lookAt: lookAt,
            visibleStripIDs: [1, 3, 4],
            clippedColumns: [3: rampClipped],
            extendOuterEdgesFor: [3],
            stripLevels: { id, col in
                guard id == 3 else { return (0.06, 0.94) }
                let t = Double(col) / Double(field.columnsPerStrip - 1)
                let black = 0.06 - 0.02 * t          // 0.06 -> 0.04
                let white = 0.94 - 0.80 * t          // 0.94 -> 0.14 (sep 0.88 -> 0.10)
                return (black, white)
            }
        )
        let rampResult = vision.analyze(rampFrame, orientation: .up, intrinsics: k, collectDiagnostics: true)
        let rampPose = try XCTUnwrap(rampResult.pose)
        let rampDiag = try XCTUnwrap(rampResult.diagnostics)
        XCTAssertEqual(Set(rampPose.stripIDs), [1, 3, 4])
        XCTAssertTrue(rampDiag.gpsJunctionInliers.contains { $0.stripID == 3 && $0.points >= 20 })
        XCTAssertLessThan(simd_distance(SIMD3(rampPose.xM, rampPose.yM, rampPose.zM), eye), 0.08)
        let shadowSpans = rampDiag.verifiedGPSOutlines.filter { $0.stripID == 3 }
        XCTAssertTrue(shadowSpans.contains { Int($0.column + $0.bits) >= 120 },
                      "Expected verified coverage to extend into the shadowed tail of the illumination ramp.")

        // Pure shadow below the legacy 0.12 fixed contrast gate across the entire strip (sep = 0.10).
        let pureShadowFrame = try renderSyntheticGPSField(
            field: field, width: k.width, height: k.height, intrinsics: k, eye: eye, lookAt: lookAt,
            visibleStripIDs: [1, 3, 4],
            extendOuterEdgesFor: [3],
            stripLevels: { id, _ in
                id == 3 ? (0.05, 0.15) : (0.06, 0.94)
            }
        )
        let shadowResult = vision.analyze(pureShadowFrame, orientation: .up, intrinsics: k, collectDiagnostics: true)
        let shadowPose = try XCTUnwrap(shadowResult.pose)
        let shadowDiag = try XCTUnwrap(shadowResult.diagnostics)
        XCTAssertEqual(Set(shadowPose.stripIDs), [1, 3, 4])
        XCTAssertTrue(shadowDiag.gpsJunctionInliers.contains { $0.stripID == 3 && $0.points >= 20 })
        XCTAssertLessThan(simd_distance(SIMD3(shadowPose.xM, shadowPose.yM, shadowPose.zM), eye), 0.08)

        // Guard: sub-noise-floor flat separation (0.04 < 0.045 noise floor) must remain
        // completely unreadable — never invent spans or junctions.
        let flatFrame = try renderSyntheticGPSField(
            field: field, width: k.width, height: k.height, intrinsics: k, eye: eye, lookAt: lookAt,
            visibleStripIDs: [1, 3, 4],
            extendOuterEdgesFor: [3],
            stripLevels: { id, _ in
                id == 3 ? (0.88, 0.92) : (0.06, 0.94)
            }
        )
        let flatResult = vision.analyze(flatFrame, orientation: .up, intrinsics: k, collectDiagnostics: true)
        let flatDiag = try XCTUnwrap(flatResult.diagnostics)
        XCTAssertFalse(flatDiag.verifiedGPSOutlines.contains { $0.stripID == 3 })
        XCTAssertFalse(flatDiag.gpsJunctionInliers.contains { $0.stripID == 3 })
        XCTAssertEqual(Set(try XCTUnwrap(flatResult.pose).stripIDs), [1, 4])
    }

    func testStrayPartialAndPixelNoiseDoNotKillValidPose() throws {
        let field = GPSField.portable
        let vision = try makeVision()
        let width = 1280, height = 720
        let k = CameraIntrinsics(fx: 860, fy: 860, cx: 640, cy: 360,
                                 width: width, height: height, source: .synthetic)
        let eye = SIMD3<Double>(-1.05, 0.95, 0.92)
        let lookAt = SIMD3<Double>(0.80, -0.80, 0.25)

        // Render clean Corner 1+2 with pixel noise, then stamp an offset stray partial from
        // Wall 4 near the bottom of the frame (simulating the physical-device stray partial).
        let noisyFrame = try renderSyntheticGPSField(
            field: field, width: width, height: height, intrinsics: k,
            eye: eye, lookAt: lookAt, visibleStripIDs: [1, 2],
            noiseAmplitude: 0.06
        )
        let straySource = try renderSyntheticGPSField(
            field: field, width: width, height: height, intrinsics: k,
            eye: SIMD3<Double>(0.0, -0.8, 0.6), lookAt: SIMD3<Double>(0.0, 1.8, 0.26),
            visibleStripIDs: [4]
        )
        let stray = vision.analyze(straySource, orientation: .up, intrinsics: nil)
        let patch = try XCTUnwrap(stray.outlines.first { $0.id == 4 })
        let xs = patch.corners.map { $0.x * Double(width) }
        let ys = patch.corners.map { (1 - $0.y) * Double(height) }
        let rect = CGRect(
            x: (xs.min() ?? 0) - 12, y: (ys.min() ?? 0) - 6,
            width: (xs.max() ?? 0) - (xs.min() ?? 0) + 24,
            height: (ys.max() ?? 0) - (ys.min() ?? 0) + 12
        ).integral
        let source = CIImage(cvPixelBuffer: straySource)
        let crop = try XCTUnwrap(CIContext().createCGImage(source, from: rect))
        try draw(noisyFrame) { ctx in
            ctx.draw(crop, in: CGRect(x: 120, y: 50, width: rect.width, height: rect.height))
        }
        let beforeFit = vision.analyze(noisyFrame, orientation: .up, intrinsics: nil)
        XCTAssertEqual(Set(beforeFit.outlines.map(\.id)), [1, 2, 4])

        let res = vision.analyze(noisyFrame, orientation: .up, intrinsics: k)
        print("Metal noisy 2-wall + stray partial: status \(res.status), strips \(res.pose?.stripIDs ?? []), outlines \(res.outlines.map(\.id)), RMSE \(String(format: "%.3f", res.pose?.reprojectionRMSEPx ?? -1)) px")
        XCTAssertEqual(res.status, .localized)
        let pose = try XCTUnwrap(res.pose)
        XCTAssertEqual(Set(pose.stripIDs), [1, 2])
        // Stray Wall 4 partial must be rejected from both pose AND localized outlines
        XCTAssertFalse(pose.stripIDs.contains(4))
        XCTAssertFalse(res.outlines.contains { $0.id == 4 })
        XCTAssertEqual(pose.xM, eye.x, accuracy: 0.12)
        XCTAssertEqual(pose.yM, eye.y, accuracy: 0.12)
        XCTAssertEqual(pose.zM, eye.z, accuracy: 0.12)
    }

    func testConflictingDecodedPatchesWithholdPose() throws {
        let root = try sequenceFixtureDirectory()
        let fixture = try JSONDecoder().decode(
            SequenceFixture.self, from: Data(contentsOf: root.appending(path: "gps-sequence-v1.json"))
        )
        let k = fixture.intrinsics
        let calibration = CameraIntrinsics(fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy,
                                           width: k.width, height: k.height, source: .synthetic)
        let spec = try XCTUnwrap(fixture.frames.first { $0.frameSequence == 2 })
        let camera = CIContext()
        let original = try loadFrame(root.appending(path: spec.image), maxSize: 1280)
        let vision = try makeVision()
        let decoded = vision.analyze(original, orientation: .up, intrinsics: nil)
        let moved = try allocateFrame(width: k.width, height: k.height)
        let image = CIImage(cvPixelBuffer: original)
        let patches = try [UInt32(2), 3].map { id -> (CGImage, CGRect) in
            let outline = try XCTUnwrap(decoded.outlines.first { $0.id == id })
            let xs = outline.corners.map { $0.x * Double(k.width) }
            let ys = outline.corners.map { (1 - $0.y) * Double(k.height) }
            let left = try XCTUnwrap(xs.min()), bottom = try XCTUnwrap(ys.min())
            // Keep the neighboring cells that let the detector seed the far-wall patch.
            let horizontalMargin: Double = id == 2 ? 36 : 12
            let rect = CGRect(x: left - horizontalMargin, y: bottom - 8,
                              width: try XCTUnwrap(xs.max()) - left + 2 * horizontalMargin,
                              height: try XCTUnwrap(ys.max()) - bottom + 16).integral
            let crop = try XCTUnwrap(camera.createCGImage(image, from: rect))
            return (crop, id == 2 ? rect : rect.offsetBy(dx: 0, dy: -160))
        }
        try draw(moved) { context in
            context.setFillColor(gray: 0.78, alpha: 1)
            context.fill(CGRect(x: 0, y: 0, width: k.width, height: k.height))
            for (crop, rect) in patches { context.draw(crop, in: rect) }
        }
        let observations = vision.analyze(moved, orientation: .up, intrinsics: nil)
        XCTAssertEqual(observations.outlines.map(\.id), [2, 3],
                       "The conflicting-patch fixture must expose both strips before pose fitting")
        let analysis = vision.analyze(moved, orientation: .up, intrinsics: calibration)
        XCTAssertEqual(analysis.outlines.map(\.id), [2, 3])
        XCTAssertNil(analysis.pose)
        XCTAssertEqual(analysis.diagnosticReason, .residualRejected)
    }

    func test1080pVs4KResolutionScalingBenchmark() throws {
        let field = GPSField.portable
        let vision = try makeVision()
        let eye = SIMD3<Double>(0.0, -1.55, 1.05)
        let lookAt = SIMD3<Double>(0.0, 1.60, 0.22)

        for (label, w, h, f) in [("1080p", 1920, 1080, 780.0), ("4K", 3840, 2160, 1560.0)] {
            let k = CameraIntrinsics(fx: f, fy: f, cx: Double(w) * 0.5, cy: Double(h) * 0.5,
                                     width: w, height: h, source: .synthetic)
            let frame = try renderSyntheticGPSField(
                field: field, width: w, height: h, intrinsics: k,
                eye: eye, lookAt: lookAt, visibleStripIDs: [1, 3, 4]
            )
            // Warmup + 5-frame average
            _ = vision.analyze(frame, orientation: .up, intrinsics: k)
            var times: [Double] = []
            var lastRes: FieldAnalysis?
            let clock = ContinuousClock()
            let start = clock.now
            for _ in 0..<5 {
                let res = vision.analyze(frame, orientation: .up, intrinsics: k)
                lastRes = res
                times.append((vision.lastGPUTime ?? 0) * 1000.0)
            }
            let elapsed = start.duration(to: clock.now).components
            let wallMs = (Double(elapsed.seconds) * 1000 + Double(elapsed.attoseconds) / 1e15) / Double(times.count)
            let avgMs = times.reduce(0, +) / Double(times.count)
            let pose = try XCTUnwrap(lastRes?.pose, label)
            let posErr = simd_distance(SIMD3(pose.xM, pose.yM, pose.zM), eye)
            let avgStripHeightPx = (lastRes?.outlines.map { o in
                hypot((o.corners[3].x - o.corners[0].x) * Double(w),
                      (o.corners[3].y - o.corners[0].y) * Double(h))
            }.reduce(0, +) ?? 0) / Double(max(1, lastRes?.outlines.count ?? 1))
            print("Metal benchmark \(label) (\(w)x\(h)): strips \(pose.stripIDs), avgStripH \(String(format: "%.1f", avgStripHeightPx)) px, posErr \(String(format: "%.4f", posErr)) m, RMSE \(String(format: "%.3f", pose.reprojectionRMSEPx)) px, warm GPU \(String(format: "%.3f", avgMs)) ms, total \(String(format: "%.3f", wallMs)) ms (\(vision.deviceName))")
            XCTAssertEqual(pose.stripIDs, [1, 3, 4], label)
            XCTAssertLessThan(posErr, 0.08, label)
        }
    }
}
