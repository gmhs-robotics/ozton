import CoreGraphics
import CoreVideo
import Metal
import simd
import XCTest
@testable import OztonHub

final class TripodRobotReferenceTests: XCTestCase {
    func testRobotReferenceFixtureRoundTripAndPoseObservation() throws {
        let fixtureURL = URL(fileURLWithPath: #filePath)
            .deletingLastPathComponent().deletingLastPathComponent().deletingLastPathComponent()
            .appending(path: "ozton-hub/companion/v1/robot-reference.json")
        let data = try Data(contentsOf: fixtureURL)
        let ref = try JSONDecoder().decode(RobotReferencePayload.self, from: data)
        XCTAssertTrue(ref.isValid)
        XCTAssertEqual(ref.lockID, "c1a460f0-8693-4204-8362-e93eaaceaade")
        XCTAssertEqual(ref.tagID, 200)
        XCTAssertEqual(ref.captureUnixUs, 1_797_789_600_000_000)
        XCTAssertEqual(ref.xM, 0.42, accuracy: 1e-6)
        XCTAssertEqual(ref.yM, -0.31, accuracy: 1e-6)
        XCTAssertEqual(ref.headingRad, 0.6, accuracy: 1e-6)
        XCTAssertEqual(ref.confidence, 0.8, accuracy: 1e-6)
        XCTAssertEqual(ref.reprojectionRMSEPx, 0.9, accuracy: 1e-6)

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

    func testKnownTransformMetalTagAndTripodLockRecoverRobotPose() throws {
        guard let device = MTLCreateSystemDefaultDevice() else {
            throw XCTSkip("No Metal device available")
        }
        let map = try FieldLandmarkMap.load()
        let vision = try MetalFieldVision(device: device, map: map)

        let width = 1920, height = 1080
        let k = CameraIntrinsics(fx: 1150, fy: 1150, cx: 960, cy: 540,
                                 width: width, height: height, source: .captureDevice)
        let camEye = SIMD3<Double>(-0.90, -1.10, 1.35)
        let camTarget = SIMD3<Double>(0.35, -0.15, 0.28)
        let camFwd = simd_normalize(camTarget - camEye)
        let worldUp = SIMD3<Double>(0, 0, 1)
        let camRight = simd_normalize(simd_cross(camFwd, worldUp))
        let camUp = simd_normalize(simd_cross(camRight, camFwd))

        let lockedCameraPose = GpsPoseEstimate(
            xM: camEye.x, yM: camEye.y, zM: camEye.z,
            headingRad: atan2(-camFwd.x, camFwd.y),
            reprojectionRMSEPx: 0.25, inlierRatio: 1.0, pointCount: 8, stripIDs: [1, 2],
            intrinsicsSource: .captureDevice,
            forwardVector: camFwd, upVector: camUp,
            intrinsics: k,
            fieldMap: FieldMapIdentity(id: map.id, revision: map.revision)
        )
        let lock = TripodCalibrationLock(cameraPose: lockedCameraPose)

        // Ground-truth robot pose and rigid chassis tag offset.
        let truthRobotX = 0.35
        let truthRobotY = -0.25
        let truthHeading = 0.55
        let config = TripodMountConfig(
            tagID: 200,
            tagSizeM: 0.1524,
            mountRightM: 0.04,
            mountForwardM: 0.11,
            mountYawRad: 0.20
        )
        let tagZ = 0.32
        let robotFwd = SIMD2<Double>(-sin(truthHeading), cos(truthHeading))
        let robotRight = SIMD2<Double>(cos(truthHeading), sin(truthHeading))
        let tagCenter = SIMD3<Double>(
            truthRobotX + config.mountRightM * robotRight.x + config.mountForwardM * robotFwd.x,
            truthRobotY + config.mountRightM * robotRight.y + config.mountForwardM * robotFwd.y,
            tagZ
        )
        let tagHeading = truthHeading + config.mountYawRad
        let tagAxisY = SIMD3<Double>(-sin(tagHeading), cos(tagHeading), 0)
        let tagAxisX = SIMD3<Double>(cos(tagHeading), sin(tagHeading), 0)

        func project(_ w: SIMD3<Double>) -> CGPoint {
            let d = w - camEye
            let cx = simd_dot(d, camRight)
            let cy = -simd_dot(d, camUp)
            let cz = simd_dot(d, camFwd)
            let u = k.fx * (cx / cz) + k.cx
            let v = k.fy * (cy / cz) + k.cy
            return CGPoint(x: u, y: Double(height) - v)
        }

        // Render rigid tag36h11 #200 with white quiet zone onto a 1080p Metal-compatible buffer.
        var maybeBuffer: CVPixelBuffer?
        let attrs: [CFString: Any] = [
            kCVPixelBufferIOSurfacePropertiesKey: [:] as [String: Any],
            kCVPixelBufferMetalCompatibilityKey: true,
        ]
        XCTAssertEqual(CVPixelBufferCreate(nil, width, height, kCVPixelFormatType_32BGRA,
                                           attrs as CFDictionary, &maybeBuffer), kCVReturnSuccess)
        let buffer = try XCTUnwrap(maybeBuffer)

        CVPixelBufferLockBaseAddress(buffer, [])
        let ctx = try XCTUnwrap(CGContext(
            data: CVPixelBufferGetBaseAddress(buffer), width: width, height: height,
            bitsPerComponent: 8, bytesPerRow: CVPixelBufferGetBytesPerRow(buffer),
            space: CGColorSpaceCreateDeviceRGB(),
            bitmapInfo: CGBitmapInfo.byteOrder32Little.rawValue | CGImageAlphaInfo.premultipliedFirst.rawValue
        ))
        ctx.setFillColor(gray: 0.45, alpha: 1.0)
        ctx.fill(CGRect(x: 0, y: 0, width: width, height: height))

        let cellSize = config.tagSizeM / 8.0
        func tagPoint(_ u: Double, _ v: Double) -> CGPoint {
            // u in [0, 8] left->right (+X_tag), v in [0, 8] top->bottom (-Y_tag)
            let lx = (u - 4.0) * cellSize
            let ly = (4.0 - v) * cellSize
            return project(tagCenter + tagAxisX * lx + tagAxisY * ly)
        }
        func fillQuad(_ p0: CGPoint, _ p1: CGPoint, _ p2: CGPoint, _ p3: CGPoint, gray: CGFloat) {
            ctx.setFillColor(gray: gray, alpha: 1.0)
            ctx.beginPath()
            ctx.move(to: p0)
            ctx.addLine(to: p1)
            ctx.addLine(to: p2)
            ctx.addLine(to: p3)
            ctx.closePath()
            ctx.fillPath()
        }
        // White quiet zone (-1..9) and black 8x8 border (0..8)
        fillQuad(tagPoint(-1, -1), tagPoint(9, -1), tagPoint(9, 9), tagPoint(-1, 9), gray: 0.96)
        fillQuad(tagPoint(0, 0), tagPoint(8, 0), tagPoint(8, 8), tagPoint(0, 8), gray: 0.04)

        let code = RobotTagCodes.codes[0] // tag36h11 #200
        for (index, cell) in map.apriltag.bitCells.enumerated() where (code & (1 << (35 - index))) != 0 {
            let cx = Double(cell[0]), cy = Double(cell[1])
            fillQuad(tagPoint(cx, cy), tagPoint(cx + 1, cy),
                     tagPoint(cx + 1, cy + 1), tagPoint(cx, cy + 1), gray: 0.96)
        }
        CVPixelBufferUnlockBaseAddress(buffer, [])

        let analysis = vision.analyze(buffer, orientation: .up, intrinsics: k, detectRobotTags: true)
        let tagOutline = try XCTUnwrap(analysis.outlines.first { $0.kind == .robotTag && $0.id == 200 })

        let reference = try XCTUnwrap(TripodRobotPoseSolver.solve(
            outline: tagOutline,
            lock: lock,
            config: config,
            captureUnixUs: 1_797_789_600_500_000
        ))
        XCTAssertTrue(reference.isValid)
        XCTAssertEqual(reference.lockID, lock.lockID)
        XCTAssertEqual(reference.tagID, 200)
        XCTAssertEqual(reference.xM, truthRobotX, accuracy: 0.025)
        XCTAssertEqual(reference.yM, truthRobotY, accuracy: 0.025)
        XCTAssertEqual(reference.headingRad, truthHeading, accuracy: 0.04)
        XCTAssertGreaterThan(reference.confidence, 0.5)
        XCTAssertLessThanOrEqual(reference.confidence, 1.0)
        XCTAssertLessThan(reference.reprojectionRMSEPx, 1.5)
    }

    func testTripodLockInvalidatesOnCameraMovement() {
        let k = CameraIntrinsics(fx: 1000, fy: 1000, cx: 960, cy: 540,
                                 width: 1920, height: 1080, source: .captureDevice)
        let map = FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
        let base = GpsPoseEstimate(
            xM: 0.0, yM: -1.5, zM: 1.2, headingRad: 0.0,
            reprojectionRMSEPx: 0.3, inlierRatio: 1.0, pointCount: 8, stripIDs: [1, 2],
            intrinsicsSource: .captureDevice,
            forwardVector: SIMD3(0, 1, -0.2), upVector: SIMD3(0, 0.2, 1),
            intrinsics: k, fieldMap: map
        )
        let lock = TripodCalibrationLock(cameraPose: base)

        let smallJitter = GpsPoseEstimate(
            xM: 0.02, yM: -1.49, zM: 1.21, headingRad: 0.01,
            reprojectionRMSEPx: 0.35, inlierRatio: 1.0, pointCount: 8, stripIDs: [1, 2],
            intrinsicsSource: .captureDevice,
            forwardVector: SIMD3(0.01, 1, -0.2), upVector: SIMD3(0, 0.2, 1),
            intrinsics: k, fieldMap: map
        )
        XCTAssertTrue(lock.isConsistent(with: smallJitter))

        let bumpedTripod = GpsPoseEstimate(
            xM: 0.16, yM: -1.5, zM: 1.2, headingRad: 0.0,
            reprojectionRMSEPx: 0.3, inlierRatio: 1.0, pointCount: 8, stripIDs: [1, 2],
            intrinsicsSource: .captureDevice,
            forwardVector: SIMD3(0, 1, -0.2), upVector: SIMD3(0, 0.2, 1),
            intrinsics: k, fieldMap: map
        )
        XCTAssertFalse(lock.isConsistent(with: bumpedTripod))
    }
}
