import CoreGraphics
import CoreVideo
import simd
import XCTest
@testable import OztonHub

final class TripodMetalTests: MetalFieldVisionTestCase {
    func testHorizontalTagProducesRobotOriginAndHeadingWithoutChangingGPS() throws {
        let vision = try makeVision()
        let map = try FieldLandmarkMap.load()
        let k = CameraIntrinsics(fx: 860, fy: 860, cx: 640, cy: 360,
                                 width: 1280, height: 720, source: .synthetic)
        let eye = SIMD3(-1.05, 0.95, 0.92), target = SIMD3(0.80, -0.80, 0.25)
        let forward = simd_normalize(target - eye)
        let right = simd_normalize(simd_cross(forward, SIMD3(0, 0, 1)))
        let up = simd_cross(right, forward)
        let mapID = FieldMapIdentity(id: map.id, revision: map.revision)
        let camera = GpsPoseEstimate(xM: eye.x, yM: eye.y, zM: eye.z, headingRad: 0,
                                      reprojectionRMSEPx: 0, inlierRatio: 1, pointCount: 8,
                                      stripIDs: [1, 2], intrinsicsSource: .synthetic, forwardVector: forward,
                                      upVector: up, intrinsics: k, fieldMap: mapID)
        let mount = ChassisTagMount(id: 200, sizeM: 0.28, heightM: 0.22,
                                     rightM: 0.11, forwardM: -0.08, topYawRad: 0.48)
        let anchor = TripodAnchor(request: TripodRequest(id: UUID(), mount: mount), pose: camera)
        let origin = SIMD2(-0.05, -0.10)
        for (index, heading) in [0.61, -2.78, .pi].enumerated() {
            let frame = try renderSyntheticGPSField(map: map, width: k.width, height: k.height,
                                                    intrinsics: k, eye: eye, lookAt: target,
                                                    visibleStripIDs: [1, 2])
            try paintTag(in: frame, map: map, camera: camera, origin: origin, heading: heading, mount: mount)
            let ordinary = vision.analyze(frame, orientation: .up, intrinsics: k)
            let result = vision.analyze(frame, orientation: .up, intrinsics: k, tripod: anchor)
            XCTAssertEqual(result.pose, ordinary.pose)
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

            let wrongMount = ChassisTagMount(id: 200, sizeM: 0.4, heightM: mount.heightM,
                                              rightM: mount.rightM, forwardM: mount.forwardM, topYawRad: mount.topYawRad)
            let wrong = TripodAnchor(request: TripodRequest(id: UUID(), mount: wrongMount), pose: camera)
            XCTAssertNil(vision.analyze(frame, orientation: .up, intrinsics: k, tripod: wrong).robotFit)
            XCTAssertNil(vision.analyze(frame, orientation: .up, intrinsics: nil, tripod: anchor).robotFit)
            print("Metal tripod measured (\(fit.xM), \(fit.yM)), heading \(fit.headingRad), RMS \(fit.reprojectionRMSEPx) px")

            if index == 0 {
                let processor = CameraFrameProcessor()
                let liveK = CameraIntrinsics(fx: k.fx, fy: k.fy, cx: k.cx, cy: k.cy,
                                             width: k.width, height: k.height, source: .captureDevice)
                let begin: Int64 = 1_797_789_600_000_000
                for index in 0...6 {
                    let capture = begin + Int64(index) * 100_000
                    let live = try XCTUnwrap(processor.process(
                        frame, orientation: .up, intrinsics: liveK, detectRobotTags: false,
                        encodeJPEGForStreaming: false, tripodRequest: anchor.request, exposureUnixUs: capture,
                        trackingTimeUs: UInt64(index) * 100_000
                    ))
                    XCTAssertNil(live.jpeg)
                    XCTAssertNotNil(live.rawAnalysis.pose)
                    XCTAssertEqual(live.analysis.pose != nil, index >= 2)
                    if index < 6 {
                        XCTAssertNil(live.tripod.reference)
                    } else {
                        let measured = try XCTUnwrap(live.tripod.reference)
                        XCTAssertEqual(measured.captureUnixUs, capture)
                        XCTAssertEqual(measured.xM, origin.x, accuracy: 0.025)
                        XCTAssertEqual(measured.yM, origin.y, accuracy: 0.025)
                        XCTAssertEqual(measured.headingRad, heading, accuracy: 0.055)
                    }
                }
                let missingTimestamp = try XCTUnwrap(processor.process(
                    frame, orientation: .up, intrinsics: liveK, detectRobotTags: false,
                    encodeJPEGForStreaming: false, tripodRequest: anchor.request, trackingTimeUs: 700_000
                ))
                XCTAssertNil(missingTimestamp.tripod.reference)
                XCTAssertNotNil(missingTimestamp.analysis.pose)
            }

            try paintTag(in: frame, map: map, camera: camera, origin: origin + SIMD2(0.48, 0.33), heading: heading, mount: mount)
            let duplicate = vision.analyze(frame, orientation: .up, intrinsics: k, tripod: anchor)
            XCTAssertNotNil(duplicate.pose)
            XCTAssertNil(duplicate.robotFit)
            XCTAssertFalse(duplicate.outlines.contains { $0.kind == .robotTag && $0.id == 200 })
        }
    }

    func testNative4KCaptureSolvesGPSAndRobotTagInPortrait() throws {
        let vision = try makeVision()
        let map = try FieldLandmarkMap.load()
        let k = CameraIntrinsics(fx: 2580, fy: 2580, cx: 1920, cy: 1080,
                                 width: 3840, height: 2160, source: .captureDevice)
        let eye = SIMD3(-1.05, 0.95, 0.92), target = SIMD3(0.80, -0.80, 0.25)
        let forward = simd_normalize(target - eye)
        let right = simd_normalize(simd_cross(forward, SIMD3(0, 0, 1)))
        let up = simd_cross(right, forward)
        let camera = GpsPoseEstimate(
            xM: eye.x, yM: eye.y, zM: eye.z, headingRad: 0, reprojectionRMSEPx: 0,
            inlierRatio: 1, pointCount: 8, stripIDs: [1, 2], intrinsicsSource: .captureDevice,
            forwardVector: forward, upVector: up, intrinsics: k,
            fieldMap: FieldMapIdentity(id: map.id, revision: map.revision)
        )
        let mount = ChassisTagMount(id: 200, sizeM: 0.28, heightM: 0.22,
                                    rightM: 0.11, forwardM: -0.08, topYawRad: 0.48)
        let frame = try renderSyntheticGPSField(
            map: map, width: k.width, height: k.height, intrinsics: k,
            eye: eye, lookAt: target, visibleStripIDs: [1, 2]
        )
        let origin = SIMD2(-0.05, -0.10)
        try paintTag(in: frame, map: map, camera: camera, origin: origin, heading: 0.61, mount: mount)
        let native = try videoRangeBuffer(from: frame)
        let portrait = k.oriented(.right)
        let anchor = TripodAnchor(request: TripodRequest(id: UUID(), mount: mount), pose: camera)
        let portraitCamera = GpsPoseEstimate(
            xM: eye.x, yM: eye.y, zM: eye.z, headingRad: 0, reprojectionRMSEPx: 0,
            inlierRatio: 1, pointCount: 8, stripIDs: [1, 2], intrinsicsSource: .captureDevice,
            forwardVector: forward, upVector: -right, intrinsics: portrait, fieldMap: camera.fieldMap
        )
        let portraitAnchor = TripodAnchor(request: anchor.request, pose: portraitCamera)
        let result = vision.analyze(native, orientation: .right, intrinsics: portrait, tripod: portraitAnchor)
        let pose = try XCTUnwrap(result.pose)
        XCTAssertEqual(Set(pose.stripIDs), [1, 2])
        XCTAssertEqual(pose.xM, eye.x, accuracy: 0.025)
        XCTAssertEqual(pose.yM, eye.y, accuracy: 0.025)
        let robot = try XCTUnwrap(result.robotFit)
        XCTAssertEqual(robot.xM, origin.x, accuracy: 0.015)
        XCTAssertEqual(robot.yM, origin.y, accuracy: 0.015)
        XCTAssertEqual(robot.headingRad, 0.61, accuracy: 0.045)
        print("4K native GPS + robot tag Metal command: \((vision.lastCommandTime ?? 0) * 1000) ms")
    }

    private func videoRangeBuffer(from source: CVPixelBuffer) throws -> CVPixelBuffer {
        let width = CVPixelBufferGetWidth(source)
        let height = CVPixelBufferGetHeight(source)
        let attrs: [CFString: Any] = [
            kCVPixelBufferIOSurfacePropertiesKey: [:] as [String: Any],
            kCVPixelBufferMetalCompatibilityKey: true,
        ]
        var output: CVPixelBuffer?
        XCTAssertEqual(CVPixelBufferCreate(
            nil, width, height, kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange, attrs as CFDictionary, &output
        ), kCVReturnSuccess)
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
                dst[y * dstStride + x] = UInt8(16 + luma * 219 / 255)
            }
        }
        let chroma = try XCTUnwrap(CVPixelBufferGetBaseAddressOfPlane(native, 1))
        memset(chroma, 128, CVPixelBufferGetBytesPerRowOfPlane(native, 1) * height / 2)
        return native
    }

    private func paintTag(in frame: CVPixelBuffer, map: FieldLandmarkMap, camera: GpsPoseEstimate,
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
            for (index, cell) in map.apriltag.bitCells.enumerated() where code & (1 << (35 - index)) != 0 {
                fill(Int(cell[0]), Int(cell[1]), size: 1, gray: 1)
            }
        }
    }
}
