import CoreGraphics
import Foundation
import simd
import XCTest
@testable import OztonFieldCompanion

final class GpsPoseSolverTests: XCTestCase {
    private struct SyntheticCamera {
        let position: SIMD3<Double>
        let lookAt: SIMD3<Double>
        let intrinsics: CameraIntrinsics

        var rotationWorldToCam: simd_double3x3 {
            let zCam = simd_normalize(lookAt - position)
            let worldUp = SIMD3<Double>(0, 0, 1)
            let xCam = simd_normalize(simd_cross(zCam, worldUp))
            let yCam = simd_cross(zCam, xCam)
            return simd_double3x3(rows: [xCam, yCam, zCam])
        }

        var tvec: SIMD3<Double> {
            -(rotationWorldToCam * position)
        }

        var expectedHeadingRad: Double {
            GpsFieldGeometry.headingRad(fromForwardVector: simd_normalize(lookAt - position))!
        }

        func project(_ worldPoint: SIMD3<Double>) -> CGPoint? {
            let pc = rotationWorldToCam * worldPoint + tvec
            return intrinsics.project(cameraPoint: pc)
        }
    }

    func testSolvesMultiWallCornerPoseWithKnownIntrinsics() {
        let intrinsics = CameraIntrinsics(
            fx: 1050,
            fy: 1050,
            cx: 640,
            cy: 360,
            width: 1280,
            height: 720,
            source: .synthetic
        )
        // Camera in opposite quadrant from strip #1 (+X) and strip #2 (-Y) corner.
        let camera = SyntheticCamera(
            position: SIMD3(-1.35, 1.45, 0.95),
            lookAt: SIMD3(1.5, -1.5, 0.26),
            intrinsics: intrinsics
        )

        var correspondences = [StripCorrespondence]()
        for stripID in [1, 2] {
            let strip = GpsFieldGeometry.strip(id: stripID)!
            for col in stride(from: 10, through: 90, by: 4) {
                for edge in GpsFieldGeometry.RowEdge.allCases {
                    let wp = strip.fieldPoint(columnPosition: Double(col), zM: edge.zM)
                    if let px = camera.project(wp) {
                        correspondences.append(
                            StripCorrespondence(
                                imagePoint: px,
                                fieldPoint: wp,
                                stripID: stripID,
                                columnPosition: Double(col),
                                rowEdge: edge
                            )
                        )
                    }
                }
            }
        }

        let outcome = GpsPoseSolver.solve(correspondences: correspondences, intrinsics: intrinsics)
        guard case .solved(let estimate) = outcome else {
            return XCTFail("Expected solved multi-wall pose, got \(outcome)")
        }
        XCTAssertTrue(estimate.isMultiWall)
        XCTAssertEqual(estimate.xM, camera.position.x, accuracy: 0.015)
        XCTAssertEqual(estimate.yM, camera.position.y, accuracy: 0.015)
        XCTAssertEqual(estimate.zM, camera.position.z, accuracy: 0.015)
        XCTAssertEqual(angleDiff(estimate.headingRad, camera.expectedHeadingRad), 0, accuracy: 0.02)
        XCTAssertLessThan(estimate.reprojectionRMSEPx, 0.25)

        // Verify normalized projection basis and upright JPEG intrinsics mapping.
        let projection = try! XCTUnwrap(estimate.makeProjection(frameSequence: 42, jpegWidth: 640, jpegHeight: 360))
        XCTAssertTrue(projection.isValid)
        XCTAssertEqual(projection.frameSequence, 42)
        XCTAssertEqual(projection.heightM, camera.position.z, accuracy: 0.015)
        XCTAssertEqual(projection.fx, 1050.0 / 1280.0, accuracy: 1e-6)
        XCTAssertEqual(projection.fy, 1050.0 / 720.0, accuracy: 1e-6)
        XCTAssertEqual(projection.cx, 0.5, accuracy: 1e-6)
        XCTAssertEqual(projection.cy, 0.5, accuracy: 1e-6)

        let expectedForward = simd_normalize(camera.lookAt - camera.position)
        let rWorldToCam = camera.rotationWorldToCam
        let expectedUp = simd_normalize(rWorldToCam.transpose * SIMD3<Double>(0, -1, 0))
        let solvedFwd = SIMD3<Double>(projection.forward[0], projection.forward[1], projection.forward[2])
        let solvedUp = SIMD3<Double>(projection.up[0], projection.up[1], projection.up[2])
        XCTAssertEqual(simd_dot(solvedFwd, expectedForward), 1.0, accuracy: 0.002)
        XCTAssertEqual(simd_dot(solvedUp, expectedUp), 1.0, accuracy: 0.002)
        XCTAssertEqual(simd_dot(solvedFwd, solvedUp), 0.0, accuracy: 1e-6)

        // Mismatched JPEG aspect ratio (e.g. unexpected crop) must omit projection.
        XCTAssertNil(estimate.makeProjection(frameSequence: 42, jpegWidth: 640, jpegHeight: 640))
    }

    func testAsymmetricOffCenterIntrinsicsRotateExactlyOnce() throws {
        // Asymmetric off-center K matching a 1280x720 landscape raw sensor buffer.
        let rawMatrix = simd_float3x3(
            columns: (
                SIMD3<Float>(920, 0, 0),
                SIMD3<Float>(0, 1140, 0),
                SIMD3<Float>(540, 410, 1)
            )
        )
        let (orientation, resolved) = CameraCaptureService.resolveCaptureIntrinsics(
            rawMatrix: rawMatrix,
            rawWidth: 1280,
            rawHeight: 720,
            appliedRotationAngle: 0
        )
        XCTAssertEqual(orientation, .right)
        let k = try XCTUnwrap(resolved)
        XCTAssertEqual(k.width, 720)
        XCTAssertEqual(k.height, 1280)
        XCTAssertEqual(k.fx, 1140, accuracy: 1e-4)
        XCTAssertEqual(k.fy, 920, accuracy: 1e-4)
        XCTAssertEqual(k.cx, 719 - 410, accuracy: 1e-4)
        XCTAssertEqual(k.cy, 540, accuracy: 1e-4)

        // Hardware-rotated frame (angle 90) must keep .up and NOT rotate K a second time.
        let (hwOrientation, hwResolved) = CameraCaptureService.resolveCaptureIntrinsics(
            rawMatrix: rawMatrix,
            rawWidth: 720,
            rawHeight: 1280,
            appliedRotationAngle: 90
        )
        XCTAssertEqual(hwOrientation, .up)
        let hwK = try XCTUnwrap(hwResolved)
        XCTAssertEqual(hwK.fx, 920, accuracy: 1e-4)
        XCTAssertEqual(hwK.fy, 1140, accuracy: 1e-4)
    }

    func testSolvesSingleWallPoseFromSyntheticCorrespondences() {
        let intrinsics = CameraIntrinsics(
            fx: 950,
            fy: 950,
            cx: 640,
            cy: 360,
            width: 1280,
            height: 720,
            source: .synthetic
        )
        let camera = SyntheticCamera(
            position: SIMD3(0.2, 0.1, 0.65),
            lookAt: SIMD3(0.0, 1.78, 0.26),
            intrinsics: intrinsics
        )
        let strip = GpsFieldGeometry.strip(id: 4)!
        var correspondences = [StripCorrespondence]()
        for col in stride(from: 20, through: 108, by: 4) {
            for edge in GpsFieldGeometry.RowEdge.allCases {
                let wp = strip.fieldPoint(columnPosition: Double(col), zM: edge.zM)
                if let px = camera.project(wp) {
                    correspondences.append(
                        StripCorrespondence(
                            imagePoint: px,
                            fieldPoint: wp,
                            stripID: 4,
                            columnPosition: Double(col),
                            rowEdge: edge
                        )
                    )
                }
            }
        }

        let outcome = GpsPoseSolver.solve(correspondences: correspondences, intrinsics: intrinsics)
        guard case .solved(let estimate) = outcome else {
            return XCTFail("Expected solved single-wall pose, got \(outcome)")
        }
        XCTAssertFalse(estimate.isMultiWall)
        XCTAssertEqual(estimate.xM, camera.position.x, accuracy: 0.04)
        XCTAssertEqual(estimate.yM, camera.position.y, accuracy: 0.04)
        XCTAssertEqual(estimate.zM, camera.position.z, accuracy: 0.04)
        XCTAssertEqual(angleDiff(estimate.headingRad, camera.expectedHeadingRad), 0, accuracy: 0.03)
    }

    func testEndToEndSyntheticRenderedStripDetectionAndPose() throws {
        let width = 1280
        let height = 720
        let intrinsics = CameraIntrinsics(
            fx: 1000,
            fy: 1000,
            cx: Double(width) / 2.0,
            cy: Double(height) / 2.0,
            width: width,
            height: height,
            source: .synthetic
        )
        let camera = SyntheticCamera(
            position: SIMD3(-0.35, -0.2, 0.72),
            lookAt: SIMD3(0.0, 1.78, 0.26),
            intrinsics: intrinsics
        )
        let gray = try renderSyntheticStripImage(
            width: width,
            height: height,
            camera: camera,
            stripIDs: [4],
            columnRange: 20..<95
        )
        let outcome = OpticalLocalizer.localize(image: gray, intrinsics: intrinsics)
        guard case .localized(let pose, let strips) = outcome else {
            return XCTFail("Expected end-to-end synthetic localization, got \(outcome)")
        }
        XCTAssertEqual(strips.first?.match.stripID, 4)
        XCTAssertEqual(pose.xM, camera.position.x, accuracy: 0.08)
        XCTAssertEqual(pose.yM, camera.position.y, accuracy: 0.08)
        XCTAssertEqual(angleDiff(pose.headingRad, camera.expectedHeadingRad), 0, accuracy: 0.05)
    }

    func testRejectsCorruptedCorrespondencesAndMissingIntrinsics() {
        let intrinsics = CameraIntrinsics(
            fx: 1000,
            fy: 1000,
            cx: 640,
            cy: 360,
            width: 1280,
            height: 720,
            source: .synthetic
        )
        let strip = GpsFieldGeometry.strip(id: 1)!
        var bad = [StripCorrespondence]()
        for col in stride(from: 10, through: 50, by: 5) {
            bad.append(
                StripCorrespondence(
                    imagePoint: CGPoint(x: Double(col * 12), y: Double((col * 37) % 500)),
                    fieldPoint: strip.fieldPoint(columnPosition: Double(col), zM: GpsFieldGeometry.stripTopZM),
                    stripID: 1,
                    columnPosition: Double(col),
                    rowEdge: .top
                )
            )
            bad.append(
                StripCorrespondence(
                    imagePoint: CGPoint(x: Double(col * 12), y: Double((col * 53) % 500)),
                    fieldPoint: strip.fieldPoint(columnPosition: Double(col), zM: GpsFieldGeometry.stripBottomZM),
                    stripID: 1,
                    columnPosition: Double(col),
                    rowEdge: .bottom
                )
            )
        }
        if case .rejected = GpsPoseSolver.solve(correspondences: bad, intrinsics: intrinsics) {
            // Expected
        } else {
            XCTFail("Expected solver to reject scrambled correspondences.")
        }

        let invalidIntrinsics = CameraIntrinsics(
            fx: 0,
            fy: 1000,
            cx: 640,
            cy: 360,
            width: 1280,
            height: 720,
            source: .manual
        )
        if case .rejected = GpsPoseSolver.solve(correspondences: bad, intrinsics: invalidIntrinsics) {
            // Expected
        } else {
            XCTFail("Expected solver to reject invalid intrinsics.")
        }
    }

    func testCameraIntrinsicsTransforms() {
        let base = CameraIntrinsics(fx: 1000, fy: 1020, cx: 640, cy: 360, width: 1280, height: 720, source: .captureDevice)
        let rot = base.rotatedClockwise90()
        XCTAssertEqual(rot.width, 720)
        XCTAssertEqual(rot.height, 1280)
        XCTAssertEqual(rot.fx, 1020, accuracy: 1e-9)
        XCTAssertEqual(rot.fy, 1000, accuracy: 1e-9)
        XCTAssertEqual(rot.cx, 719 - 360, accuracy: 1e-9)
        XCTAssertEqual(rot.cy, 640, accuracy: 1e-9)

        let scaled = base.scaled(toWidth: 640, height: 360)
        XCTAssertEqual(scaled.fx, 500, accuracy: 1e-9)
        XCTAssertEqual(scaled.fy, 510, accuracy: 1e-9)
        XCTAssertEqual(scaled.cx, 320, accuracy: 1e-9)
        XCTAssertEqual(scaled.cy, 180, accuracy: 1e-9)
    }

    // MARK: - Synthetic Renderer

    private func renderSyntheticStripImage(
        width: Int,
        height: Int,
        camera: SyntheticCamera,
        stripIDs: [Int],
        columnRange: Range<Int>
    ) throws -> GrayscaleImage {
        var pixels = [UInt8](repeating: 225, count: width * height)
        let colorSpace = CGColorSpaceCreateDeviceGray()
        let context = try XCTUnwrap(
            CGContext(
                data: &pixels,
                width: width,
                height: height,
                bitsPerComponent: 8,
                bytesPerRow: width,
                space: colorSpace,
                bitmapInfo: CGImageAlphaInfo.none.rawValue
            )
        )
        // Flip to top-left origin so drawing matches pixel array coordinates.
        context.translateBy(x: 0, y: CGFloat(height))
        context.scaleBy(x: 1, y: -1)
        context.setFillColor(gray: 0.90, alpha: 1.0)
        context.fill(CGRect(x: 0, y: 0, width: width, height: height))

        for stripID in stripIDs {
            let strip = GpsFieldGeometry.strip(id: stripID)!
            for col in columnRange {
                let darkTop = strip.isDarkTop(column: col)
                drawQuad(
                    context: context,
                    camera: camera,
                    points: [
                        strip.fieldPoint(columnPosition: Double(col), zM: GpsFieldGeometry.stripTopZM),
                        strip.fieldPoint(columnPosition: Double(col + 1), zM: GpsFieldGeometry.stripTopZM),
                        strip.fieldPoint(columnPosition: Double(col + 1), zM: GpsFieldGeometry.stripMidZM),
                        strip.fieldPoint(columnPosition: Double(col), zM: GpsFieldGeometry.stripMidZM),
                    ],
                    gray: darkTop ? 0.08 : 0.95
                )
                drawQuad(
                    context: context,
                    camera: camera,
                    points: [
                        strip.fieldPoint(columnPosition: Double(col), zM: GpsFieldGeometry.stripMidZM),
                        strip.fieldPoint(columnPosition: Double(col + 1), zM: GpsFieldGeometry.stripMidZM),
                        strip.fieldPoint(columnPosition: Double(col + 1), zM: GpsFieldGeometry.stripBottomZM),
                        strip.fieldPoint(columnPosition: Double(col), zM: GpsFieldGeometry.stripBottomZM),
                    ],
                    gray: darkTop ? 0.95 : 0.08
                )
            }
        }
        return GrayscaleImage(width: width, height: height, pixels: pixels)
    }

    private func drawQuad(
        context: CGContext,
        camera: SyntheticCamera,
        points: [SIMD3<Double>],
        gray: CGFloat
    ) {
        let projected = points.compactMap { camera.project($0) }
        guard projected.count == 4 else { return }
        context.setFillColor(gray: gray, alpha: 1.0)
        context.beginPath()
        context.move(to: projected[0])
        for pt in projected.dropFirst() { context.addLine(to: pt) }
        context.closePath()
        context.fillPath()
    }

    private func angleDiff(_ a: Double, _ b: Double) -> Double {
        let d = (a - b).truncatingRemainder(dividingBy: 2.0 * .pi)
        if d > .pi { return d - 2.0 * .pi }
        if d < -.pi { return d + 2.0 * .pi }
        return d
    }
}
