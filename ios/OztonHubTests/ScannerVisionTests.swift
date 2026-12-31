import CoreMedia
import CoreVideo
import ImageIO
import Metal
import XCTest
@testable import OztonHub

final class ScannerVisionTests: XCTestCase {
    private let intrinsics = CameraIntrinsics(
        fx: 2400, fy: 2400, cx: 1919.5, cy: 1079.5, width: 3840, height: 2160, source: .captureDevice
    )
    private let fullHD = CameraIntrinsics(
        fx: 1200, fy: 1200, cx: 959.5, cy: 539.5, width: 1920, height: 1080, source: .captureDevice
    )
    private let cameraY = Double(GPSField.portable.innerWallM) - 2400 * Double(GPSField.portable.rowHeightM) / 21
    private let mount = ChassisTagMount(
        id: 204, sizeM: 0.08, heightM: 0.4, rightM: 0, forwardM: 0, topYawRad: 0, sideMount: true
    )
    private let processor = CameraFrameProcessor()
    private let session = UUID()

    private var locked: FieldVisionMode { lockedMode(intrinsics) }

    private func lockedMode(_ intrinsics: CameraIntrinsics) -> FieldVisionMode {
        let pose = GpsPoseEstimate(
            xM: 0, yM: cameraY, zM: 0.9, headingRad: 0, reprojectionRMSEPx: 0.5,
            inlierRatio: 1, pointCount: 8, stripIDs: [4], intrinsicsSource: intrinsics.source,
            forwardVector: SIMD3(0, 1, 0), upVector: SIMD3(0, 0, 1),
            intrinsics: intrinsics, fieldMap: GPSField.portable.identity
        )
        return .lockedTagTracking(
            calibrationID: session, pose: pose, fieldMap: GPSField.portable.identity,
            orientation: .up, intrinsics: intrinsics
        )
    }

    // A level camera looks along +Y at the north strip and a vertical 80 mm tag two meters away.
    private func image(
        blur: Int = 0, centers: [Int] = [1920], pitch: Int = 12, clutter: Bool = false,
        showStrip: Bool = true, tag: ChassisTagMount? = nil, skew: Bool = false
    ) throws -> CVPixelBuffer {
        var result: CVPixelBuffer?
        let attributes = [
            kCVPixelBufferMetalCompatibilityKey: true, kCVPixelBufferIOSurfacePropertiesKey: [:]
        ] as CFDictionary
        XCTAssertEqual(CVPixelBufferCreate(
            nil, 3840, 2160, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange, attributes, &result
        ), kCVReturnSuccess)
        let buffer = try XCTUnwrap(result)
        XCTAssertEqual(CVPixelBufferLockBaseAddress(buffer, []), kCVReturnSuccess)
        defer { CVPixelBufferUnlockBaseAddress(buffer, []) }
        let bytes = try XCTUnwrap(CVPixelBufferGetBaseAddressOfPlane(buffer, 0)).assumingMemoryBound(to: UInt8.self)
        let rowBytes = CVPixelBufferGetBytesPerRowOfPlane(buffer, 0)
        memset(bytes, 224, rowBytes * 2160)
        let field = GPSField.portable
        let strip = try XCTUnwrap(field.strips.last)
        let pattern = field.pattern
        let scale = intrinsics.fx / (Double(field.innerWallM) - cameraY)
        let seam = Int((1080 + (0.9 - Double(field.stripTopM - field.rowHeightM)) * scale).rounded())
        let height = Int((Double(field.rowHeightM) * scale).rounded())
        func boundary(_ column: Int) -> Int {
            let x = strip.startTopCornerM.x + Float(column) * field.columnWidth
            return Int((1920 + Double(x) * scale).rounded())
        }
        for column in 0..<field.columnsPerStrip where showStrip {
            let darkTop = pattern[(strip.phase + column) % pattern.count] == 1
            for row in -blur..<(height + blur) {
                let start = (seam + row - (darkTop ? height : 0)) * rowBytes + boundary(column)
                let darkSamples = min(height, row + blur + 1) - max(0, row - blur)
                let value = 224 - 192 * darkSamples / (2 * blur + 1)
                memset(bytes + start, Int32(value), boundary(column + 1) - boundary(column))
            }
        }
        // Short alternating edges mimic high-contrast clutter without a legal strip.
        for y in stride(from: 64, to: 1400, by: 64) where clutter {
            for x in stride(from: 64, to: 3712, by: 144) {
                for row in 0..<12 {
                    for bar in 0..<6 {
                        memset(bytes + (y + row) * rowBytes + x + bar * 16 + (row < 6 ? 0 : 8), 32, 8)
                    }
                }
            }
        }
        let white = Set((tag ?? mount).whiteCells)
        let edge = 8 * pitch
        for center in centers {
            for y in -blur..<(edge + blur) {
                for x in 0..<edge {
                    var sum = 0
                    for offset in -blur...blur {
                        let v = y + offset
                        let light = v < 0 || v >= edge
                            || white.contains(SIMD2(UInt32(x / pitch), UInt32(v / pitch)))
                        sum += light ? 224 : 32
                    }
                    let shift = skew ? y / 4 : 0
                    bytes[(1680 - edge / 2 + y) * rowBytes + center - edge / 2 + x + shift] = UInt8(sum / (2 * blur + 1))
                }
            }
        }
        return buffer
    }

    private func halfResolution(_ source: CVPixelBuffer) throws -> CVPixelBuffer {
        var result: CVPixelBuffer?
        let attributes = [
            kCVPixelBufferMetalCompatibilityKey: true, kCVPixelBufferIOSurfacePropertiesKey: [:]
        ] as CFDictionary
        let width = CVPixelBufferGetWidth(source) / 2
        let height = CVPixelBufferGetHeight(source) / 2
        XCTAssertEqual(CVPixelBufferCreate(
            nil, width, height, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange, attributes, &result
        ), kCVReturnSuccess)
        let buffer = try XCTUnwrap(result)
        XCTAssertEqual(CVPixelBufferLockBaseAddress(source, .readOnly), kCVReturnSuccess)
        defer { CVPixelBufferUnlockBaseAddress(source, .readOnly) }
        XCTAssertEqual(CVPixelBufferLockBaseAddress(buffer, []), kCVReturnSuccess)
        defer { CVPixelBufferUnlockBaseAddress(buffer, []) }
        let input = try XCTUnwrap(CVPixelBufferGetBaseAddressOfPlane(source, 0)).assumingMemoryBound(to: UInt8.self)
        let output = try XCTUnwrap(CVPixelBufferGetBaseAddressOfPlane(buffer, 0)).assumingMemoryBound(to: UInt8.self)
        let stride = CVPixelBufferGetBytesPerRowOfPlane(source, 0)
        let outputStride = CVPixelBufferGetBytesPerRowOfPlane(buffer, 0)
        // Preserve fractional strip heights. Rounding each 10.5-pixel row to
        // 11 independently changes the surveyed geometry by nearly 5 percent.
        for y in 0..<height {
            for x in 0..<width {
                let index = 2 * (y * stride + x)
                let top = Int(input[index]) + Int(input[index + 1])
                let bottom = Int(input[index + stride]) + Int(input[index + stride + 1])
                output[y * outputStride + x] = UInt8((top + bottom) / 4)
            }
        }
        return buffer
    }

    private func analyze(
        _ buffer: CVPixelBuffer, mode: FieldVisionMode, tags: Bool = true, time: Int64 = 1234,
        camera: CameraIntrinsics? = nil
    ) throws -> LiveCameraFrame {
        try XCTSkipUnless(MTLCreateSystemDefaultDevice() != nil)
        let frame = try XCTUnwrap(processor.process(
            buffer, orientation: .up, intrinsics: camera ?? intrinsics, detectRobotTags: tags,
            collectDiagnostics: true, robotTagMount: mount, robotTagSessionID: session,
            exposureUnixUs: time, visionMode: mode
        ))
        XCTAssertNotEqual(frame.analysis.status, .metalUnavailable)
        return frame
    }

    func testExposureClockRecoversAfterClockChangesWithoutRetimingOldFrames() {
        var clock = CameraExposureClock()
        func timestamp(_ exposure: Int64, host: Int64, wall: Double) -> Int64? {
            clock.unixMicroseconds(
                for: CMTime(value: exposure, timescale: 1000),
                hostNow: CMTime(value: host, timescale: 1000),
                wallNow: Date(timeIntervalSince1970: wall)
            )
        }
        XCTAssertEqual(timestamp(950, host: 1000, wall: 100), 99_950_000)
        XCTAssertEqual(timestamp(1050, host: 1100, wall: 100.101), 100_050_000)
        XCTAssertNil(timestamp(1050, host: 1100, wall: 102))
        XCTAssertNil(timestamp(1100, host: 1800, wall: 102.7))
        XCTAssertEqual(timestamp(1750, host: 1800, wall: 102.7), 102_650_000)
        XCTAssertNil(timestamp(1850, host: 1900, wall: 102.5))
        XCTAssertEqual(timestamp(2150, host: 2200, wall: 102.8), 102_750_000)
    }

    func testAutomaticAndManualCapture() throws {
        let automatic = try XCTUnwrap(CameraCapturePreference(storageKey: "auto"))
        XCTAssertEqual(automatic, .automatic)
        let modes = CameraCaptureMode.preferredOrder
        let ordered = try automatic.orderedModes(from: modes)
        XCTAssertEqual(ordered.first, .fhd1080p60)
        XCTAssertTrue(ordered.allSatisfy { $0.fps <= 60 })
        XCTAssertEqual(try automatic.orderedModes(from: [.uhd4K30, .fhd1080p30]).first, .fhd1080p30)
        XCTAssertThrowsError(try automatic.orderedModes(from: []))
        for mode in modes {
            let manual = try XCTUnwrap(CameraCapturePreference(storageKey: mode.storageKey))
            XCTAssertEqual(try manual.orderedModes(from: modes), [mode])
            XCTAssertThrowsError(try manual.orderedModes(from: modes.filter { $0 != mode }))
        }
    }

    func testAutomaticResolutionAndQuarterTurns() throws {
        try XCTSkipUnless(MTLCreateSystemDefaultDevice() != nil)
        let camera = fullHD
        let buffer = try halfResolution(image())
        let tripod = try XCTUnwrap(processor.process(
            buffer, orientation: .up, intrinsics: camera, detectRobotTags: true,
            robotTagMount: mount, robotTagSessionID: session, exposureUnixUs: 1000, visionMode: lockedMode(camera)
        ))
        XCTAssertEqual(tripod.robotReference?.tagID, mount.id)
        for orientation in [CGImagePropertyOrientation.up, .right, .down, .left] {
            let frame = try XCTUnwrap(processor.process(
                buffer, orientation: orientation, intrinsics: camera.oriented(orientation), detectRobotTags: true,
                robotTagMount: mount, robotTagSessionID: session, exposureUnixUs: 2000
            ))
            XCTAssertEqual(frame.analysis.pose?.stripIDs, [4], "\(orientation)")
            XCTAssertEqual(frame.analysis.outlines.filter { $0.kind == .robotTag }.map(\.id), [mount.id])
            XCTAssertEqual(frame.robotReference?.tagID, mount.id, "\(orientation), pose \(String(describing: frame.analysis.pose))")
        }
    }

    func testObliqueContourAndTagCellOrder() throws {
        let cells = RobotTagFamily.bitCells
        XCTAssertEqual(cells.count, 36)
        for (index, cell) in cells.enumerated() {
            XCTAssertEqual(cells[(index + 9) % cells.count], SIMD2(7 - cell.y, cell.x))
        }
        let frame = try analyze(image(showStrip: false, skew: true), mode: locked)
        XCTAssertEqual(frame.analysis.outlines.map(\.id), [mount.id])
    }

    func testBlurredTag() throws {
        for blur in [0, 3, 4, 5] {
            let buffer = try image(blur: blur)
            let moving = try analyze(buffer, mode: .gps)
            XCTAssertEqual(moving.analysis.pose?.stripIDs, [4], "Radius \(blur)")
            XCTAssertEqual(moving.robotReference?.tagID, mount.id, "Radius \(blur)")
            let frame = try analyze(buffer, mode: locked)
            let reference = try XCTUnwrap(frame.robotReference, "Vertical blur radius \(blur)")
            XCTAssertEqual(reference.tagID, mount.id)
            XCTAssertEqual(reference.xM, 0, accuracy: 0.002)
            XCTAssertEqual(reference.yM, cameraY + 2, accuracy: 0.002)
            XCTAssertEqual(reference.headingRad, 0, accuracy: 0.002)
            XCTAssertNil(frame.analysis.diagnostics)
        }
    }

    func testWideMotionBlurReacquiresAtNewLocationWithCurrentExposure() throws {
        let initial = try analyze(image(centers: [1700]), mode: locked, time: 100_000)
        XCTAssertLessThan(try XCTUnwrap(initial.robotReference).xM, 0)
        let missing = try analyze(image(centers: [], clutter: true), mode: locked, time: 300_000)
        XCTAssertNil(missing.robotReference)
        let blurred = try analyze(
            image(blur: 6, centers: [2160], clutter: true, showStrip: false), mode: locked, time: 800_000
        )
        let reacquired = try XCTUnwrap(blurred.robotReference)
        XCTAssertEqual(reacquired.captureUnixUs, 800_000)
        XCTAssertEqual(reacquired.xM, 0.2, accuracy: 0.01)
        XCTAssertEqual(reacquired.yM, cameraY + 2, accuracy: 0.01)
        let duplicate = try analyze(image(blur: 6, centers: [1700, 2160]), mode: locked, time: 950_000)
        XCTAssertNil(duplicate.robotReference)
    }

    func testMissDuplicateAndReacquisition() throws {
        let marker = try image(blur: 4)
        XCTAssertNotNil(try analyze(marker, mode: locked).robotReference)
        for centers in [[], [1700, 2150]] {
            let frame = try analyze(image(blur: 4, centers: centers), mode: locked)
            XCTAssertTrue(frame.analysis.outlines.isEmpty)
            XCTAssertNil(frame.robotReference)
        }
        let other = ChassisTagMount(id: 255, sizeM: 0.08, heightM: 0.4, rightM: 0, forwardM: 0, topYawRad: 0)
        let small = try analyze(image(pitch: 3, tag: other), mode: locked)
        XCTAssertEqual(small.analysis.outlines.map(\.id), [other.id])
        XCTAssertNil(small.robotReference)
        let missingGPS = try analyze(image(showStrip: false), mode: .gps)
        XCTAssertEqual(missingGPS.analysis.outlines.map(\.id), [mount.id])
        XCTAssertNil(missingGPS.analysis.pose)
        XCTAssertNil(missingGPS.robotReference)
        XCTAssertEqual(try analyze(marker, mode: locked, time: 50_000).robotReference?.captureUnixUs, 50_000)
    }

    func testRotatedExposureUsesUprightIntrinsicsAndRejectsOldLock() throws {
        try XCTSkipUnless(MTLCreateSystemDefaultDevice() != nil)
        let buffer = try image(blur: 3)
        let oriented = intrinsics.oriented(.right)
        let frame = try XCTUnwrap(processor.process(
            buffer, orientation: .right, intrinsics: oriented, detectRobotTags: true,
            robotTagMount: mount, robotTagSessionID: session, exposureUnixUs: 1000
        ))
        XCTAssertEqual(frame.analysis.pose?.intrinsics, oriented)
        XCTAssertEqual(frame.robotReference?.tagID, mount.id)
        let stale = try XCTUnwrap(processor.process(
            buffer, orientation: .right, intrinsics: oriented, detectRobotTags: true,
            robotTagMount: mount, robotTagSessionID: session, exposureUnixUs: 2000, visionMode: locked
        ))
        XCTAssertEqual(stale.analysis.status, .noCalibration)
        XCTAssertNil(stale.robotReference)
    }

    func testScannerThroughput() throws {
        for (scene, buffer) in [("clean", try image()), ("clutter", try image(clutter: true)), ("blur", try image(blur: 4))] {
            for (input, camera) in [(buffer, intrinsics), (try halfResolution(buffer), fullHD)] {
                let modes = [("gps", FieldVisionMode.gps, false), ("tripod", lockedMode(camera), true), ("both", .gps, true)]
                for (name, mode, tags) in modes {
                    let warm = try analyze(input, mode: mode, tags: tags, camera: camera)
                    var samples = [Double]()
                    for i in 1...15 {
                        let time = Int64(i * 8333)
                        let frame = try analyze(input, mode: mode, tags: tags, time: time, camera: camera)
                        samples.append(frame.metrics.totalTimeMs)
                        XCTAssertEqual(frame.analysis.pose?.stripIDs, [4])
                        XCTAssertEqual(frame.analysis.pose?.intrinsics, camera)
                        XCTAssertEqual(frame.robotReference?.tagID, tags ? mount.id : nil)
                        XCTAssertEqual(frame.robotReference?.captureUnixUs, tags ? time : nil)
                        if let reference = frame.robotReference {
                            XCTAssertEqual(reference.xM, 0, accuracy: 0.02)
                            XCTAssertEqual(reference.yM, cameraY + 2, accuracy: 0.02)
                            XCTAssertEqual(reference.headingRad, 0, accuracy: 0.02)
                        }
                    }
                    samples.sort()
                    print("scanner \(scene) \(name) width=\(camera.width) tiles=\(warm.analysis.diagnostics?.activeTiles ?? 0) "
                        + "median_ms=\(samples[7]) max_ms=\(samples[14])")
                }
            }
        }
    }

    func testDiagnosticWindowSeparatesCadenceFromValidReferences() throws {
        let profile = CameraCaptureProfile(width: 1920, height: 1080, fps: 119.88, pixelFormat: 0, requestedFPS: 120)
        XCTAssertTrue(CameraCaptureMode.fhd1080p120.matches(profile))
        let start = ContinuousClock.now
        var window = ScannerDiagnosticWindow()
        for i in 0...500 {
            let delivery = CameraDeliveryMetrics(
                profile: profile, deliveredFPS: 118, droppedFrames: i / 50, skippedFrames: i * 90 / 500
            )
            let messages = window.observe(
                mode: .tripod, fieldFix: true, seesTag: i.isMultiple(of: 2), robotFix: i.isMultiple(of: 4),
                delivery: delivery, frameGPUTimeMs: 4, analysisMs: 6, exposureAgeMs: i > 475 ? 50 : 12,
                at: start + .milliseconds(i * 10)
            )
            if i < 500 {
                XCTAssertTrue(messages.isEmpty)
                continue
            }
            XCTAssertTrue(messages.allSatisfy { $0.count <= 256 })
            let summary = messages.joined(separator: " ")
            for field in ["requested_fps=120", "target_fps=119.9", "capture_fps=118.0",
                          "analyzed_fps=100.0", "gps_fps=0.0",
                          "tag_fps=50.0", "robot_fps=25.0", "analysis_mean_ms=6.00", "exposure_age_p95_ms=12.00",
                          "capture_drops=10", "analysis_skips=90"] {
                XCTAssertTrue(summary.contains(field), summary)
            }
        }
    }
}
