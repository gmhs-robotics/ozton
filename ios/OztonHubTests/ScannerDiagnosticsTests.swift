import CoreGraphics
import CoreVideo
import ImageIO
import Metal
import XCTest
@testable import OztonHub

final class ScannerDiagnosticsTests: XCTestCase {
    func testOverlaySurvivesBetweenResultsAtLive4KAnalysisCadence() {
        let capture = Date(timeIntervalSince1970: 1_000)
        let strip = FieldOutline(kind: .gps, id: 1, corners: [])
        let metrics = ScannerMetrics(
            gpuTimeMs: 80, commandTimeMs: 80, totalTimeMs: 82, analyzedFPS: 11.4,
            droppedFrames: 0, frameWidth: 3840, frameHeight: 2160,
            orientation: .up, intrinsics: nil, capturedAt: capture
        )
        let frame = LiveCameraFrame(
            id: 1, capturedAt: capture, captureUnixUs: 1,
            analysis: FieldAnalysis(outlines: [strip], pose: nil, status: .noSupport),
            metrics: metrics, jpeg: nil
        )
        var overlay = ScannerOverlayState(orientation: .up)
        overlay.observe(frame, presentedAt: capture.addingTimeInterval(0.082))

        // At 11.4 analyses per second, one result can be missed in the next 175 ms.
        XCTAssertEqual(overlay.snapshot(at: capture.addingTimeInterval(0.256))?.outlines, [strip])
        XCTAssertNil(overlay.snapshot(at: capture.addingTimeInterval(0.259)))

        overlay.observe(frame, presentedAt: capture.addingTimeInterval(0.49))
        XCTAssertNil(overlay.snapshot(at: capture.addingTimeInterval(0.501)))
    }

    func testOverlayHoldsBriefLossAndClearsOnFormatChange() throws {
        let t = Date(timeIntervalSince1970: 1_000)
        let strip = FieldOutline(kind: .gps, id: 1, corners: [])
        let tag = FieldOutline(kind: .robotTag, id: 200, corners: [])
        let fix = GpsPoseEstimate(
            xM: 0.1, yM: 0.2, zM: 0.9, headingRad: 0.45,
            reprojectionRMSEPx: 0.2, inlierRatio: 1, pointCount: 12,
            stripIDs: [1], intrinsicsSource: .captureDevice,
            fieldMap: FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
        )
        func frame(
            width: Int, outlines: [FieldOutline], at offset: Double, pose: GpsPoseEstimate? = nil
        ) -> LiveCameraFrame {
            let date = t.addingTimeInterval(offset)
            let metrics = ScannerMetrics(
                gpuTimeMs: 0, commandTimeMs: 0, totalTimeMs: 0, analyzedFPS: 30,
                droppedFrames: 0, frameWidth: width, frameHeight: 1080,
                orientation: .up, intrinsics: nil, capturedAt: date
            )
            return LiveCameraFrame(
                id: 1, capturedAt: date, captureUnixUs: 1,
                analysis: FieldAnalysis(outlines: outlines, pose: pose, status: pose == nil ? .noSupport : .localized),
                metrics: metrics, jpeg: nil
            )
        }
        var overlay = ScannerOverlayState(orientation: .up)
        func observe(_ frame: LiveCameraFrame) {
            overlay.observe(frame, presentedAt: frame.capturedAt)
        }
        observe(frame(width: 1920, outlines: [strip], at: 0, pose: fix))
        let missed = frame(width: 1920, outlines: [], at: 0.033)
        observe(missed)
        XCTAssertEqual(overlay.snapshot(at: missed.capturedAt)?.outlines, [strip])
        XCTAssertEqual(overlay.snapshot(at: missed.capturedAt)?.pose?.headingRad, fix.headingRad)
        XCTAssertTrue(missed.analysis.outlines.isEmpty)
        XCTAssertNil(missed.analysis.pose)
        XCTAssertNil(overlay.snapshot(at: t.addingTimeInterval(0.101)))
        observe(frame(width: 1920, outlines: [strip], at: 0.2, pose: fix))
        observe(frame(width: 1280, outlines: [], at: 0.21))
        XCTAssertNil(overlay.snapshot(at: t.addingTimeInterval(0.21)))

        observe(frame(width: 1920, outlines: [strip, tag], at: 0.3))
        observe(frame(width: 1920, outlines: [strip], at: 0.38))
        XCTAssertEqual(overlay.snapshot(at: t.addingTimeInterval(0.38))?.outlines, [strip, tag])
        XCTAssertEqual(overlay.snapshot(at: t.addingTimeInterval(0.41))?.outlines, [strip])
        observe(frame(width: 1920, outlines: [tag], at: 0.44))
        XCTAssertEqual(overlay.snapshot(at: t.addingTimeInterval(0.44))?.outlines, [strip, tag])
        XCTAssertEqual(overlay.snapshot(at: t.addingTimeInterval(0.49))?.outlines, [tag])
    }

    func testScannerSummaryTracksFixLossesAndCounterDeltasAcrossWindows() throws {
        let start = ContinuousClock.now
        let profile = CameraCaptureProfile(width: 3840, height: 2160, fps: 120, pixelFormat: 0)
        var window = ScannerDiagnosticWindow()
        func observe(
            _ second: Int64, field: Bool, rawField: Bool = true, tag: Bool, robot: Bool,
            drops: Int, skips: Int, fps: Double?
        ) -> String? {
            window.observe(
                fieldFix: field, rawFieldFix: rawField, seesTag: tag, robotFix: robot,
                delivery: CameraDeliveryMetrics(
                    profile: profile, deliveredFPS: fps, droppedFrames: drops, skippedFrames: skips
                ),
                frameGPUTimeMs: Double(second * 2),
                thermalState: { .fair },
                at: start + .seconds(second)
            )
        }

        XCTAssertNil(observe(0, field: true, tag: true, robot: true, drops: 5, skips: 25, fps: nil))
        XCTAssertNil(observe(1, field: false, tag: true, robot: false, drops: 5, skips: 80, fps: 119.5))
        let first = try XCTUnwrap(observe(
            5, field: true, tag: true, robot: true, drops: 7, skips: 400, fps: 119.5
        ))
        XCTAssertEqual(
            first,
            "window_s=5.0 capture_fps=119.5 analyzed=3 field_fixes=2 field_fix_losses=1 "
                + "tag_frames=3 robot_fixes=2 robot_fix_losses=1 capture_drops=2 analysis_skips=375"
                + " field_fixes_rejected=1 gpu_mean_ms=6.00 thermal_state=fair"
        )

        let second = try XCTUnwrap(observe(
            10, field: true, tag: false, robot: false, drops: 7, skips: 705, fps: nil
        ))
        XCTAssertEqual(
            second,
            "window_s=5.0 capture_fps=unavailable analyzed=1 field_fixes=1 field_fix_losses=0 "
                + "tag_frames=0 robot_fixes=0 robot_fix_losses=1 capture_drops=0 analysis_skips=305"
                + " field_fixes_rejected=0 gpu_mean_ms=20.00 thermal_state=fair"
        )
        XCTAssertEqual(CameraDiagnosticEvent(level: .info, component: .scanner, message: second).message, second)
    }

    func testCaptureCadenceReportsTransitionsAndRecoversWithoutDowngrade() {
        var cadence = CameraCadence()
        var updates: [CameraCadenceUpdate] = []
        for i in 0...360 {
            if let update = cadence.record(pts: Double(i) / 120, accepted: i % 4 == 0,
                                           calibrated: true, targetFPS: 120) {
                updates.append(update)
            }
        }
        XCTAssertTrue(updates.isEmpty)
        XCTAssertEqual(cadence.fps, 120)
        XCTAssertEqual(cadence.analyzedFPS, 30)
        for i in 361...852 {
            if let update = cadence.record(pts: Double(i) / 120, accepted: i % 8 == 0,
                                           calibrated: true, targetFPS: 120) {
                updates.append(update)
            }
        }
        XCTAssertEqual(updates, [CameraCadenceUpdate(issue: .analysisCadence)])
        XCTAssertEqual(cadence.activeIssue, .analysisCadence)
        for i in 853...1200 {
            if let update = cadence.record(pts: Double(i) / 120, accepted: i % 4 == 0,
                                           calibrated: true, targetFPS: 120) {
                updates.append(update)
            }
        }
        XCTAssertEqual(updates, [
            CameraCadenceUpdate(issue: .analysisCadence),
            CameraCadenceUpdate(issue: nil),
        ])
        XCTAssertNil(cadence.activeIssue)
    }

    func testCaptureModePreferenceOrderingAndSelection() throws {
        XCTAssertEqual(CameraCapturePreference.highestSupported.storageKey, "auto")
        XCTAssertEqual(CameraCapturePreference(storageKey: "auto"), .highestSupported)
        XCTAssertNil(CameraCapturePreference(storageKey: "invalid"))
        XCTAssertNil(CameraCaptureMode(storageKey: "3840x2160@0"))
        XCTAssertNil(CameraCaptureMode(storageKey: "0x2160@120"))
        XCTAssertNil(CameraCaptureMode(storageKey: "3840x2160@120@extra"))

        for mode in CameraCaptureMode.preferredOrder {
            XCTAssertEqual(CameraCaptureMode(storageKey: mode.storageKey), mode)
            XCTAssertEqual(
                CameraCapturePreference(storageKey: mode.storageKey),
                .explicit(mode)
            )
        }

        let unordered: [CameraCaptureMode] = [.fhd1080p60, .uhd4K120, .hd720p30, .uhd4K60]
        XCTAssertEqual(
            try CameraCapturePreference.highestSupported.orderedModes(from: unordered),
            [.uhd4K120, .uhd4K60, .fhd1080p60, .hd720p30]
        )
        XCTAssertEqual(
            try CameraCapturePreference.explicit(.uhd4K120).orderedModes(from: unordered),
            [.uhd4K120]
        )
        XCTAssertThrowsError(
            try CameraCapturePreference.explicit(.uhd4K120).orderedModes(from: [.fhd1080p60, .hd720p30])
        ) { error in
            XCTAssertEqual(
                error as? CameraCaptureSelectionError,
                .unsupportedMode(.uhd4K120, available: [.fhd1080p60, .hd720p30])
            )
        }
        XCTAssertThrowsError(
            try CameraCapturePreference.highestSupported.orderedModes(from: [])
        ) { error in
            XCTAssertEqual(error as? CameraCaptureSelectionError, .noSupportedModes)
        }

        let ntsc4K120 = CameraCaptureProfile(width: 3840, height: 2160, fps: 119.88, pixelFormat: 0)
        XCTAssertTrue(CameraCaptureMode.uhd4K120.matches(ntsc4K120))
        XCTAssertFalse(CameraCaptureMode.uhd4K60.matches(ntsc4K120))
        XCTAssertFalse(CameraCaptureMode.fhd1080p60.matches(ntsc4K120))
    }

    func testCaptureIssuePriorityCombinesCadenceAndPressureTruthfully() {
        XCTAssertNil(CameraCaptureIssue.effective(cadence: nil, pressure: nil))
        XCTAssertEqual(
            CameraCaptureIssue.effective(cadence: .analysisCadence, pressure: nil),
            .analysisCadence
        )
        XCTAssertEqual(
            CameraCaptureIssue.effective(cadence: .analysisCadence, pressure: .pressure),
            .pressure
        )
        XCTAssertEqual(
            CameraCaptureIssue.effective(cadence: .captureCadence, pressure: .criticalPressure),
            .criticalPressure
        )
        XCTAssertEqual(
            CameraCaptureIssue.effective(cadence: .calibration, pressure: .criticalPressure),
            .calibration
        )
    }

    private func makeTempDir() throws -> URL {
        let dir = FileManager.default.temporaryDirectory
            .appending(path: "ozton-diag-test-\(UUID().uuidString)", directoryHint: .isDirectory)
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        addTeardownBlock { try? FileManager.default.removeItem(at: dir) }
        return dir
    }

    private func loadFixtureBuffer(_ url: URL) throws -> CVPixelBuffer {
        let source = try XCTUnwrap(CGImageSourceCreateWithURL(url as CFURL, nil))
        let image = try XCTUnwrap(CGImageSourceCreateImageAtIndex(source, 0, nil))
        var buffer: CVPixelBuffer?
        let attrs: [CFString: Any] = [
            kCVPixelBufferIOSurfacePropertiesKey: [:] as [String: Any],
            kCVPixelBufferMetalCompatibilityKey: true,
        ]
        XCTAssertEqual(
            CVPixelBufferCreate(nil, image.width, image.height, kCVPixelFormatType_32BGRA,
                                attrs as CFDictionary, &buffer),
            kCVReturnSuccess
        )
        let unwrapped = try XCTUnwrap(buffer)
        CVPixelBufferLockBaseAddress(unwrapped, [])
        defer { CVPixelBufferUnlockBaseAddress(unwrapped, []) }
        let ctx = try XCTUnwrap(CGContext(
            data: CVPixelBufferGetBaseAddress(unwrapped),
            width: image.width,
            height: image.height,
            bitsPerComponent: 8,
            bytesPerRow: CVPixelBufferGetBytesPerRow(unwrapped),
            space: CGColorSpaceCreateDeviceRGB(),
            bitmapInfo: CGBitmapInfo.byteOrder32Little.rawValue | CGImageAlphaInfo.premultipliedFirst.rawValue
        ))
        ctx.draw(image, in: CGRect(x: 0, y: 0, width: image.width, height: image.height))
        return unwrapped
    }

    func testAcceptedAndRejectedFramesAreDistinguishableInExportedJSONL() throws {
        guard let device = MTLCreateSystemDefaultDevice() else {
            throw XCTSkip("No Metal device available")
        }
        let map = try FieldLandmarkMap.load()
        let vision = try MetalFieldVision(device: device, map: map)
        let fixturesDir = URL(fileURLWithPath: #filePath)
            .deletingLastPathComponent() // OztonHubTests
            .deletingLastPathComponent() // ios
            .deletingLastPathComponent() // repo root
            .appending(path: "hub/ozton-hub/companion/fixtures")
        let cornerBuf = try loadFixtureBuffer(fixturesDir.appending(path: "gps-seq-01.jpg"))
        let floorBuf = try loadFixtureBuffer(fixturesDir.appending(path: "gps-seq-04.jpg"))
        let intrinsics = CameraIntrinsics(
            fx: 860, fy: 875, cx: 646, cy: 341,
            width: 1280, height: 720, source: .synthetic
        )

        // Default off: collectDiagnostics = false returns nil diagnostics snapshot.
        let defaultAnalysis = vision.analyze(cornerBuf, orientation: .up, intrinsics: intrinsics)
        XCTAssertNil(defaultAnalysis.diagnostics)

        // 1. Accepted localized frame
        let accepted = vision.analyze(
            cornerBuf, orientation: .up, intrinsics: intrinsics, collectDiagnostics: true
        )
        let acceptedGpuMs = (vision.lastGPUTime ?? 0) * 1000.0
        let acceptedCmdMs = (vision.lastCommandTime ?? 0) * 1000.0
        XCTAssertEqual(accepted.status, .localized)
        XCTAssertNotNil(accepted.diagnostics)

        // 2. Rejected frame with decoded strips but missing intrinsics
        let rejectedNoCal = vision.analyze(
            cornerBuf, orientation: .up, intrinsics: nil, collectDiagnostics: true
        )
        XCTAssertEqual(rejectedNoCal.status, .noCalibration)
        XCTAssertNotNil(rejectedNoCal.diagnostics)

        // 3. Rejected frame with no decoded strips (floor only)
        let rejectedNoDecode = vision.analyze(
            floorBuf, orientation: .up, intrinsics: intrinsics, collectDiagnostics: true
        )
        XCTAssertEqual(rejectedNoDecode.status, .noSupport)
        XCTAssertEqual(rejectedNoDecode.diagnosticReason, .noDecode)

        let dir = try makeTempDir()
        let recorder = ScannerDiagnosticsRecorder(directoryURL: dir)
        let fileURL = try XCTUnwrap(recorder.startSession(
            metalDevice: vision.deviceName,
            fieldMap: FieldMapIdentity(id: map.id, revision: map.revision)
        ))

        let t0 = Date(timeIntervalSince1970: 1_797_789_600)
        let f1 = LiveCameraFrame(
            id: 1,
            capturedAt: t0,
            captureUnixUs: 1_797_789_600_000_000,
            analysis: accepted,
            metrics: ScannerMetrics(
                gpuTimeMs: acceptedGpuMs,
                commandTimeMs: acceptedCmdMs,
                totalTimeMs: acceptedCmdMs + 0.5,
                analyzedFPS: 30.0,
                droppedFrames: 0,
                frameWidth: 1280,
                frameHeight: 720,
                orientation: .up,
                intrinsics: intrinsics,
                capturedAt: t0
            ),
            jpeg: nil
        )
        let f2 = LiveCameraFrame(
            id: 2,
            capturedAt: t0.addingTimeInterval(0.033),
            captureUnixUs: 1_797_789_600_033_333,
            analysis: rejectedNoCal,
            metrics: ScannerMetrics(
                gpuTimeMs: 0.4,
                commandTimeMs: 1.2,
                totalTimeMs: 1.4,
                analyzedFPS: 30.0,
                droppedFrames: 1,
                frameWidth: 1280,
                frameHeight: 720,
                orientation: .up,
                intrinsics: nil,
                capturedAt: t0.addingTimeInterval(0.033)
            ),
            jpeg: nil
        )
        let f3 = LiveCameraFrame(
            id: 3,
            capturedAt: t0.addingTimeInterval(0.066),
            captureUnixUs: 1_797_789_600_066_666,
            analysis: rejectedNoDecode,
            metrics: ScannerMetrics(
                gpuTimeMs: 0.3,
                commandTimeMs: 1.0,
                totalTimeMs: 1.2,
                analyzedFPS: 30.0,
                droppedFrames: 1,
                frameWidth: 1280,
                frameHeight: 720,
                orientation: .up,
                intrinsics: intrinsics,
                capturedAt: t0.addingTimeInterval(0.066)
            ),
            jpeg: nil
        )

        recorder.record(frame: f1, showFieldBoundary: true, isPoseFresh: true, tripodState: .inactive)
        recorder.record(frame: f2, showFieldBoundary: true, isPoseFresh: false, tripodState: .inactive)
        recorder.record(frame: f3, showFieldBoundary: true, isPoseFresh: false, tripodState: .inactive)
        _ = recorder.stopSession()

        let text = try String(contentsOf: fileURL, encoding: .utf8)
        XCTAssertFalse(text.contains("Bearer"))
        XCTAssertFalse(text.contains("Authorization"))
        XCTAssertFalse(text.contains("http://"))

        let lines = text.split(separator: "\n").map(String.init)
        XCTAssertEqual(lines.count, 5) // header + 3 frames + summary

        let decoder = JSONDecoder()
        let header = try decoder.decode(DiagnosticSessionHeader.self, from: Data(lines[0].utf8))
        XCTAssertEqual(header.schemaVersion, 1)
        XCTAssertEqual(header.activeTileCap, UInt32(FieldWorkspace.maxActiveGPSTiles))

        let rec1 = try decoder.decode(DiagnosticFrameRecord.self, from: Data(lines[1].utf8))
        XCTAssertEqual(rec1.frameID, 1)
        XCTAssertTrue(rec1.intrinsicsValid)
        XCTAssertEqual(rec1.poseStatus, FieldAnalysis.Status.localized.rawValue)
        XCTAssertEqual(rec1.poseInlierStrips, [1, 2])
        XCTAssertTrue(rec1.drawnFieldBoundary)
        XCTAssertTrue(rec1.gpsSlots.contains { $0.acceptedInlier && $0.rejectionReason == nil })
        XCTAssertGreaterThan(rec1.activeTiles ?? 0, 0)
        XCTAssertGreaterThanOrEqual(rec1.commandMs, 0)
        XCTAssertTrue(["nominal", "fair", "serious", "critical", "unknown"].contains(rec1.thermalState ?? ""))

        let rec2 = try decoder.decode(DiagnosticFrameRecord.self, from: Data(lines[2].utf8))
        XCTAssertEqual(rec2.frameID, 2)
        XCTAssertEqual(rec2.frameGapMs ?? 0, 33.333, accuracy: 0.1)
        XCTAssertFalse(rec2.intrinsicsValid)
        XCTAssertEqual(rec2.droppedFramesDelta, 1)
        XCTAssertFalse(rec2.drawnFieldBoundary)
        XCTAssertFalse(rec2.gpsSlots.isEmpty)
        XCTAssertTrue(rec2.gpsSlots.allSatisfy { !$0.acceptedInlier && $0.rejectionReason == "No intrinsics" })

        let rec3 = try decoder.decode(DiagnosticFrameRecord.self, from: Data(lines[3].utf8))
        XCTAssertEqual(rec3.frameID, 3)
        XCTAssertEqual(rec3.diagnosticReason, FieldAnalysis.DiagnosticReason.noDecode.rawValue)
        XCTAssertTrue(rec3.gpsSlots.isEmpty)
        XCTAssertFalse(rec3.drawnFieldBoundary)

        let summary = try decoder.decode(DiagnosticSessionSummary.self, from: Data(lines[4].utf8))
        XCTAssertEqual(summary.recordedFrames, 3)
        XCTAssertEqual(summary.localizedFrames, 1)
        XCTAssertEqual(summary.rejectedFrames, 2)
        XCTAssertFalse(summary.capped)
    }

    func testRecorderRespectsFrameCapAndRetentionLimit() throws {
        let dir = try makeTempDir()
        let recorder = ScannerDiagnosticsRecorder(
            directoryURL: dir,
            maxFrames: 2,
            maxBytes: 1_000_000,
            maxRetainedFiles: 2
        )

        let dummyFrame = LiveCameraFrame(
            id: 1,
            capturedAt: Date(),
            captureUnixUs: 1_000_000,
            analysis: FieldAnalysis(outlines: [], pose: nil, status: .noSupport, diagnosticReason: .noDecode),
            metrics: ScannerMetrics(
                gpuTimeMs: 0.2, commandTimeMs: 0.5, totalTimeMs: 0.6,
                analyzedFPS: 30, droppedFrames: 0, frameWidth: 1920, frameHeight: 1080,
                orientation: .right, intrinsics: nil, capturedAt: Date()
            ),
            jpeg: nil
        )

        _ = recorder.startSession(metalDevice: "Sim", fieldMap: nil)
        for _ in 0..<5 {
            recorder.record(frame: dummyFrame, showFieldBoundary: true, isPoseFresh: false, tripodState: .inactive)
        }
        let stats = recorder.currentStats()
        XCTAssertEqual(stats.frames, 2)
        XCTAssertTrue(stats.capped)
        _ = recorder.stopSession()

        // Start 2 more sessions -> retention keeps at most 2 files.
        Thread.sleep(forTimeInterval: 1.05)
        _ = recorder.startSession(metalDevice: "Sim", fieldMap: nil)
        _ = recorder.stopSession()
        Thread.sleep(forTimeInterval: 1.05)
        _ = recorder.startSession(metalDevice: "Sim", fieldMap: nil)
        _ = recorder.stopSession()

        XCTAssertLessThanOrEqual(recorder.savedFiles().count, 2)
    }
}
