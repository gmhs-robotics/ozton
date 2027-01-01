import CoreGraphics
import Foundation
import ImageIO
import os

extension ProcessInfo.ThermalState {
    var scannerDiagnosticLabel: String {
        switch self {
        case .nominal: "nominal"
        case .fair: "fair"
        case .serious: "serious"
        case .critical: "critical"
        @unknown default: "unknown"
        }
    }
}

/// Summarizes analyzed frames before they enter the coalescing UI stream.
struct ScannerDiagnosticWindow {
    enum Mode: String { case gps, combined, tripod }

    private struct FixCounts {
        var present = false
        var frames = 0
        var losses = 0

        mutating func observe(_ hasFix: Bool) {
            if hasFix { frames += 1 }
            if present && !hasFix { losses += 1 }
            present = hasFix
        }
    }

    private var mode: Mode?
    private var analysisTimeMs = 0.0
    private var exposureAgesMs: [Double] = []
    private var start: ContinuousClock.Instant?
    private var baseline: CameraDeliveryMetrics?
    private var analyzed = 0
    private var gpuTimeMs = 0.0
    private var gpuFrames = 0
    private var tagFrames = 0
    private var field = FixCounts()
    private var robot = FixCounts()

    mutating func observe(
        mode: Mode, fieldFix: Bool, seesTag: Bool, robotFix: Bool, delivery: CameraDeliveryMetrics,
        frameGPUTimeMs: Double, analysisMs: Double, exposureAgeMs: Double?,
        thermalState: () -> ProcessInfo.ThermalState = { ProcessInfo.processInfo.thermalState },
        at now: ContinuousClock.Instant = .now
    ) -> [String] {
        // Count completions in (start, now]. A locked camera is not a fresh GPS solve.
        guard self.mode == mode, let began = start, let initial = baseline else {
            self = Self()
            self.mode = mode
            start = now
            baseline = delivery
            field.present = mode != .tripod && fieldFix
            robot.present = robotFix
            return []
        }
        analyzed += 1
        analysisTimeMs += analysisMs
        if let exposureAgeMs, exposureAgeMs.isFinite, exposureAgeMs >= 0 {
            exposureAgesMs.append(exposureAgeMs)
        }
        if frameGPUTimeMs.isFinite, frameGPUTimeMs > 0 {
            gpuTimeMs += frameGPUTimeMs
            gpuFrames += 1
        }
        if seesTag { tagFrames += 1 }
        field.observe(mode != .tripod && fieldFix)
        robot.observe(robotFix)

        let elapsed = began.duration(to: now)
        guard elapsed >= .seconds(5) else { return [] }
        let seconds = Double(elapsed.components.seconds) + Double(elapsed.components.attoseconds) / 1e18
        let duration = String(format: "%.1f", seconds)
        let captureFPS = delivery.deliveredFPS.map { String(format: "%.1f", $0) } ?? "unavailable"
        let meanGPU = gpuFrames > 0 ? String(format: "%.2f", gpuTimeMs / Double(gpuFrames)) : "unavailable"
        let thermal = thermalState().scannerDiagnosticLabel
        let drops = delivery.droppedFrames - initial.droppedFrames
        let skips = delivery.skippedFrames - initial.skippedFrames
        let message = "window_s=\(duration) capture_fps=\(captureFPS) analyzed=\(analyzed) "
            + "field_fixes=\(field.frames) field_fix_losses=\(field.losses) "
            + "tag_frames=\(tagFrames) robot_fixes=\(robot.frames) robot_fix_losses=\(robot.losses) "
            + "capture_drops=\(drops) analysis_skips=\(skips)"
            + " gpu_mean_ms=\(meanGPU) thermal_state=\(thermal)"

        // Keep both journal events within the companion's 256-character limit.
        func rate(_ count: Int) -> String { String(format: "%.1f", Double(count) / seconds) }
        let requested = delivery.profile.requestedFPS.map(String.init) ?? "unavailable"
        let target = String(format: "%.1f", delivery.profile.fps)
        let mean = String(format: "%.2f", analysisTimeMs / Double(analyzed))
        exposureAgesMs.sort()
        let age = exposureAgesMs.isEmpty
            ? "unavailable"
            : String(format: "%.2f", exposureAgesMs[(exposureAgesMs.count * 95 - 1) / 100])
        let rates = "mode=\(mode.rawValue) requested_fps=\(requested) target_fps=\(target) "
            + "capture_fps=\(captureFPS) "
            + "analyzed_fps=\(rate(analyzed)) gps_fps=\(rate(field.frames)) "
            + "tag_fps=\(rate(tagFrames)) robot_fps=\(rate(robot.frames)) "
            + "analysis_mean_ms=\(mean) exposure_age_p95_ms=\(age)"

        start = now
        baseline = delivery
        analyzed = 0
        analysisTimeMs = 0
        exposureAgesMs.removeAll(keepingCapacity: true)
        gpuTimeMs = 0
        gpuFrames = 0
        tagFrames = 0
        field = FixCounts(present: field.present)
        robot = FixCounts(present: robot.present)
        return [message, rates]
    }
}

/// Per-slot GPS strip decode & pose-acceptance record for offline JSONL diagnostics.
struct StripSlotDiagnostic: Codable, Equatable, Sendable {
    let slot: Int
    let stripID: UInt32
    let column: Int
    let bits: Int
    let quality: UInt32
    let acceptedInlier: Bool
    let rejectionReason: String?
    var reprojectionRMSEPx: Float? = nil

    enum CodingKeys: String, CodingKey {
        case slot
        case stripID = "strip_id"
        case column
        case bits
        case quality
        case acceptedInlier = "accepted_inlier"
        case rejectionReason = "rejection_reason"
        case reprojectionRMSEPx = "reprojection_rmse_px"
    }
}

struct VerifiedGPSOutlineDiagnostic: Codable, Equatable, Sendable {
    let stripID: UInt32
    let column: UInt32
    let bits: UInt32

    enum CodingKeys: String, CodingKey {
        case stripID = "strip_id"
        case column
        case bits
    }
}

struct GPSJunctionDiagnostic: Codable, Equatable, Sendable {
    let stripID: UInt32
    let points: UInt32

    enum CodingKeys: String, CodingKey {
        case stripID = "strip_id"
        case points
    }
}

/// Non-sensitive Metal pipeline counters and per-slot decode outcomes for a single frame.
struct FieldDiagnosticsSnapshot: Codable, Equatable, Sendable {
    let activeTiles: UInt32
    let activeTileCap: UInt32
    let rawObservations: UInt32
    let observationCap: UInt32
    let ambiguousCount: UInt32
    let geometryRejectedCount: UInt32
    let poseStatusCode: UInt32
    let gpsSlots: [StripSlotDiagnostic]
    let gpsJunctionInliers: [GPSJunctionDiagnostic]
    let verifiedGPSOutlines: [VerifiedGPSOutlineDiagnostic]

    enum CodingKeys: String, CodingKey {
        case activeTiles = "active_tiles"
        case activeTileCap = "active_tile_cap"
        case rawObservations = "raw_observations"
        case observationCap = "observation_cap"
        case ambiguousCount = "ambiguous_count"
        case geometryRejectedCount = "geometry_rejected_count"
        case poseStatusCode = "pose_status_code"
        case gpsSlots = "gps_slots"
        case gpsJunctionInliers = "gps_junction_inliers"
        case verifiedGPSOutlines = "verified_gps_outlines"
    }
}

struct DiagnosticSessionHeader: Codable, Sendable {
    let type = "session_header"
    let schemaVersion = 2
    let appBundleID: String
    let metalDevice: String
    let fieldMapID: String
    let fieldMapRevision: Int
    let startedAtISO8601: String
    let activeTileCap: UInt32
    let observationCap: UInt32
    let maxFrames: Int
    let maxBytes: Int

    enum CodingKeys: String, CodingKey {
        case type
        case schemaVersion = "schema_version"
        case appBundleID = "app_bundle_id"
        case metalDevice = "metal_device"
        case fieldMapID = "field_map_id"
        case fieldMapRevision = "field_map_revision"
        case startedAtISO8601 = "started_at_iso8601"
        case activeTileCap = "active_tile_cap"
        case observationCap = "observation_cap"
        case maxFrames = "max_frames"
        case maxBytes = "max_bytes"
    }
}

struct DiagnosticFrameRecord: Codable, Sendable {
    let type = "frame"
    let frameID: UInt64
    let captureUnixUs: UInt64
    let frameGapMs: Double?
    let orientation: String
    let width: Int
    let height: Int
    let intrinsicsValid: Bool
    let intrinsicsSource: String?
    let fx: Double?
    let fy: Double?
    let cx: Double?
    let cy: Double?
    let analyzedFPS: Double
    let gpuMs: Double
    let commandMs: Double
    let totalMs: Double
    var captureTargetFPS: Double? = nil
    var captureDeliveredFPS: Double? = nil
    var capturePixelFormat: UInt32? = nil
    var analysisSkippedTotal: Int? = nil
    var thermalState: String? = nil
    let droppedFramesTotal: Int
    let droppedFramesDelta: Int
    let activeTiles: UInt32?
    let activeTileCap: UInt32?
    let rawObservations: UInt32?
    let observationCap: UInt32?
    let ambiguousCount: UInt32?
    let geometryRejectedCount: UInt32?
    let gpsSlots: [StripSlotDiagnostic]
    let gpsJunctionInliers: [GPSJunctionDiagnostic]?
    let poseStatus: String
    let diagnosticReason: String
    let poseStatusCode: UInt32?
    let poseInlierStrips: [Int]
    let posePointCount: Int?
    let poseRMSEPx: Double?
    let poseInlierRatio: Double?
    let poseXM: Double?
    let poseYM: Double?
    let poseZM: Double?
    let poseHeadingRad: Double?
    let drawnGPSOutlineIDs: [UInt32]
    let verifiedGPSOutlines: [VerifiedGPSOutlineDiagnostic]?
    let drawnRobotTagIDs: [UInt32]
    let drawnFieldBoundary: Bool
    let robotTagScanEnabled: Bool
    let robotPoseValid: Bool
    let exposureUnixUs: Int64?
    let poseForward: SIMD3<Double>?
    let poseUp: SIMD3<Double>?
    let robotTagCornersPx: [[SIMD2<Double>]]?
    let robotTagFit: RobotTagFit?

    enum CodingKeys: String, CodingKey {
        case type
        case frameID = "frame_id"
        case captureUnixUs = "capture_unix_us"
        case frameGapMs = "frame_gap_ms"
        case orientation
        case width
        case height
        case intrinsicsValid = "intrinsics_valid"
        case intrinsicsSource = "intrinsics_source"
        case fx, fy, cx, cy
        case analyzedFPS = "analyzed_fps"
        case gpuMs = "gpu_ms"
        case commandMs = "command_ms"
        case totalMs = "total_ms"
        case captureTargetFPS = "capture_target_fps"
        case captureDeliveredFPS = "capture_delivered_fps"
        case capturePixelFormat = "capture_pixel_format"
        case analysisSkippedTotal = "analysis_skipped_total"
        case thermalState = "thermal_state"
        case droppedFramesTotal = "dropped_frames_total"
        case droppedFramesDelta = "dropped_frames_delta"
        case activeTiles = "active_tiles"
        case activeTileCap = "active_tile_cap"
        case rawObservations = "raw_observations"
        case observationCap = "observation_cap"
        case ambiguousCount = "ambiguous_count"
        case geometryRejectedCount = "geometry_rejected_count"
        case gpsSlots = "gps_slots"
        case gpsJunctionInliers = "gps_junction_inliers"
        case poseStatus = "pose_status"
        case diagnosticReason = "diagnostic_reason"
        case poseStatusCode = "pose_status_code"
        case poseInlierStrips = "pose_inlier_strips"
        case posePointCount = "pose_point_count"
        case poseRMSEPx = "pose_rmse_px"
        case poseInlierRatio = "pose_inlier_ratio"
        case poseXM = "pose_x_m"
        case poseYM = "pose_y_m"
        case poseZM = "pose_z_m"
        case poseHeadingRad = "pose_heading_rad"
        case drawnGPSOutlineIDs = "drawn_gps_outline_ids"
        case verifiedGPSOutlines = "verified_gps_outlines"
        case drawnRobotTagIDs = "drawn_robot_tag_ids"
        case drawnFieldBoundary = "drawn_field_boundary"
        case robotTagScanEnabled = "robot_tag_scan_enabled"
        case robotPoseValid = "robot_pose_valid"
        case exposureUnixUs = "exposure_unix_us"
        case poseForward = "pose_forward"
        case poseUp = "pose_up"
        case robotTagCornersPx = "robot_tag_corners_px"
        case robotTagFit = "robot_tag_fit"
    }
}

struct DiagnosticSessionSummary: Codable, Sendable {
    let type = "session_summary"
    let recordedFrames: Int
    let localizedFrames: Int
    let rejectedFrames: Int
    let capped: Bool
    let endedAtISO8601: String

    enum CodingKeys: String, CodingKey {
        case type
        case recordedFrames = "recorded_frames"
        case localizedFrames = "localized_frames"
        case rejectedFrames = "rejected_frames"
        case capped
        case endedAtISO8601 = "ended_at_iso8601"
    }
}

/// Opt-in, bounded, offline NDJSON diagnostics recorder.
///
/// Writes non-sensitive per-frame scanner telemetry to `Documents/Diagnostics/` inside
/// the app container so sessions can be exported in-app via `ShareLink` or pulled over
/// USB/Wi-Fi via `xcrun devicectl device copy from`. Never records images, audio, URLs,
/// or pairing tokens, and performs zero I/O while disabled.
final class ScannerDiagnosticsRecorder: @unchecked Sendable {
    static let defaultMaxFrames = 10_000
    static let defaultMaxBytes = 8 * 1024 * 1024
    static let defaultMaxRetainedFiles = 5
    private static let flushBatchSize = 60

    let directoryURL: URL
    let maxFrames: Int
    let maxBytes: Int
    let maxRetainedFiles: Int

    private let writerQueue = DispatchQueue(
        label: "best.eli.oztonhub.diagnostics.writer",
        qos: .utility
    )
    private let encoder: JSONEncoder = {
        let enc = JSONEncoder()
        enc.outputFormatting = [.sortedKeys]
        return enc
    }()

    private struct State {
        var activeFileURL: URL?
        var fileHandle: FileHandle?
        var pendingBuffer = Data()
        var pendingLines = 0
        var recordedFrames = 0
        var localizedFrames = 0
        var rejectedFrames = 0
        var writtenBytes = 0
        var capped = false
        var lastCaptureUnixUs: UInt64?
        var lastDroppedTotal = 0
        var thermal: (state: String, sampledAt: ContinuousClock.Instant)?
    }

    private var state = State()

    init(
        directoryURL: URL = ScannerDiagnosticsRecorder.defaultDiagnosticsDirectory(),
        maxFrames: Int = defaultMaxFrames,
        maxBytes: Int = defaultMaxBytes,
        maxRetainedFiles: Int = defaultMaxRetainedFiles
    ) {
        self.directoryURL = directoryURL
        self.maxFrames = max(1, maxFrames)
        self.maxBytes = max(4096, maxBytes)
        self.maxRetainedFiles = max(1, maxRetainedFiles)
    }

    static func defaultDiagnosticsDirectory() -> URL {
        let docs = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask).first
            ?? FileManager.default.temporaryDirectory
        return docs.appending(path: "Diagnostics", directoryHint: .isDirectory)
    }

    /// Starts a fresh bounded JSONL session file and prunes older files beyond `maxRetainedFiles`.
    @discardableResult
    func startSession(
        metalDevice: String,
        fieldMap: FieldMapIdentity?
    ) -> URL? {
        writerQueue.sync {
            closeActiveSessionLocked()
            do {
                try FileManager.default.createDirectory(at: directoryURL, withIntermediateDirectories: true)
                pruneOldFilesLocked(keeping: maxRetainedFiles - 1)
                let formatter = ISO8601DateFormatter()
                formatter.formatOptions = [.withInternetDateTime]
                let now = Date()
                let stamp = formatter.string(from: now)
                    .replacingOccurrences(of: ":", with: "-")
                let url = directoryURL.appending(path: "ozton-scan-\(stamp).jsonl")
                FileManager.default.createFile(atPath: url.path(), contents: nil)
                let handle = try FileHandle(forWritingTo: url)
                state = State(activeFileURL: url, fileHandle: handle)

                let header = DiagnosticSessionHeader(
                    appBundleID: Bundle.main.bundleIdentifier ?? "best.eli.oztonhub",
                    metalDevice: metalDevice,
                    fieldMapID: fieldMap?.id ?? "unknown",
                    fieldMapRevision: fieldMap?.revision ?? 0,
                    startedAtISO8601: formatter.string(from: now),
                    activeTileCap: UInt32(GPSWorkspace.maxActiveGPSTiles),
                    observationCap: UInt32(GPSWorkspace.maxGPSObservations),
                    maxFrames: maxFrames,
                    maxBytes: maxBytes
                )
                appendLineLocked(header)
                flushLocked()
                return url
            } catch {
                state = State()
                return nil
            }
        }
    }

    /// Enqueues the frame record without blocking camera analysis.
    func record(
        frame: LiveCameraFrame,
        showFieldBoundary: Bool,
        isPoseFresh: Bool
    ) {
        writerQueue.async { [self] in
            guard state.fileHandle != nil, !state.capped else { return }
            let gapMs: Double?
            if let prevUs = state.lastCaptureUnixUs, frame.captureUnixUs >= prevUs {
                gapMs = Double(frame.captureUnixUs - prevUs) / 1000.0
            } else {
                gapMs = nil
            }
            state.lastCaptureUnixUs = frame.captureUnixUs

            let dropDelta = max(0, frame.metrics.droppedFrames - state.lastDroppedTotal)
            state.lastDroppedTotal = frame.metrics.droppedFrames
            let now = ContinuousClock.now
            if state.thermal.map({ $0.sampledAt.duration(to: now) >= .seconds(1) }) ?? true {
                state.thermal = (ProcessInfo.processInfo.thermalState.scannerDiagnosticLabel, now)
            }

            let analysis = frame.analysis
            let diag = analysis.diagnostics
            let pose = analysis.pose
            let k = frame.metrics.intrinsics
            let drawnGPS = analysis.outlines.filter { $0.kind == .gps }.map(\.id)
            let tags = analysis.outlines.filter { $0.kind == .robotTag }
            let record = DiagnosticFrameRecord(
                frameID: frame.id,
                captureUnixUs: frame.captureUnixUs,
                frameGapMs: gapMs,
                orientation: Self.orientationLabel(frame.metrics.orientation),
                width: frame.metrics.frameWidth,
                height: frame.metrics.frameHeight,
                intrinsicsValid: k?.isValid == true,
                intrinsicsSource: k?.source.rawValue,
                fx: k?.fx,
                fy: k?.fy,
                cx: k?.cx,
                cy: k?.cy,
                analyzedFPS: frame.metrics.analyzedFPS,
                gpuMs: frame.metrics.gpuTimeMs,
                commandMs: frame.metrics.commandTimeMs,
                totalMs: frame.metrics.totalTimeMs,
                captureTargetFPS: frame.metrics.delivery?.profile.fps,
                captureDeliveredFPS: frame.metrics.delivery?.deliveredFPS,
                capturePixelFormat: frame.metrics.delivery?.profile.pixelFormat,
                analysisSkippedTotal: frame.metrics.delivery?.skippedFrames,
                thermalState: state.thermal?.state,
                droppedFramesTotal: frame.metrics.droppedFrames,
                droppedFramesDelta: dropDelta,
                activeTiles: diag?.activeTiles,
                activeTileCap: diag?.activeTileCap,
                rawObservations: diag?.rawObservations,
                observationCap: diag?.observationCap,
                ambiguousCount: diag?.ambiguousCount,
                geometryRejectedCount: diag?.geometryRejectedCount,
                gpsSlots: diag?.gpsSlots ?? [],
                gpsJunctionInliers: diag?.gpsJunctionInliers,
                poseStatus: analysis.status.rawValue,
                diagnosticReason: analysis.diagnosticReason.rawValue,
                poseStatusCode: diag?.poseStatusCode,
                poseInlierStrips: pose?.stripIDs ?? [],
                posePointCount: pose?.pointCount,
                poseRMSEPx: pose?.reprojectionRMSEPx,
                poseInlierRatio: pose?.inlierRatio,
                poseXM: pose?.xM,
                poseYM: pose?.yM,
                poseZM: pose?.zM,
                poseHeadingRad: pose?.headingRad,
                drawnGPSOutlineIDs: drawnGPS,
                verifiedGPSOutlines: diag?.verifiedGPSOutlines,
                drawnRobotTagIDs: tags.map(\.id),
                drawnFieldBoundary: showFieldBoundary && isPoseFresh && pose != nil,
                robotTagScanEnabled: frame.detectRobotTags,
                robotPoseValid: frame.robotReference != nil,
                exposureUnixUs: frame.exposureUnixUs,
                poseForward: pose?.forwardVector,
                poseUp: pose?.upVector,
                robotTagCornersPx: tags.isEmpty ? nil : tags.map { tag in
                    tag.corners.map { corner in
                        SIMD2(
                            corner.x * Double(frame.metrics.frameWidth) - 0.5,
                            corner.y * Double(frame.metrics.frameHeight) - 0.5
                        )
                    }
                },
                robotTagFit: analysis.robotFit
            )

            if state.recordedFrames >= maxFrames {
                state.capped = true
                flushLocked()
                return
            }
            if appendLineLocked(record) {
                state.recordedFrames += 1
                if pose != nil && analysis.status == .localized {
                    state.localizedFrames += 1
                } else {
                    state.rejectedFrames += 1
                }
                if state.pendingLines >= Self.flushBatchSize {
                    flushLocked()
                }
            } else {
                state.capped = true
                flushLocked()
            }
        }
    }

    /// Flushes pending lines, writes the session summary, and closes the active file.
    @discardableResult
    func stopSession() -> URL? {
        writerQueue.sync {
            let url = state.activeFileURL
            closeActiveSessionLocked()
            return url
        }
    }

    // MARK: - Private (writerQueue only)

    @discardableResult
    private func appendLineLocked<T: Encodable>(_ value: T) -> Bool {
        guard let encoded = try? encoder.encode(value) else { return false }
        let lineBytes = encoded.count + 1
        if state.writtenBytes + state.pendingBuffer.count + lineBytes > maxBytes {
            return false
        }
        state.pendingBuffer.append(encoded)
        state.pendingBuffer.append(0x0A)
        state.pendingLines += 1
        return true
    }

    private func flushLocked() {
        guard let handle = state.fileHandle, !state.pendingBuffer.isEmpty else { return }
        try? handle.write(contentsOf: state.pendingBuffer)
        state.writtenBytes += state.pendingBuffer.count
        state.pendingBuffer.removeAll(keepingCapacity: true)
        state.pendingLines = 0
    }

    private func closeActiveSessionLocked() {
        guard let handle = state.fileHandle else { return }
        let formatter = ISO8601DateFormatter()
        formatter.formatOptions = [.withInternetDateTime]
        let summary = DiagnosticSessionSummary(
            recordedFrames: state.recordedFrames,
            localizedFrames: state.localizedFrames,
            rejectedFrames: state.rejectedFrames,
            capped: state.capped,
            endedAtISO8601: formatter.string(from: Date())
        )
        if let encoded = try? encoder.encode(summary) {
            state.pendingBuffer.append(encoded)
            state.pendingBuffer.append(0x0A)
        }
        flushLocked()
        try? handle.close()
        state.fileHandle = nil
    }

    private func listFilesLocked() -> [URL] {
        guard let items = try? FileManager.default.contentsOfDirectory(
            at: directoryURL,
            includingPropertiesForKeys: [.contentModificationDateKey],
            options: [.skipsHiddenFiles]
        ) else {
            return []
        }
        return items
            .filter { $0.pathExtension == "jsonl" }
            .sorted { a, b in
                let da = (try? a.resourceValues(forKeys: [.contentModificationDateKey]).contentModificationDate) ?? .distantPast
                let db = (try? b.resourceValues(forKeys: [.contentModificationDateKey]).contentModificationDate) ?? .distantPast
                return da > db
            }
    }

    private func pruneOldFilesLocked(keeping count: Int) {
        let existing = listFilesLocked()
        guard existing.count > count else { return }
        for url in existing.dropFirst(max(0, count)) {
            try? FileManager.default.removeItem(at: url)
        }
    }

    private static func orientationLabel(_ orientation: CGImagePropertyOrientation) -> String {
        switch orientation {
        case .up: "up"
        case .right: "right"
        case .down: "down"
        case .left: "left"
        default: "other"
        }
    }
}
