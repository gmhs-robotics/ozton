import Foundation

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
        guard self.mode == mode, let began = start, let initial = baseline,
              initial.profile == delivery.profile else {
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
