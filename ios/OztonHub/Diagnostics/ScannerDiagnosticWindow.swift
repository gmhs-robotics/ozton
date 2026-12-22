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

    private var start: ContinuousClock.Instant?
    private var baseline: CameraDeliveryMetrics?
    private var analyzed = 0
    private var gpuTimeMs = 0.0
    private var gpuFrames = 0
    private var tagFrames = 0
    private var field = FixCounts()
    private var rejectedFieldFixes = 0
    private var robot = FixCounts()

    mutating func observe(
        fieldFix: Bool, rawFieldFix: Bool, seesTag: Bool, robotFix: Bool, delivery: CameraDeliveryMetrics,
        frameGPUTimeMs: Double,
        thermalState: () -> ProcessInfo.ThermalState = { ProcessInfo.processInfo.thermalState },
        at now: ContinuousClock.Instant = .now
    ) -> String? {
        let began = start ?? now
        start = began
        let initial = baseline ?? delivery
        baseline = initial
        analyzed += 1
        if frameGPUTimeMs.isFinite, frameGPUTimeMs > 0 {
            gpuTimeMs += frameGPUTimeMs
            gpuFrames += 1
        }
        if seesTag { tagFrames += 1 }
        field.observe(fieldFix)
        if rawFieldFix && !fieldFix { rejectedFieldFixes += 1 }
        robot.observe(robotFix)

        let elapsed = began.duration(to: now)
        guard elapsed >= .seconds(5) else { return nil }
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
            + "capture_drops=\(drops) analysis_skips=\(skips) field_fixes_rejected=\(rejectedFieldFixes)"
            + " gpu_mean_ms=\(meanGPU) thermal_state=\(thermal)"

        start = now
        baseline = delivery
        analyzed = 0
        gpuTimeMs = 0
        gpuFrames = 0
        tagFrames = 0
        field = FixCounts(present: field.present)
        rejectedFieldFixes = 0
        robot = FixCounts(present: robot.present)
        return message
    }
}
