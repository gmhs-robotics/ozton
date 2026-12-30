import SwiftUI

/// Compact status card for the tripod Scan & Lock GPS -> AprilTag tracking workflow.
struct TripodCalibrationCard: View {
    @Environment(\.oztonPalette) private var palette
    let state: TripodCalibrationState
    let units: OztonUnits
    let motionAvailable: Bool

    var body: some View {
        switch state {
        case .idle:
            EmptyView()
        case .calibrating(let progress):
            VStack(alignment: .leading, spacing: 8) {
                HStack {
                    Text("Tripod GPS calibration")
                        .font(.headline)
                        .foregroundStyle(palette.text)
                    Spacer()
                    Text("\(progress.sampleCount)/\(progress.requiredSamples)")
                        .font(.subheadline.monospacedDigit())
                        .foregroundStyle(palette.accent)
                }
                ProgressView(value: progress.fraction)
                    .tint(palette.accent)
                Text(calibrationDetail(progress))
                    .font(.caption.monospacedDigit())
                    .foregroundStyle(palette.muted)
                if let notice = progress.notice {
                    Text(notice)
                        .font(.caption)
                        .foregroundStyle(palette.accent)
                }
            }
            .padding(10)
            .frame(maxWidth: .infinity, alignment: .leading)
            .background(palette.panel, in: RoundedRectangle(cornerRadius: 10))
        case .locked(let lock):
            VStack(alignment: .leading, spacing: 6) {
                HStack {
                    Label("GPS pose locked", systemImage: "lock.fill")
                        .font(.headline)
                        .foregroundStyle(palette.green)
                    Spacer()
                    Text("\(lock.sampleCount) samples")
                        .font(.caption.monospacedDigit())
                        .foregroundStyle(palette.muted)
                }
                Text(lockDetail(lock))
                    .font(.caption.monospacedDigit())
                    .foregroundStyle(palette.muted)
                if !motionAvailable {
                    Text("Motion sensor unavailable — re-scan if the tripod moves.")
                        .font(.caption)
                        .foregroundStyle(palette.dim)
                }
            }
            .padding(10)
            .frame(maxWidth: .infinity, alignment: .leading)
            .background(palette.panel, in: RoundedRectangle(cornerRadius: 10))
        case .invalidated(let reason):
            VStack(alignment: .leading, spacing: 6) {
                Label("Calibration cleared", systemImage: "exclamationmark.triangle.fill")
                    .font(.headline)
                    .foregroundStyle(palette.danger)
                Text(reason.message)
                    .font(.caption)
                    .foregroundStyle(palette.muted)
            }
            .padding(10)
            .frame(maxWidth: .infinity, alignment: .leading)
            .background(palette.panel, in: RoundedRectangle(cornerRadius: 10))
        }
    }

    private func calibrationDetail(_ progress: CalibrationProgress) -> String {
        var parts = [
            String(format: "%.1f / %.1f s", progress.spanSeconds, progress.requiredSpanSeconds),
        ]
        if let posStd = progress.positionStdM {
            parts.append("±\(units.formatLength(meters: posStd))")
        }
        if let angStd = progress.angularStdRad {
            parts.append(String(format: "±%.2f°", angStd * 180.0 / .pi))
        }
        return parts.joined(separator: " • ")
    }

    private func lockDetail(_ lock: LockedCameraCalibration) -> String {
        let pos = "±\(units.formatLength(meters: lock.positionStdM))"
        let ang = String(format: "±%.2f°", lock.angularStdRad * 180.0 / .pi)
        let res = "\(lock.intrinsics.width)×\(lock.intrinsics.height)"
        return "\(res) • \(pos) • \(ang) • GPS off"
    }
}
