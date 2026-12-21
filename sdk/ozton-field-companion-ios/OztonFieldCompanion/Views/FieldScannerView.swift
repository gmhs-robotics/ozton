import SwiftUI
import UIKit

/// Primary Field Scanner workspace. Runs 100% offline with zero Hub dependency,
/// requesting camera permission only when the user opens/starts scanning.
struct FieldScannerView: View {
    @Environment(\.colorScheme) private var colorScheme
    @Environment(\.openURL) private var openURL
    @Bindable var store: CompanionStore

    private var palette: OztonPalette {
        OztonPalette(colorScheme: colorScheme, accent: store.selectedAccent)
    }

    var body: some View {
        NavigationStack {
            ZStack {
                palette.bg.ignoresSafeArea()

                if store.isPreviewing {
                    activeScannerLayout
                } else {
                    readyOrPermissionLayout
                }
            }
            .navigationTitle("Field Scanner")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .topBarTrailing) {
                    connectionPill
                }
            }
            .onAppear {
                store.refreshCameraAvailability()
            }
        }
    }

    // MARK: - Active Full-Screen Scanner

    private var activeScannerLayout: some View {
        TimelineView(.periodic(from: .now, by: 0.25)) { timeline in
            let isFresh = store.isCurrentPoseFresh(now: timeline.date)
            VStack(spacing: 0) {
                ZStack {
                    Color.black
                    CameraPreviewLayerView(session: store.captureService.session) { orientation in
                        store.updateInterfaceOrientation(orientation)
                    }
                    FieldOverlayCanvas(
                        frame: store.liveFrame,
                        fieldMap: store.fieldMap,
                        showFieldBoundary: store.showFieldBoundary,
                        isPoseFresh: isFresh,
                        accentColor: palette.accent
                    )
                }
                .overlay(alignment: .top) {
                    topStatusStrip(now: timeline.date, isFresh: isFresh)
                        .padding(10)
                }
                .frame(maxWidth: .infinity, maxHeight: .infinity)

                bottomHUDPanel(now: timeline.date, isFresh: isFresh)
            }
        }
    }

    private func topStatusStrip(now: Date, isFresh: Bool) -> some View {
        HStack(spacing: 8) {
            poseStatusBadge(isFresh: isFresh)

            if let outlines = store.liveFrame?.analysis.outlines {
                let gpsIDs = outlines.filter { $0.kind == .gps }.map(\.id).sorted()
                ForEach(gpsIDs, id: \.self) { id in
                    Text("GPS \(id)")
                        .font(.caption2.bold().monospaced())
                        .padding(.horizontal, 7)
                        .padding(.vertical, 3)
                        .foregroundStyle(palette.bg)
                        .background(palette.accent, in: Capsule())
                }
            }

            Spacer(minLength: 4)

            if store.publisher.isPublishing {
                Label("LIVE", systemImage: "dot.radiowaves.left.and.right")
                    .font(.caption2.bold().monospaced())
                    .padding(.horizontal, 8)
                    .padding(.vertical, 4)
                    .foregroundStyle(.white)
                    .background(palette.red, in: Capsule())
                    .accessibilityLabel("Streaming live to Ozton Hub")
            }
        }
    }

    private func poseStatusBadge(isFresh: Bool) -> some View {
        let (title, icon, tint): (String, String, Color) = {
            guard let frame = store.liveFrame else {
                return ("Starting…", "camera.metering.center.weighted", palette.dim)
            }
            if frame.analysis.pose != nil {
                return isFresh
                    ? ("Localized", "checkmark.circle.fill", palette.green)
                    : ("Stale Pose", "clock.badge.exclamationmark", palette.red)
            }
            switch frame.analysis.status {
            case .noCalibration:
                return ("No Intrinsics", "camera.aperture", palette.yellow)
            case .metalUnavailable:
                return ("GPU Unavailable", "exclamationmark.triangle.fill", palette.red)
            default:
                return ("No Fix", "scope", palette.yellow)
            }
        }()

        return Label(title, systemImage: icon)
            .font(.caption.weight(.semibold))
            .padding(.horizontal, 9)
            .padding(.vertical, 5)
            .foregroundStyle(tint)
            .background(palette.deep.opacity(0.86), in: Capsule())
            .overlay(Capsule().strokeBorder(tint.opacity(0.6), lineWidth: 1))
    }

    private func bottomHUDPanel(now: Date, isFresh: Bool) -> some View {
        VStack(alignment: .leading, spacing: 10) {
            if let pose = store.liveFrame?.analysis.pose, isFresh {
                let headingDeg = pose.headingRad * 180.0 / .pi
                HStack(spacing: 6) {
                    OztonMetricTile(
                        label: "Right (X)",
                        value: String(format: "%+.2f m", pose.xM),
                        valueColor: palette.text,
                        palette: palette
                    )
                    OztonMetricTile(
                        label: "Fwd (Y)",
                        value: String(format: "%+.2f m", pose.yM),
                        valueColor: palette.text,
                        palette: palette
                    )
                    OztonMetricTile(
                        label: "Height (Z)",
                        value: String(format: "%.2f m", pose.zM),
                        valueColor: palette.text,
                        palette: palette
                    )
                    OztonMetricTile(
                        label: "Heading",
                        value: String(format: "%+.1f°", headingDeg),
                        valueColor: palette.accent,
                        palette: palette
                    )
                }
            } else {
                HStack(spacing: 8) {
                    Image(systemName: "viewfinder")
                        .foregroundStyle(palette.yellow)
                    VStack(alignment: .leading, spacing: 2) {
                        Text(store.liveFrame?.analysis.pose != nil ? "Pose Stale" : "No Fix")
                            .font(.subheadline.weight(.semibold))
                            .foregroundStyle(palette.text)
                        Text(noFixExplanation)
                            .font(.caption)
                            .foregroundStyle(palette.dim)
                            .lineLimit(2)
                    }
                    Spacer()
                }
                .padding(.horizontal, 10)
                .padding(.vertical, 8)
                .background(palette.raised, in: RoundedRectangle(cornerRadius: 6))
                .overlay(RoundedRectangle(cornerRadius: 6).strokeBorder(palette.border, lineWidth: 1))
            }

            if store.showTelemetryHUD, let metrics = store.liveFrame?.metrics {
                let ageMs = max(0, now.timeIntervalSince(metrics.capturedAt) * 1000.0)
                HStack(spacing: 12) {
                    telemetryItem("FPS", String(format: "%.1f", metrics.analyzedFPS))
                    telemetryItem("GPU", String(format: "%.1f ms", metrics.gpuTimeMs))
                    telemetryItem("Age", String(format: "%.0f ms", ageMs))
                    telemetryItem("Drops", "\(metrics.droppedFrames)")
                    if let pose = store.liveFrame?.analysis.pose, isFresh {
                        telemetryItem("RMSE", String(format: "%.2f px", pose.reprojectionRMSEPx))
                    }
                    Spacer()
                }
                .font(.caption2.monospacedDigit())
                .foregroundStyle(palette.dim)
            }

            HStack(spacing: 8) {
                Button("Stop", systemImage: "stop.fill", role: .destructive) {
                    store.stopCameraPreview()
                }
                .buttonStyle(.bordered)
                .controlSize(.small)

                Toggle("Boundary", isOn: $store.showFieldBoundary)
                    .toggleStyle(.button)
                    .controlSize(.small)
                    .tint(palette.accent)

                Spacer()

                if store.isConnected {
                    if store.publisher.isPublishing {
                        Button("Stop Stream", systemImage: "antenna.radiowaves.left.and.right.slash") {
                            store.stopStreamingToHub()
                        }
                        .buttonStyle(.borderedProminent)
                        .tint(palette.red)
                        .controlSize(.small)
                    } else {
                        Button("Stream to Hub", systemImage: "antenna.radiowaves.left.and.right") {
                            Task { await store.startCameraPublishing() }
                        }
                        .buttonStyle(.borderedProminent)
                        .tint(palette.accent)
                        .foregroundStyle(palette.bg)
                        .controlSize(.small)
                    }
                } else {
                    Label("Local Only", systemImage: "lock.shield")
                        .font(.caption.weight(.medium))
                        .foregroundStyle(palette.dim)
                        .accessibilityLabel("Local scanning only. Connect a Hub in the Hub tab to stream.")
                }
            }
        }
        .padding(.horizontal, 12)
        .padding(.vertical, 10)
        .background(palette.panel)
        .overlay(alignment: .top) {
            Rectangle().fill(palette.border).frame(height: 1)
        }
    }

    private func telemetryItem(_ label: String, _ value: String) -> some View {
        HStack(spacing: 3) {
            Text(label)
                .foregroundStyle(palette.dimmer)
            Text(value)
                .foregroundStyle(palette.text)
        }
    }

    private var noFixExplanation: String {
        guard let frame = store.liveFrame else {
            return "Aim at two adjacent VEX GPS field walls."
        }
        if frame.analysis.pose != nil {
            return "Last localized pose is older than 0.5 s."
        }
        switch frame.analysis.status {
        case .noCalibration:
            return "Waiting for live calibrated camera intrinsics from iOS."
        case .ambiguous:
            return "Multiple conflicting pose hypotheses; reposition to see two clear walls."
        case .metalUnavailable:
            return "Metal GPU vision pipeline is unavailable on this device."
        default:
            return "Aim at two adjacent VEX GPS walls for a calibrated 3D pose."
        }
    }

    // MARK: - Pre-Launch / Permission Layout

    private var readyOrPermissionLayout: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 18) {
                VStack(alignment: .leading, spacing: 6) {
                    OztonEyebrow(text: "Ozton Hub · Optical GPS", palette: palette)
                    Text("Field Scanner")
                        .font(.largeTitle.weight(.bold))
                        .foregroundStyle(palette.text)
                    Text("Point the rear camera at the VEX field walls to detect stock GPS strips, project the field boundary, and solve live calibrated camera pose on Metal. Works completely offline.")
                        .font(.subheadline)
                        .foregroundStyle(palette.dim)
                }

                VStack(alignment: .leading, spacing: 12) {
                    HStack {
                        Label(store.cameraAvailability.statusLabel, systemImage: "camera.viewfinder")
                            .font(.headline)
                            .foregroundStyle(palette.text)
                        Spacer()
                        Text(store.isConnected ? "Hub Connected" : "Offline Ready")
                            .font(.caption.weight(.semibold))
                            .padding(.horizontal, 8)
                            .padding(.vertical, 4)
                            .foregroundStyle(store.isConnected ? palette.green : palette.accent)
                            .background(palette.raised, in: Capsule())
                    }

                    Text(store.cameraAvailability.detailMessage)
                        .font(.footnote)
                        .foregroundStyle(palette.dim)

                    if let note = store.cameraStatusNote {
                        Text(note)
                            .font(.footnote)
                            .foregroundStyle(palette.yellow)
                    }

                    if store.cameraAvailability.shouldOfferSettingsLink {
                        Button("Open iOS Settings", systemImage: "gear") {
                            if let url = URL(string: UIApplication.openSettingsURLString) {
                                openURL(url)
                            }
                        }
                        .buttonStyle(.borderedProminent)
                        .tint(palette.accent)
                        .foregroundStyle(palette.bg)
                    } else {
                        Button {
                            Task { await store.startCameraPreview() }
                        } label: {
                            HStack {
                                if store.isCameraStarting {
                                    ProgressView().controlSize(.small)
                                } else {
                                    Image(systemName: "viewfinder")
                                }
                                Text(store.isCameraStarting ? "Starting Camera…" : "Start Field Scanner")
                                    .fontWeight(.semibold)
                            }
                            .frame(maxWidth: .infinity)
                            .padding(.vertical, 4)
                        }
                        .buttonStyle(.borderedProminent)
                        .tint(palette.accent)
                        .foregroundStyle(palette.bg)
                        .disabled(!store.canStartCamera)
                    }
                }
                .padding(16)
                .background(palette.panel, in: RoundedRectangle(cornerRadius: 10))
                .overlay(
                    RoundedRectangle(cornerRadius: 10)
                        .strokeBorder(palette.border, lineWidth: 1)
                )

                VStack(alignment: .leading, spacing: 8) {
                    OztonEyebrow(text: "Privacy & Transmission", palette: palette)
                    Label("Local GPU scanning never sends video or pose data.", systemImage: "cpu")
                        .font(.footnote)
                        .foregroundStyle(palette.dim)
                    Label("Live streaming requires both a connected Hub and tapping Stream to Hub.", systemImage: "network")
                        .font(.footnote)
                        .foregroundStyle(palette.dim)
                }
                .padding(14)
                .frame(maxWidth: .infinity, alignment: .leading)
                .background(palette.panel, in: RoundedRectangle(cornerRadius: 10))
                .overlay(
                    RoundedRectangle(cornerRadius: 10)
                        .strokeBorder(palette.border, lineWidth: 1)
                )
            }
            .padding(16)
        }
    }

    private var connectionPill: some View {
        Label(store.connectionState.badgeTitle, systemImage: store.isConnected ? "checkmark.circle.fill" : "bolt.slash")
            .font(.caption.weight(.semibold))
            .foregroundStyle(store.isConnected ? palette.green : palette.dim)
    }
}
