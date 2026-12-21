import SwiftUI
import UIKit

/// Pushed live Field scan screen per Ozton Design Contract v2.1 Plate 2 & §07.
/// Hides the tab bar, retains Back + global Hub status, requests camera access on entry,
/// works 100% offline, and gates explicit fresh `Send pose` on connected + valid + fresh + idle.
struct FieldScannerView: View {
    @Environment(\.colorScheme) private var colorScheme
    @Environment(\.dismiss) private var dismiss
    @Environment(\.openURL) private var openURL
    @Bindable var store: CompanionStore

    private var palette: OztonPalette {
        OztonPalette(colorScheme: colorScheme, accent: store.selectedAccent)
    }

    var body: some View {
        ZStack {
            palette.bg.ignoresSafeArea()

            switch store.cameraAvailability {
            case .denied, .restricted:
                permissionDeniedView
            case .unavailable:
                cameraUnavailableView
            case .availableNotDetermined, .availableAuthorized:
                scannerWorkspace
            }
        }
        .navigationTitle("Field scan")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar(.hidden, for: .tabBar)
        .toolbar {
            ToolbarItem(placement: .topBarTrailing) {
                Button(store.connectionState.badgeTitle) {
                    store.isHubSheetPresented = true
                }
                .font(.subheadline)
                .foregroundStyle(store.isConnected ? palette.green : palette.muted)
                .accessibilityLabel("Hub status: \(store.connectionState.badgeTitle)")
            }
        }
        .task {
            UIApplication.shared.isIdleTimerDisabled = true
            await store.startCameraPreview()
        }
        .onDisappear {
            UIApplication.shared.isIdleTimerDisabled = false
            store.stopCameraPreview()
        }
    }

    // MARK: - Live Scanner Workspace (Portrait & Landscape Adaptive)

    private var scannerWorkspace: some View {
        GeometryReader { geo in
            let isLandscape = geo.size.width > geo.size.height && geo.size.width >= 560
            TimelineView(.periodic(from: .now, by: 0.25)) { timeline in
                let isFresh = store.isCurrentPoseFresh(now: timeline.date)
                if isLandscape {
                    HStack(spacing: 0) {
                        cameraStage(isFresh: isFresh)
                            .frame(width: geo.size.width * 0.56)
                        ScrollView {
                            summaryColumn(now: timeline.date, isFresh: isFresh)
                                .padding(16)
                        }
                        .frame(maxWidth: .infinity, maxHeight: .infinity)
                        .background(palette.bg)
                    }
                } else {
                    VStack(spacing: 0) {
                        cameraStage(isFresh: isFresh)
                            .frame(maxWidth: .infinity)
                            .frame(height: max(260, geo.size.height * 0.56))
                        ScrollView {
                            summaryColumn(now: timeline.date, isFresh: isFresh)
                                .padding(16)
                        }
                        .frame(maxWidth: .infinity, maxHeight: .infinity)
                        .background(palette.bg)
                    }
                }
            }
        }
    }

    private func cameraStage(isFresh: Bool) -> some View {
        ZStack {
            Color(hex: 0x0C0D10)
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
            Text("Observed  ━━     Inferred  ┄┄")
                .font(.caption.weight(.semibold))
                .foregroundStyle(Color(hex: 0xECECEE))
                .padding(.horizontal, 12)
                .padding(.vertical, 6)
                .background(Color(hex: 0x0C0D10, alpha: 0.72), in: Capsule())
                .padding(.top, 10)
                .accessibilityLabel("Solid lines show observed GPS strips. Dashed lines show inferred field edges.")
        }
    }

    private func summaryColumn(now: Date, isFresh: Bool) -> some View {
        let gpsCount = store.liveFrame?.analysis.outlines.filter { $0.kind == .gps }.count ?? 0
        let pose = isFresh ? store.liveFrame?.analysis.pose : nil

        return VStack(alignment: .leading, spacing: 14) {
            // Headline state per v2.1 §07
            Text(stateHeadline(pose: pose, gpsCount: gpsCount, isFresh: isFresh))
                .font(.title2.weight(.bold))
                .foregroundStyle(palette.text)

            // Key readings (Heading + X/Y in chosen units, or "—" with Accessible "Unavailable")
            VStack(spacing: 8) {
                readingRow(
                    label: "Heading",
                    value: pose.map { String(format: "%.1f°", $0.headingRad * 180.0 / .pi) } ?? "—",
                    unavailable: pose == nil
                )
                readingRow(
                    label: "Position",
                    value: pose.map {
                        "\(store.selectedUnits.formatLength(meters: $0.xM)), \(store.selectedUnits.formatLength(meters: $0.yM))"
                    } ?? "—",
                    unavailable: pose == nil
                )
            }

            // Actionable guidance or send status
            Text(guidanceMessage(pose: pose, gpsCount: gpsCount, isFresh: isFresh))
                .font(.body)
                .foregroundStyle(palette.muted)

            tripodReferenceSection

            if store.isRecordingDiagnostics {
                HStack(spacing: 8) {
                    Circle()
                        .fill(Color.red)
                        .frame(width: 8, height: 8)
                    Text(
                        store.diagnosticsCapped
                            ? "Diagnostics capped (\(store.recordedDiagnosticFrames) frames)"
                            : "Recording diagnostics (\(store.recordedDiagnosticFrames) frames)"
                    )
                    .font(.caption.monospacedDigit())
                    .foregroundStyle(palette.muted)
                    Spacer()
                    Button("Stop") {
                        store.setDiagnosticsRecordingEnabled(false)
                    }
                    .font(.caption.weight(.semibold))
                    .buttonStyle(.bordered)
                }
            }

            if store.showTelemetryHUD, let metrics = store.liveFrame?.metrics {
                let ageMs = max(0, now.timeIntervalSince(metrics.capturedAt) * 1000.0)
                VStack(alignment: .leading, spacing: 4) {
                    HStack(spacing: 12) {
                        Text(String(format: "%.1f FPS", metrics.analyzedFPS))
                        Text(String(format: "GPU %.1f ms", metrics.gpuTimeMs))
                        Text(String(format: "Cmd %.1f ms", metrics.commandTimeMs))
                        Text(String(format: "Age %.0f ms", ageMs))
                        Text("Drops \(metrics.droppedFrames)")
                    }
                    Text("\(metrics.frameWidth)×\(metrics.frameHeight)")
                }
                .font(.caption.monospacedDigit())
                .foregroundStyle(palette.dim)
            }

            // Bottom action group per v2.1 Plate 2 & §07
            if !store.isConnected {
                Button("Connect to Hub") {
                    store.isHubSheetPresented = true
                }
                .buttonStyle(OztonPrimaryButtonStyle(palette: palette))
            } else {
                HStack(spacing: 8) {
                    Button(store.publisher.isPublishing ? "Stop stream" : "Stream") {
                        if store.publisher.isPublishing {
                            store.stopStreamingToHub()
                        } else {
                            Task { await store.startCameraPublishing() }
                        }
                    }
                    .buttonStyle(OztonSecondaryButtonStyle(palette: palette))

                    Button {
                        Task { await store.sendCurrentPose() }
                    } label: {
                        if store.sendPoseState == .sending {
                            HStack(spacing: 8) {
                                ProgressView().controlSize(.small)
                                Text("Sending…")
                            }
                        } else {
                            Text("Send pose")
                        }
                    }
                    .buttonStyle(OztonPrimaryButtonStyle(palette: palette))
                    .disabled(!store.canSendPose(now: now))
                }
            }
        }
    }

    private var tripodReferenceSection: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Text("Tripod reference")
                    .font(.subheadline.weight(.semibold))
                    .foregroundStyle(palette.text)
                Spacer()
                switch store.tripodLockState {
                case .unlocked:
                    Button("Lock tripod") { store.lockTripod() }
                        .font(.caption.weight(.semibold))
                        .buttonStyle(.borderedProminent)
                        .tint(palette.accent)
                        .disabled(!store.canLockTripod)
                case .locked:
                    Button("Unlock") { store.unlockTripod() }
                        .font(.caption.weight(.semibold))
                        .buttonStyle(.bordered)
                case .invalidated:
                    Button("Re-lock") { store.lockTripod() }
                        .font(.caption.weight(.semibold))
                        .buttonStyle(.borderedProminent)
                        .tint(palette.accent)
                        .disabled(!store.canLockTripod)
                }
            }

            switch store.tripodLockState {
            case .unlocked:
                Text("Lock a stationary tripod on GPS walls to measure a robot chassis tag (#\(store.tripodConfig.tagID)) independently of MCL.")
                    .font(.caption)
                    .foregroundStyle(palette.muted)
                DisclosureGroup("Chassis tag setup") {
                    VStack(alignment: .leading, spacing: 6) {
                        Stepper("Tag ID: \(store.tripodConfig.tagID)", value: $store.tripodConfig.tagID, in: 200...255)
                        HStack {
                            Text("Size (mm)")
                            Spacer()
                            TextField(
                                "152.4",
                                value: Binding(
                                    get: { store.tripodConfig.tagSizeM * 1000.0 },
                                    set: { store.tripodConfig.tagSizeM = $0 / 1000.0 }
                                ),
                                format: .number.precision(.fractionLength(0...1))
                            )
                            .keyboardType(.decimalPad)
                            .multilineTextAlignment(.trailing)
                            .frame(width: 72)
                        }
                        HStack {
                            Text("Offset R / F (mm)")
                            Spacer()
                            TextField(
                                "0",
                                value: Binding(
                                    get: { store.tripodConfig.mountRightM * 1000.0 },
                                    set: { store.tripodConfig.mountRightM = $0 / 1000.0 }
                                ),
                                format: .number.precision(.fractionLength(0...1))
                            )
                            .keyboardType(.numbersAndPunctuation)
                            .multilineTextAlignment(.trailing)
                            .frame(width: 56)
                            TextField(
                                "0",
                                value: Binding(
                                    get: { store.tripodConfig.mountForwardM * 1000.0 },
                                    set: { store.tripodConfig.mountForwardM = $0 / 1000.0 }
                                ),
                                format: .number.precision(.fractionLength(0...1))
                            )
                            .keyboardType(.numbersAndPunctuation)
                            .multilineTextAlignment(.trailing)
                            .frame(width: 56)
                        }
                    }
                    .font(.caption.monospacedDigit())
                    .foregroundStyle(palette.muted)
                    .padding(.top, 4)
                }
                .font(.caption.weight(.medium))
                .foregroundStyle(palette.muted)

            case .locked:
                if let ref = store.lastRobotReference {
                    readingRow(
                        label: "Robot #\(ref.tagID)",
                        value: "\(store.selectedUnits.formatLength(meters: ref.xM)), \(store.selectedUnits.formatLength(meters: ref.yM)) · \(String(format: "%.1f°", ref.headingRad * 180.0 / .pi))",
                        unavailable: false
                    )
                    Text(String(format: "Locked tripod · conf %.2f · %.2f px RMSE", ref.confidence, ref.reprojectionRMSEPx))
                        .font(.caption.monospacedDigit())
                        .foregroundStyle(palette.muted)
                } else {
                    Text("Tripod locked — waiting for unique robot tag #\(store.tripodConfig.tagID).")
                        .font(.caption)
                        .foregroundStyle(palette.muted)
                }

            case .invalidated(let reason):
                Text(reason)
                    .font(.caption.weight(.medium))
                    .foregroundStyle(Color.orange)
            }
        }
        .padding(10)
        .background(palette.panel, in: RoundedRectangle(cornerRadius: 10))
    }

    private func readingRow(label: String, value: String, unavailable: Bool) -> some View {
        HStack {
            Text(label)
                .font(.body)
                .foregroundStyle(palette.muted)
            Spacer()
            Text(value)
                .font(.headline.monospacedDigit())
                .foregroundStyle(unavailable ? palette.dim : palette.text)
                .accessibilityLabel(unavailable ? "\(label) unavailable" : "\(label) \(value)")
        }
    }

    private func stateHeadline(pose: GpsPoseEstimate?, gpsCount: Int, isFresh: Bool) -> String {
        if let pose {
            let wallLabel = pose.stripIDs.count == 1 ? "1 wall" : "\(pose.stripIDs.count) walls"
            return "Field located (\(wallLabel))"
        }
        if store.liveFrame?.analysis.pose != nil && !isFresh {
            return "Pose stale"
        }
        let analysis = store.liveFrame?.analysis
        switch analysis?.status {
        case .noCalibration:
            return "Intrinsics unavailable"
        case .ambiguous:
            return "Ambiguous strip or camera pose"
        case .metalUnavailable:
            return "Metal unavailable"
        case .noSupport, .localized, .none:
            return analysis?.diagnosticReason.rawValue ?? "No GPS strip decoded"
        }
    }

    private func guidanceMessage(pose: GpsPoseEstimate?, gpsCount: Int, isFresh: Bool) -> String {
        if let pose {
            let quality = String(format: "%.2f px RMSE", pose.reprojectionRMSEPx)
            if !store.isConnected {
                return "Local only (\(quality)). Connect to send this pose."
            }
            if !store.isPoseMapMatched {
                return "Phone and Hub field maps do not match."
            }
            switch store.sendPoseState {
            case .acknowledged:
                return "Pose acknowledged by Hub (\(quality))."
            case .failed(let reason):
                return reason
            case .sending:
                return "Waiting for Hub acknowledgment…"
            case .idle:
                return "Connected (\(quality)). Tap Send pose to share this calibrated frame."
            }
        }
        if store.liveFrame?.analysis.pose != nil && !isFresh {
            return "Tracking paused or stale. Aim at any VEX GPS wall strip to reacquire."
        }
        let analysis = store.liveFrame?.analysis
        switch analysis?.status {
        case .noCalibration:
            return gpsCount > 0
                ? "GPS strip outlined; waiting for live camera intrinsics from iOS."
                : "Waiting for live camera intrinsics from iOS."
        case .ambiguous:
            return "Strip code is ambiguous. Show a longer or clearer section of the GPS strip."
        case .metalUnavailable:
            return "Metal vision pipeline is unavailable on this device."
        case .noSupport, .localized, .none:
            if gpsCount > 0 {
                return "GPS strip outlined — move closer or square up slightly to resolve 3D pose."
            }
            return "Point the camera at any section of a stock VEX GPS wall strip."
        }
    }

    // MARK: - Permission Denied / Unavailable

    private var permissionDeniedView: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Camera access required")
                .font(.title2.weight(.bold))
                .foregroundStyle(palette.text)
            Text("Ozton Hub uses the rear camera in Field scan to read stock VEX GPS wall strips locally on this iPhone. Nothing is sent unless you connect to a Hub and choose to send.")
                .font(.body)
                .foregroundStyle(palette.muted)
            HStack(spacing: 8) {
                Button("Back") { dismiss() }
                    .buttonStyle(OztonSecondaryButtonStyle(palette: palette))
                Button("Open Settings") {
                    if let url = URL(string: UIApplication.openSettingsURLString) {
                        openURL(url)
                    }
                }
                .buttonStyle(OztonPrimaryButtonStyle(palette: palette))
            }
        }
        .padding(24)
    }

    private var cameraUnavailableView: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Camera unavailable")
                .font(.title2.weight(.bold))
                .foregroundStyle(palette.text)
            Text(store.cameraAvailability.detailMessage)
                .font(.body)
                .foregroundStyle(palette.muted)
            Button("Back") { dismiss() }
                .buttonStyle(OztonSecondaryButtonStyle(palette: palette))
        }
        .padding(24)
    }
}
