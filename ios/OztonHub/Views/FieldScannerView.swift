import AVFoundation
import ImageIO
import SwiftUI
import UIKit

/// Pushed live Field scan screen per Ozton Design Contract v2.1 Plate 2 & §07.
/// Hides the tab bar, retains Back + global Hub status, requests camera access on entry,
/// works 100% offline, and gates explicit fresh `Send pose` on connected + valid + fresh + idle.
struct FieldScannerView: View {
    @Environment(\.oztonPalette) private var palette
    @Environment(\.dismiss) private var dismiss
    @Environment(\.openURL) private var openURL
    @Bindable var store: CompanionStore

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
            TimelineView(.periodic(from: .now, by: 0.10)) { timeline in
                let now = max(timeline.date, Date())
                let snapshot = store.overlay.snapshot(at: now)
                if isLandscape {
                    HStack(spacing: 0) {
                        cameraStage(snapshot: snapshot)
                            .frame(width: geo.size.width * 0.56)
                        ScrollView {
                            summaryColumn(now: now, snapshot: snapshot)
                                .padding(16)
                        }
                        .frame(maxWidth: .infinity, maxHeight: .infinity)
                        .background(palette.bg)
                    }
                } else {
                    VStack(spacing: 0) {
                        cameraStage(snapshot: snapshot)
                            .frame(maxWidth: .infinity)
                            .frame(height: max(260, geo.size.height * 0.56))
                        ScrollView {
                            summaryColumn(now: now, snapshot: snapshot)
                                .padding(16)
                        }
                        .frame(maxWidth: .infinity, maxHeight: .infinity)
                        .background(palette.bg)
                    }
                }
            }
        }
    }

    private func cameraStage(snapshot: ScannerOverlayState.Snapshot?) -> some View {
        ZStack {
            Color(hex: 0x0C0D10)
            CameraPreviewLayerView(session: store.captureService.session) { orientation in
                store.updateInterfaceOrientation(orientation)
            }
            FieldOverlayCanvas(
                snapshot: snapshot,
                field: store.fieldGeometry,
                showFieldBoundary: store.showFieldBoundary,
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
                .accessibilityLabel("Solid lines show observed GPS sections. Dashed lines show mapped strip and field edges.")
        }
    }

    private func summaryColumn(now: Date, snapshot: ScannerOverlayState.Snapshot?) -> some View {
        let seesStrip = snapshot?.outlines.contains { $0.kind == .gps } ?? false
        let pose: GpsPoseEstimate? = switch store.tripodState {
        case .locked(let lock): lock.pose
        case .invalidated: nil
        case .idle, .calibrating: snapshot?.pose
        }
        let isStale = !store.isTripodTrackingLocked
            && store.liveFrame?.analysis.pose != nil
            && !store.isCurrentPoseFresh(now: now)

        return VStack(alignment: .leading, spacing: 14) {
            // Headline state per v2.1 §07
            Text(stateHeadline(pose: pose, isStale: isStale, now: now))
                .font(.title2.weight(.bold))
                .foregroundStyle(palette.text)

            actionButtons(now: now)

            // Key readings (Heading + X/Y in chosen units, or "—" with Accessible "Unavailable")
            VStack(spacing: 8) {
                readingRow(
                    label: "Camera heading",
                    value: pose.map { String(format: "%.1f°", $0.headingRad * 180.0 / .pi) } ?? "—",
                    unavailable: pose == nil
                )
                readingRow(
                    label: "Camera position",
                    value: pose.map {
                        "\(store.selectedUnits.formatLength(meters: $0.xM)), \(store.selectedUnits.formatLength(meters: $0.yM))"
                    } ?? "—",
                    unavailable: pose == nil
                )
            }

            // Actionable guidance or send status
            Text(guidanceMessage(pose: pose, seesStrip: seesStrip, isStale: isStale))
                .font(.body)
                .foregroundStyle(palette.muted)

            TripodCalibrationCard(
                state: store.tripodState,
                units: store.selectedUnits,
                motionAvailable: store.isCameraMotionAvailable
            )

            RobotTagReferenceView(store: store, now: now)
                .padding(10)
                .frame(maxWidth: .infinity, alignment: .leading)
                .background(palette.panel, in: RoundedRectangle(cornerRadius: 10))

            if let profile = store.captureProfile {
                VStack(alignment: .leading, spacing: 2) {
                    Text(captureModeLabel(profile: profile))
                        .font(.caption.monospacedDigit())
                        .foregroundStyle(palette.muted)
                    if let metrics = store.liveFrame?.metrics {
                        Text(cadenceLabel(metrics: metrics))
                            .font(.caption.monospacedDigit())
                            .foregroundStyle(palette.dim)
                    }
                }
            }
            if let note = store.cameraStatusNote {
                Text(note)
                    .font(.caption)
                    .foregroundStyle(palette.muted)
            }

            if store.showTelemetryHUD, let metrics = store.liveFrame?.metrics {
                let ageMs = max(0, now.timeIntervalSince(metrics.capturedAt) * 1000.0)
                VStack(alignment: .leading, spacing: 4) {
                    Text(String(format: "GPU %.1f ms • Total %.1f ms • Age %.0f ms", metrics.gpuTimeMs, metrics.totalTimeMs, ageMs))
                    Text("Drops \(metrics.droppedFrames) • Busy skips \(metrics.delivery?.skippedFrames ?? 0)")
                    Text("Analyzing \(metrics.frameWidth)×\(metrics.frameHeight)")
                }
                .font(.caption.monospacedDigit())
                .foregroundStyle(palette.dim)
            }

        }
    }

    @ViewBuilder
    private func actionButtons(now: Date) -> some View {
        switch store.tripodState {
        case .calibrating:
            Button("Cancel") {
                store.cancelTripodCalibration()
            }
            .buttonStyle(OztonSecondaryButtonStyle(palette: palette))

        case .locked:
            if !store.isConnected {
                VStack(spacing: 8) {
                    Button("Re-scan") {
                        Task { await store.startTripodCalibration() }
                    }
                    .buttonStyle(OztonPrimaryButtonStyle(palette: palette))
                    Button("Connect to Hub") {
                        store.isHubSheetPresented = true
                    }
                    .buttonStyle(OztonSecondaryButtonStyle(palette: palette))
                }
            } else {
                HStack(spacing: 8) {
                    Button("Re-scan") {
                        Task { await store.startTripodCalibration() }
                    }
                    .buttonStyle(OztonSecondaryButtonStyle(palette: palette))

                    if store.publisher.isPublishing {
                        Button("Stop sharing") {
                            store.stopStreamingToHub()
                        }
                        .buttonStyle(OztonSecondaryButtonStyle(palette: palette))
                    } else {
                        Button("Share live pose") {
                            Task { await store.startCameraPublishing() }
                        }
                        .buttonStyle(OztonPrimaryButtonStyle(palette: palette))
                    }
                }
            }

        case .invalidated:
            VStack(spacing: 8) {
                Button("Re-scan & Lock GPS") {
                    Task { await store.startTripodCalibration() }
                }
                .buttonStyle(OztonPrimaryButtonStyle(palette: palette))
                if !store.isConnected {
                    Button("Connect to Hub") {
                        store.isHubSheetPresented = true
                    }
                    .buttonStyle(OztonSecondaryButtonStyle(palette: palette))
                }
            }

        case .idle:
            VStack(spacing: 8) {
                Button("Scan & Lock GPS") {
                    Task { await store.startTripodCalibration() }
                }
                .buttonStyle(OztonPrimaryButtonStyle(palette: palette))
                .disabled(!store.isPreviewing)

                if !store.isConnected {
                    Button("Connect to Hub") {
                        store.isHubSheetPresented = true
                    }
                    .buttonStyle(OztonSecondaryButtonStyle(palette: palette))
                } else {
                    HStack(spacing: 8) {
                        Button(store.publisher.isPublishing ? "Stop sharing" : "Share live pose") {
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
                        .buttonStyle(OztonSecondaryButtonStyle(palette: palette))
                        .disabled(!store.canSendPose(now: now))
                    }
                }
            }
        }
    }

    private func captureModeLabel(profile: CameraCaptureProfile) -> String {
        switch store.capturePreference {
        case .automatic: "Capture \(profile.label) · Auto"
        case .explicit: "Capture \(profile.label) · Fixed"
        }
    }

    private func cadenceLabel(metrics: ScannerMetrics) -> String {
        if let delivered = metrics.delivery?.deliveredFPS {
            return String(format: "Delivered %.1f fps • Analysis %.1f fps", delivered, metrics.analyzedFPS)
        }
        return String(format: "Delivered measuring… • Analysis %.1f fps", metrics.analyzedFPS)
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

    private func stateHeadline(pose: GpsPoseEstimate?, isStale: Bool, now: Date) -> String {
        switch store.tripodState {
        case .calibrating:
            return "Calibrating GPS"
        case .locked:
            return "GPS locked · Tracking tags"
        case .invalidated:
            return "Calibration invalidated"
        case .idle:
            break
        }
        if let pose {
            let wallLabel = pose.stripIDs.count == 1 ? "1 wall" : "\(pose.stripIDs.count) walls"
            return "Field located (\(wallLabel))"
        }
        if isStale {
            return "Pose stale"
        }
        let analysis = store.liveFrame?.analysis
        if analysis == nil && (store.isPreviewing || store.isCameraStarting) { return "Starting camera" }
        if let last = store.lastLocalizedAt, (0..<0.5).contains(now.timeIntervalSince(last)) {
            return "Reacquiring field pose"
        }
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

    private func guidanceMessage(pose: GpsPoseEstimate?, seesStrip: Bool, isStale: Bool) -> String {
        switch store.tripodState {
        case .calibrating:
            return "Keep the phone steady on the tripod facing the VEX GPS wall strips."
        case .locked:
            if store.isConnected && store.publisher.isPublishing {
                return "Sharing with Hub. Re-scan if you move the phone."
            }
            if store.isConnected {
                return "GPS off. Tracking robot AprilTags with the locked pose."
            }
            return "GPS off. Tracking robot AprilTags locally. Connect to Hub to stream."
        case .invalidated(let reason):
            return reason.message
        case .idle:
            break
        }
        if let pose {
            let quality = String(format: "%.2f px RMSE", pose.reprojectionRMSEPx)
            if !store.isConnected {
                return "Local only (\(quality)). Connect to send this pose."
            }
            switch store.sendPoseState {
            case .acknowledged:
                return "Pose acknowledged by Hub (\(quality))."
            case .failed(let reason):
                return reason
            case .sending:
                return "Waiting for Hub acknowledgment…"
            case .idle:
                return "Connected (\(quality)). Send pose shares a fresh fix."
            }
        }
        if isStale {
            return "Tracking paused or stale. Aim at any VEX GPS wall strip to reacquire."
        }
        let analysis = store.liveFrame?.analysis
        switch analysis?.status {
        case .noCalibration:
            return seesStrip
                ? "GPS strip outlined; waiting for live camera intrinsics from iOS."
                : "Waiting for live camera intrinsics from iOS."
        case .ambiguous:
            return "Strip code is ambiguous. Show a longer or clearer section of the GPS strip."
        case .metalUnavailable:
            return "Metal vision pipeline is unavailable on this device."
        case .noSupport, .localized, .none:
            if seesStrip {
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
            Text("Ozton uses the rear camera in Field scan to read stock VEX GPS wall strips locally on this iPhone. Nothing is sent unless you connect to a Hub and choose to send.")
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

/// Hardware-backed `AVCaptureVideoPreviewLayer` view for zero-copy live camera preview.
/// Uses `.resizeAspect` so the full sensor field of view matches `FieldOverlayCanvas` 1:1.
struct CameraPreviewLayerView: UIViewRepresentable {
    let session: AVCaptureSession
    let onOrientationChange: (CGImagePropertyOrientation) -> Void

    func makeUIView(context: Context) -> PreviewHostView {
        let view = PreviewHostView()
        view.previewLayer.session = session
        view.previewLayer.videoGravity = .resizeAspect
        view.onOrientationChange = onOrientationChange
        view.syncOrientation()
        return view
    }

    func updateUIView(_ uiView: PreviewHostView, context: Context) {
        if uiView.previewLayer.session !== session {
            uiView.previewLayer.session = session
        }
        uiView.onOrientationChange = onOrientationChange
        uiView.syncOrientation()
    }

    final class PreviewHostView: UIView {
        var onOrientationChange: ((CGImagePropertyOrientation) -> Void)?
        private var lastReportedOrientation: CGImagePropertyOrientation?
        private var orientationObserver: NSObjectProtocol?

        override func didMoveToWindow() {
            super.didMoveToWindow()
            if window != nil {
                if orientationObserver == nil {
                    orientationObserver = NotificationCenter.default.addObserver(
                        forName: UIDevice.orientationDidChangeNotification,
                        object: nil,
                        queue: .main
                    ) { [weak self] _ in
                        MainActor.assumeIsolated {
                            self?.syncOrientation()
                        }
                    }
                }
                syncOrientation()
            } else if let observer = orientationObserver {
                NotificationCenter.default.removeObserver(observer)
                orientationObserver = nil
            }
        }

        override class var layerClass: AnyClass {
            AVCaptureVideoPreviewLayer.self
        }

        var previewLayer: AVCaptureVideoPreviewLayer {
            layer as! AVCaptureVideoPreviewLayer
        }

        override func layoutSubviews() {
            super.layoutSubviews()
            syncOrientation()
        }

        func syncOrientation() {
            let interfaceOrientation: UIInterfaceOrientation
            if #available(iOS 26.0, *) {
                interfaceOrientation = window?.windowScene?.effectiveGeometry.interfaceOrientation ?? .portrait
            } else {
                interfaceOrientation = window?.windowScene?.interfaceOrientation ?? .portrait
            }
            let (angle, imageOrientation): (CGFloat, CGImagePropertyOrientation) = switch interfaceOrientation {
            case .portrait: (90, .right)
            case .landscapeRight: (0, .up)
            case .landscapeLeft: (180, .down)
            case .portraitUpsideDown: (270, .left)
            default: (90, .right)
            }
            if let connection = previewLayer.connection, connection.isVideoRotationAngleSupported(angle) {
                if connection.videoRotationAngle != angle {
                    connection.videoRotationAngle = angle
                }
            }
            if lastReportedOrientation != imageOrientation {
                lastReportedOrientation = imageOrientation
                onOrientationChange?(imageOrientation)
            }
        }
    }
}
