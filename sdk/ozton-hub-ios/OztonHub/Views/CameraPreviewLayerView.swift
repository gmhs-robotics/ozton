import AVFoundation
import ImageIO
import SwiftUI
import UIKit

/// Hardware-backed `AVCaptureVideoPreviewLayer` view for zero-copy 60 FPS live camera preview.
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

        override init(frame: CGRect) {
            super.init(frame: frame)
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

        @available(*, unavailable)
        required init?(coder: NSCoder) {
            fatalError("init(coder:) has not been implemented")
        }

        deinit {
            if let observer = orientationObserver {
                NotificationCenter.default.removeObserver(observer)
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
