@testable import OztonFieldCompanion
import CoreVideo
import Foundation
import ImageIO

/// Result of running on-device VEX GPS localization on a single frame or still image.
enum OpticalLocalizationOutcome: Equatable, Sendable {
    case localized(pose: GpsPoseEstimate, strips: [DecodedStripObservation])
    case recognizedUncalibrated(strips: [DecodedStripObservation], reason: String)
    case ambiguous(reason: String)
    case invalid(reason: String)
    case noStripDetected(reason: String)

    var statusLabel: String {
        switch self {
        case .localized(let pose, _):
            pose.isMultiWall ? "Localized (Multi-Wall)" : "Localized (Single-Wall)"
        case .recognizedUncalibrated:
            "Uncalibrated"
        case .ambiguous:
            "Ambiguous"
        case .invalid:
            "Invalid"
        case .noStripDetected:
            "No Strip"
        }
    }

    var detectedStrips: [DecodedStripObservation] {
        switch self {
        case .localized(_, let strips), .recognizedUncalibrated(let strips, _):
            strips
        case .ambiguous, .invalid, .noStripDetected:
            []
        }
    }

    var poseEstimate: GpsPoseEstimate? {
        if case .localized(let pose, _) = self {
            return pose
        }
        return nil
    }
}

/// High-level coordinator combining strip detection/decoding, intrinsics checks,
/// and calibrated PnP pose solving.
enum OpticalLocalizer {
    static func localize(
        pixelBuffer: CVPixelBuffer,
        orientation: CGImagePropertyOrientation = .up,
        intrinsics: CameraIntrinsics?
    ) -> OpticalLocalizationOutcome {
        guard let gray = try? GrayscaleImage.fromPixelBuffer(pixelBuffer, orientation: orientation) else {
            return .invalid(reason: "Failed to extract grayscale frame for GPS analysis.")
        }
        return localize(image: gray, intrinsics: intrinsics)
    }

    static func localize(
        image: GrayscaleImage,
        intrinsics: CameraIntrinsics?
    ) -> OpticalLocalizationOutcome {
        let strips = GpsStripDetector.detect(in: image)
        return solveFromStrips(strips, image: image, intrinsics: intrinsics)
    }

    /// Runs the exact same decoder and pose solver against one or more user-guided strip ROIs.
    static func localizeGuided(
        image: GrayscaleImage,
        rois: [StripSegmentROI],
        intrinsics: CameraIntrinsics?
    ) -> OpticalLocalizationOutcome {
        guard !rois.isEmpty else {
            return .noStripDetected(reason: "Place endpoints along a visible GPS strip.")
        }
        var decoded = [DecodedStripObservation]()
        var ambiguousReason: String?
        var lastRejection: String?

        for roi in rois {
            switch GpsStripDecoder.decode(image: image, roi: roi) {
            case .decoded(let obs):
                decoded.append(obs)
            case .ambiguous(let match, _):
                ambiguousReason = "Ambiguous match on strip #\(match.stripID) col \(match.startColumn) (margin \(match.marginBits) bits)."
            case .rejected(let reason):
                lastRejection = reason
            }
        }

        if !decoded.isEmpty {
            return solveFromStrips(decoded, image: image, intrinsics: intrinsics)
        }
        if let ambiguousReason {
            return .ambiguous(reason: ambiguousReason)
        }
        return .noStripDetected(reason: lastRejection ?? "No registered GPS strip matched the guided selection.")
    }

    static func solveFromStrips(
        _ strips: [DecodedStripObservation],
        image: GrayscaleImage,
        intrinsics: CameraIntrinsics?
    ) -> OpticalLocalizationOutcome {
        guard !strips.isEmpty else {
            return .noStripDetected(reason: "No verified VEX GPS strip detected in view.")
        }

        guard let intrinsics else {
            return .recognizedUncalibrated(
                strips: strips,
                reason: "Camera intrinsics unavailable. Strip recognition succeeded, but metric pose is withheld."
            )
        }

        let scaledIntrinsics: CameraIntrinsics
        if intrinsics.width == image.width && intrinsics.height == image.height {
            scaledIntrinsics = intrinsics
        } else {
            scaledIntrinsics = intrinsics.scaled(toWidth: image.width, height: image.height)
        }

        guard scaledIntrinsics.isValid else {
            return .recognizedUncalibrated(
                strips: strips,
                reason: "Camera intrinsics are invalid. Metric pose is withheld."
            )
        }

        let allCorrespondences = strips.flatMap(\.correspondences)
        switch GpsPoseSolver.solve(correspondences: allCorrespondences, intrinsics: scaledIntrinsics) {
        case .solved(let pose):
            return .localized(pose: pose, strips: strips)
        case .rejected(let reason):
            return .invalid(reason: reason)
        }
    }
}
