import CoreGraphics
import CoreImage
import CoreVideo
import Foundation

struct AnalyzedFieldImage: Sendable {
    let jpeg: EncodedFrame
    let analysis: FieldAnalysis
}

enum FieldPhotoAnalysis {
    /// Analyzes the upright original photo at its full native resolution on Metal
    /// while encoding a compact preview JPEG for display.
    static func inspect(_ data: Data) -> AnalyzedFieldImage? {
        guard let jpeg = try? FrameEncoder.encode(imageData: data),
              let rawImage = CIImage(data: data, options: [.applyOrientationProperty: true])
        else { return nil }

        let extent = rawImage.extent.integral
        let width = Int(extent.width)
        let height = Int(extent.height)
        guard width > 0, height > 0 else { return nil }

        let image = extent.origin == .zero
            ? rawImage
            : rawImage.transformed(by: CGAffineTransform(translationX: -extent.origin.x, y: -extent.origin.y))

        let analysis: FieldAnalysis
        if let vision = MetalFieldVision.make(), let buffer = makeBuffer(width: width, height: height) {
            let context = CIContext(options: [.useSoftwareRenderer: false])
            context.render(image, to: buffer)
            analysis = vision.analyze(buffer, orientation: .up, intrinsics: nil)
        } else {
            analysis = .unavailable
        }
        return AnalyzedFieldImage(jpeg: jpeg, analysis: analysis)
    }

    private static func makeBuffer(width: Int, height: Int) -> CVPixelBuffer? {
        let options: [CFString: Any] = [
            kCVPixelBufferIOSurfacePropertiesKey: [:] as [String: Any],
            kCVPixelBufferMetalCompatibilityKey: true,
        ]
        var buffer: CVPixelBuffer?
        guard CVPixelBufferCreate(nil, width, height, kCVPixelFormatType_32BGRA, options as CFDictionary,
                                  &buffer) == kCVReturnSuccess else { return nil }
        return buffer
    }
}
