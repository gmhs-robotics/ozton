import CoreImage
import CoreVideo
import Foundation

struct AnalyzedFieldImage: Sendable {
    let jpeg: EncodedFrame
    let analysis: FieldAnalysis
}

enum FieldPhotoAnalysis {
    static func inspect(_ data: Data) -> AnalyzedFieldImage? {
        guard let jpeg = try? FrameEncoder.encode(imageData: data),
              let image = CIImage(data: jpeg.data)
        else { return nil }

        let analysis: FieldAnalysis
        if let vision = MetalFieldVision.make(), let buffer = makeBuffer(width: jpeg.width, height: jpeg.height) {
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
