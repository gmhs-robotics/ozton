import CoreGraphics
import CoreImage
import CoreVideo
import Foundation
import ImageIO
import UniformTypeIdentifiers

/// Upright, bounded JPEG produced for `POST /v1/cameras/{id}/frame`.
struct EncodedFrame: Sendable {
    let data: Data
    let width: Int
    let height: Int

    var byteCount: Int { data.count }
}

/// Converts captured frames into upright, orientation-corrected JPEGs bounded to
/// protocol v1 limits (at most 1280 pixels per side and at most 1 MiB).
enum FrameEncoder {
    private static let qualitySteps: [CGFloat] = [0.75, 0.60, 0.45, 0.30, 0.20]
    private static let ciContext = CIContext(options: [.useSoftwareRenderer: false])
    private static let sRGBColorSpace = CGColorSpace(name: CGColorSpace.sRGB)

    static func encode(
        pixelBuffer: CVPixelBuffer,
        orientation: CGImagePropertyOrientation = .up,
        maxDimension: Int = CompanionProtocol.maxFrameDimension,
        maxBytes: Int = CompanionProtocol.maxFrameBytes
    ) throws(CompanionError) -> EncodedFrame {
        let image = CIImage(cvPixelBuffer: pixelBuffer).oriented(orientation)
        return try encode(ciImage: image, maxDimension: maxDimension, maxBytes: maxBytes)
    }

    static func encode(
        imageData: Data,
        maxDimension: Int = CompanionProtocol.maxFrameDimension,
        maxBytes: Int = CompanionProtocol.maxFrameBytes
    ) throws(CompanionError) -> EncodedFrame {
        guard let source = CGImageSourceCreateWithData(imageData as CFData, nil),
              let cgImage = CGImageSourceCreateImageAtIndex(source, 0, nil)
        else {
            throw .frameEncodingFailed
        }
        let properties = CGImageSourceCopyPropertiesAtIndex(source, 0, nil) as? [CFString: Any]
        let rawOrientation = properties?[kCGImagePropertyOrientation] as? UInt32 ?? 1
        let orientation = CGImagePropertyOrientation(rawValue: rawOrientation) ?? .up
        return try encode(
            cgImage: cgImage,
            orientation: orientation,
            maxDimension: maxDimension,
            maxBytes: maxBytes
        )
    }

    static func encode(
        cgImage: CGImage,
        orientation: CGImagePropertyOrientation = .up,
        maxDimension: Int = CompanionProtocol.maxFrameDimension,
        maxBytes: Int = CompanionProtocol.maxFrameBytes
    ) throws(CompanionError) -> EncodedFrame {
        let image = CIImage(cgImage: cgImage).oriented(orientation)
        return try encode(ciImage: image, maxDimension: maxDimension, maxBytes: maxBytes)
    }

    static func encode(
        ciImage: CIImage,
        maxDimension: Int = CompanionProtocol.maxFrameDimension,
        maxBytes: Int = CompanionProtocol.maxFrameBytes
    ) throws(CompanionError) -> EncodedFrame {
        guard maxDimension > 0, maxBytes > 0 else {
            throw .frameEncodingFailed
        }

        let normalizedExtent = ciImage.extent.integral
        guard normalizedExtent.width > 0, normalizedExtent.height > 0 else {
            throw .frameEncodingFailed
        }

        // Shift origin to (0, 0) after applying orientation so the rendered bitmap is upright.
        let originImage = ciImage.transformed(
            by: CGAffineTransform(translationX: -normalizedExtent.origin.x, y: -normalizedExtent.origin.y)
        )

        var targetScale = min(
            1.0,
            CGFloat(maxDimension) / max(normalizedExtent.width, normalizedExtent.height)
        )

        guard let colorSpace = sRGBColorSpace else {
            throw .frameEncodingFailed
        }

        for _ in 0..<5 {
            let scaledImage: CIImage
            if targetScale < 0.999 {
                scaledImage = originImage.transformed(
                    by: CGAffineTransform(scaleX: targetScale, y: targetScale)
                )
            } else {
                scaledImage = originImage
            }

            let targetRect = CGRect(
                x: 0,
                y: 0,
                width: max(1, Int((normalizedExtent.width * targetScale).rounded(.down))),
                height: max(1, Int((normalizedExtent.height * targetScale).rounded(.down)))
            )

            guard let uprightCGImage = ciContext.createCGImage(
                scaledImage,
                from: targetRect,
                format: .RGBA8,
                colorSpace: colorSpace
            ) else {
                throw .frameEncodingFailed
            }

            for quality in qualitySteps {
                if let jpegData = makeJPEG(from: uprightCGImage, quality: quality),
                   jpegData.count <= maxBytes
                {
                    return EncodedFrame(
                        data: jpegData,
                        width: uprightCGImage.width,
                        height: uprightCGImage.height
                    )
                }
            }

            targetScale *= 0.75
            if min(targetRect.width, targetRect.height) < 16 {
                break
            }
        }

        throw .frameEncodingFailed
    }

    private static func makeJPEG(from cgImage: CGImage, quality: CGFloat) -> Data? {
        let output = NSMutableData()
        guard let destination = CGImageDestinationCreateWithData(
            output,
            UTType.jpeg.identifier as CFString,
            1,
            nil
        ) else {
            return nil
        }

        let options: [CFString: Any] = [
            kCGImageDestinationLossyCompressionQuality: quality,
            kCGImagePropertyOrientation: CGImagePropertyOrientation.up.rawValue,
        ]
        CGImageDestinationAddImage(destination, cgImage, options as CFDictionary)
        guard CGImageDestinationFinalize(destination) else {
            return nil
        }
        return output as Data
    }
}
