@testable import OztonFieldCompanion
import CoreGraphics
import CoreImage
import CoreVideo
import Foundation
import ImageIO

/// Extracted focal-length metadata from a still image when available.
struct ExifFocalMetadata: Equatable, Sendable {
    let focalLengthMm: Double?
    let focalLength35mmEquivalent: Double?
}

/// Upright 8-bit grayscale image buffer used by the VEX GPS strip detector and decoder.
///
/// Pixels are stored row-major with `(0, 0)` at the top-left of the upright image.
struct GrayscaleImage: Sendable {
    let width: Int
    let height: Int
    let pixels: [UInt8]
    let exifFocal: ExifFocalMetadata?

    private static let ciContext = CIContext(options: [.useSoftwareRenderer: false])
    private static let grayColorSpace = CGColorSpaceCreateDeviceGray()

    init(width: Int, height: Int, pixels: [UInt8], exifFocal: ExifFocalMetadata? = nil) {
        self.width = width
        self.height = height
        self.pixels = pixels
        self.exifFocal = exifFocal
    }

    static func fromImageData(_ data: Data) throws(CompanionError) -> GrayscaleImage {
        guard let source = CGImageSourceCreateWithData(data as CFData, nil),
              let cgImage = CGImageSourceCreateImageAtIndex(source, 0, nil)
        else {
            throw .frameEncodingFailed
        }
        let properties = CGImageSourceCopyPropertiesAtIndex(source, 0, nil) as? [CFString: Any]
        let rawOrientation = properties?[kCGImagePropertyOrientation] as? UInt32 ?? 1
        let orientation = CGImagePropertyOrientation(rawValue: rawOrientation) ?? .up
        let exif = properties?[kCGImagePropertyExifDictionary] as? [CFString: Any]
        let focalMm = (exif?[kCGImagePropertyExifFocalLength] as? NSNumber)?.doubleValue
        let focal35 = (exif?[kCGImagePropertyExifFocalLenIn35mmFilm] as? NSNumber)?.doubleValue
        let metadata = (focalMm != nil || focal35 != nil)
            ? ExifFocalMetadata(focalLengthMm: focalMm, focalLength35mmEquivalent: focal35)
            : nil
        return try fromCGImage(cgImage, orientation: orientation, exifFocal: metadata)
    }

    static func fromCGImage(
        _ cgImage: CGImage,
        orientation: CGImagePropertyOrientation = .up,
        exifFocal: ExifFocalMetadata? = nil
    ) throws(CompanionError) -> GrayscaleImage {
        if orientation == .up {
            return try renderGrayscale(from: cgImage, exifFocal: exifFocal)
        }
        let ciImage = CIImage(cgImage: cgImage).oriented(orientation)
        let extent = ciImage.extent.integral
        let originImage = ciImage.transformed(
            by: CGAffineTransform(translationX: -extent.origin.x, y: -extent.origin.y)
        )
        let rect = CGRect(x: 0, y: 0, width: extent.width, height: extent.height)
        guard let upright = ciContext.createCGImage(
            originImage,
            from: rect,
            format: .L8,
            colorSpace: grayColorSpace
        ) else {
            throw .frameEncodingFailed
        }
        return try renderGrayscale(from: upright, exifFocal: exifFocal)
    }

    static func fromPixelBuffer(
        _ pixelBuffer: CVPixelBuffer,
        orientation: CGImagePropertyOrientation = .up
    ) throws(CompanionError) -> GrayscaleImage {
        let ciImage = CIImage(cvPixelBuffer: pixelBuffer).oriented(orientation)
        let extent = ciImage.extent.integral
        let originImage = ciImage.transformed(
            by: CGAffineTransform(translationX: -extent.origin.x, y: -extent.origin.y)
        )
        let rect = CGRect(x: 0, y: 0, width: extent.width, height: extent.height)
        guard let grayImage = ciContext.createCGImage(
            originImage,
            from: rect,
            format: .L8,
            colorSpace: grayColorSpace
        ) else {
            throw .frameEncodingFailed
        }
        return try renderGrayscale(from: grayImage, exifFocal: nil)
    }

    private static func renderGrayscale(
        from cgImage: CGImage,
        exifFocal: ExifFocalMetadata?
    ) throws(CompanionError) -> GrayscaleImage {
        let width = cgImage.width
        let height = cgImage.height
        guard width > 0, height > 0 else {
            throw .frameEncodingFailed
        }
        var pixels = [UInt8](repeating: 0, count: width * height)
        let ok = pixels.withUnsafeMutableBytes { rawBuffer -> Bool in
            guard let baseAddress = rawBuffer.baseAddress,
                  let context = CGContext(
                      data: baseAddress,
                      width: width,
                      height: height,
                      bitsPerComponent: 8,
                      bytesPerRow: width,
                      space: grayColorSpace,
                      bitmapInfo: CGImageAlphaInfo.none.rawValue
                  )
            else {
                return false
            }
            context.draw(cgImage, in: CGRect(x: 0, y: 0, width: width, height: height))
            return true
        }
        guard ok else {
            throw .frameEncodingFailed
        }
        return GrayscaleImage(width: width, height: height, pixels: pixels, exifFocal: exifFocal)
    }

    @inline(__always)
    func value(x: Int, y: Int) -> Double {
        let cx = max(0, min(width - 1, x))
        let cy = max(0, min(height - 1, y))
        return Double(pixels[cy * width + cx])
    }

    /// Bilinearly sampled grayscale intensity in `[0, 255]` with top-left pixel centers at integer coords.
    func sample(x: Double, y: Double) -> Double {
        let clampedX = max(0, min(Double(width - 1), x))
        let clampedY = max(0, min(Double(height - 1), y))
        let x0 = Int(clampedX.rounded(.down))
        let y0 = Int(clampedY.rounded(.down))
        let x1 = min(width - 1, x0 + 1)
        let y1 = min(height - 1, y0 + 1)
        let fx = clampedX - Double(x0)
        let fy = clampedY - Double(y0)

        let p00 = Double(pixels[y0 * width + x0])
        let p10 = Double(pixels[y0 * width + x1])
        let p01 = Double(pixels[y1 * width + x0])
        let p11 = Double(pixels[y1 * width + x1])

        let top = p00 + (p10 - p00) * fx
        let bottom = p01 + (p11 - p01) * fx
        return top + (bottom - top) * fy
    }

    /// Builds a column-wise vertical prefix-sum table of length `width * (height + 1)`
    /// for O(1) vertical band averaging in the strip detector.
    func verticalPrefixSums() -> [Int32] {
        var prefix = [Int32](repeating: 0, count: width * (height + 1))
        let w = width
        for y in 0..<height {
            let srcRow = y * w
            let prevRow = y * w
            let nextRow = (y + 1) * w
            for x in 0..<w {
                prefix[nextRow + x] = prefix[prevRow + x] + Int32(pixels[srcRow + x])
            }
        }
        return prefix
    }
}
