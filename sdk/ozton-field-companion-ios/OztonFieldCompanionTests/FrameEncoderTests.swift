import CoreGraphics
import ImageIO
import XCTest
@testable import OztonFieldCompanion

final class FrameEncoderTests: XCTestCase {
    func testSharedFrameFixtureRemainsValidAndBounded() throws {
        let fixtureData = try FixtureLoader.loadData(named: "frame.jpg")
        let encoded = try FrameEncoder.encode(imageData: fixtureData)

        XCTAssertEqual(encoded.width, 160)
        XCTAssertEqual(encoded.height, 120)
        XCTAssertLessThanOrEqual(encoded.byteCount, CompanionProtocol.maxFrameBytes)
        XCTAssertLessThanOrEqual(max(encoded.width, encoded.height), CompanionProtocol.maxFrameDimension)

        let source = try XCTUnwrap(CGImageSourceCreateWithData(encoded.data as CFData, nil))
        let props = CGImageSourceCopyPropertiesAtIndex(source, 0, nil) as? [CFString: Any]
        let orientation = props?[kCGImagePropertyOrientation] as? UInt32 ?? 1
        XCTAssertEqual(orientation, CGImagePropertyOrientation.up.rawValue)
    }

    func testResizesOversizedImageToMax1280Pixels() throws {
        let image = try makeTestImage(width: 2400, height: 1800)
        let encoded = try FrameEncoder.encode(cgImage: image)

        XCTAssertEqual(encoded.width, 1280)
        XCTAssertEqual(encoded.height, 960)
        XCTAssertLessThanOrEqual(encoded.byteCount, CompanionProtocol.maxFrameBytes)
    }

    func testBakesOrientationIntoUprightPixels() throws {
        let landscape = try makeTestImage(width: 640, height: 360)
        let encoded = try FrameEncoder.encode(cgImage: landscape, orientation: .right)

        XCTAssertEqual(encoded.width, 360)
        XCTAssertEqual(encoded.height, 640)

        let source = try XCTUnwrap(CGImageSourceCreateWithData(encoded.data as CFData, nil))
        let props = CGImageSourceCopyPropertiesAtIndex(source, 0, nil) as? [CFString: Any]
        let orientation = props?[kCGImagePropertyOrientation] as? UInt32 ?? 1
        XCTAssertEqual(orientation, CGImagePropertyOrientation.up.rawValue)
    }

    func testBoundsHighEntropyImageUnderOneMiB() throws {
        let width = 1280
        let height = 960
        var pixels = [UInt8](repeating: 0, count: width * height * 4)
        var seed: UInt64 = 0xDEAD_BEEF_CAFE_BABE
        for index in stride(from: 0, to: pixels.count, by: 4) {
            seed = seed &* 6364136223846793005 &+ 1442695040888963407
            pixels[index] = UInt8((seed >> 16) & 0xFF)
            pixels[index + 1] = UInt8((seed >> 24) & 0xFF)
            pixels[index + 2] = UInt8((seed >> 32) & 0xFF)
            pixels[index + 3] = 255
        }
        let colorSpace = CGColorSpaceCreateDeviceRGB()
        let context = try XCTUnwrap(
            CGContext(
                data: &pixels,
                width: width,
                height: height,
                bitsPerComponent: 8,
                bytesPerRow: width * 4,
                space: colorSpace,
                bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue
            )
        )
        let image = try XCTUnwrap(context.makeImage())
        let encoded = try FrameEncoder.encode(cgImage: image)

        XCTAssertLessThanOrEqual(encoded.byteCount, CompanionProtocol.maxFrameBytes)
        XCTAssertLessThanOrEqual(max(encoded.width, encoded.height), CompanionProtocol.maxFrameDimension)
    }

    private func makeTestImage(width: Int, height: Int) throws -> CGImage {
        let colorSpace = CGColorSpaceCreateDeviceRGB()
        let context = try XCTUnwrap(
            CGContext(
                data: nil,
                width: width,
                height: height,
                bitsPerComponent: 8,
                bytesPerRow: 0,
                space: colorSpace,
                bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue
            )
        )
        context.setFillColor(red: 0.1, green: 0.5, blue: 0.85, alpha: 1.0)
        context.fill(CGRect(x: 0, y: 0, width: width, height: height))
        return try XCTUnwrap(context.makeImage())
    }
}
