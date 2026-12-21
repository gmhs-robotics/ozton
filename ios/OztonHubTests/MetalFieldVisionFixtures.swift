import CoreGraphics
import CoreVideo
import ImageIO
import Metal
import simd
import XCTest
@testable import OztonHub

class MetalFieldVisionTestCase: XCTestCase {}

extension MetalFieldVisionTestCase {
    func makeVision() throws -> MetalFieldVision {
        guard let device = MTLCreateSystemDefaultDevice() else {
            throw XCTSkip("No Metal device is visible to this test runner.")
        }
        return try MetalFieldVision(device: device, map: FieldLandmarkMap.load())
    }

    func sequenceFixtureDirectory() throws -> URL {
        let relative = URL(fileURLWithPath: #filePath)
            .deletingLastPathComponent() // OztonHubTests
            .deletingLastPathComponent() // ios
            .deletingLastPathComponent() // repo root
            .appending(path: "hub/ozton-hub/companion/fixtures")
        if FileManager.default.fileExists(atPath: relative.appending(path: "gps-sequence-v1.json").path()) {
            return relative
        }
        if let path = ProcessInfo.processInfo.environment["OZTON_COMPANION_OPTICAL_FIXTURES_DIR"] {
            return URL(fileURLWithPath: path, isDirectory: true)
        }
        throw XCTSkip("Set TEST_RUNNER_OZTON_COMPANION_OPTICAL_FIXTURES_DIR for the shared GPS sequence fixture.")
    }

    func loadFrame(_ url: URL, maxSize: Int) throws -> CVPixelBuffer {
        let source = try XCTUnwrap(CGImageSourceCreateWithURL(url as CFURL, nil))
        let options: [CFString: Any] = [
            kCGImageSourceCreateThumbnailFromImageAlways: true,
            kCGImageSourceCreateThumbnailWithTransform: true,
            kCGImageSourceThumbnailMaxPixelSize: maxSize,
        ]
        let image = try XCTUnwrap(CGImageSourceCreateThumbnailAtIndex(source, 0, options as CFDictionary))
        let frame = try allocateFrame(width: image.width, height: image.height)
        try draw(frame) { $0.draw(image, in: CGRect(x: 0, y: 0, width: image.width, height: image.height)) }
        return frame
    }

    func allocateFrame(width: Int, height: Int) throws -> CVPixelBuffer {
        var buffer: CVPixelBuffer?
        let attributes: [CFString: Any] = [
            kCVPixelBufferIOSurfacePropertiesKey: [:] as [String: Any],
            kCVPixelBufferMetalCompatibilityKey: true,
        ]
        XCTAssertEqual(CVPixelBufferCreate(nil, width, height, kCVPixelFormatType_32BGRA,
                                           attributes as CFDictionary, &buffer), kCVReturnSuccess)
        return try XCTUnwrap(buffer)
    }

    func draw(_ frame: CVPixelBuffer, action: (CGContext) -> Void) throws {
        CVPixelBufferLockBaseAddress(frame, [])
        defer { CVPixelBufferUnlockBaseAddress(frame, []) }
        let context = try XCTUnwrap(CGContext(
            data: CVPixelBufferGetBaseAddress(frame), width: CVPixelBufferGetWidth(frame), height: CVPixelBufferGetHeight(frame),
            bitsPerComponent: 8, bytesPerRow: CVPixelBufferGetBytesPerRow(frame),
            space: CGColorSpaceCreateDeviceRGB(),
            bitmapInfo: CGBitmapInfo.byteOrder32Little.rawValue | CGImageAlphaInfo.premultipliedFirst.rawValue
        ))
        action(context)
    }

    struct SequenceFixture: Decodable {
        struct Intrinsics: Decodable {
            let width, height: Int
            let fx, fy, cx, cy: Double
        }
        struct Camera: Decodable {
            let position, forward, up: [Double]
            enum CodingKeys: String, CodingKey {
                case position = "position_m"
                case forward, up
            }
        }
        struct Landmark: Decodable {
            let id: UInt32
            let corners: [[Double]]
            enum CodingKeys: String, CodingKey {
                case id
                case corners = "corners_px"
            }
        }
        struct Frame: Decodable {
            let frameSequence: UInt64
            let image: String
            let label: String
            let expectFix: Bool
            let camera: Camera
            let gpsStrips: [Landmark]
            let robotTags: [Landmark]
            enum CodingKeys: String, CodingKey {
                case frameSequence = "frame_sequence"
                case image, label
                case expectFix = "expect_fix"
                case camera
                case gpsStrips = "gps_strips"
                case robotTags = "robot_tags"
            }
        }
        let fieldMap: FieldMapIdentity
        let intrinsics: Intrinsics
        let frames: [Frame]
        enum CodingKeys: String, CodingKey {
            case fieldMap = "field_map"
            case intrinsics = "intrinsics_px"
            case frames
        }
    }
}
