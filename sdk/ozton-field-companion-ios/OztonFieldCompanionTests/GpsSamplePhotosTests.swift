import CoreGraphics
import Foundation
import XCTest
@testable import OztonFieldCompanion

/// Opt-in integration tests exercising strip recognition on privately staged field photos.
///
/// Pass `TEST_RUNNER_OZTON_GPS_SAMPLE_DIR` pointing at the private directory containing
/// `IMG_3898.jpg` and `IMG_3899.jpg`. Skips cleanly when unset so no photos are committed.
final class GpsSamplePhotosTests: XCTestCase {
    private func loadSampleGrayscale(named filename: String) throws -> GrayscaleImage {
        guard let dir = ProcessInfo.processInfo.environment["OZTON_GPS_SAMPLE_DIR"], !dir.isEmpty else {
            throw XCTSkip("Set TEST_RUNNER_OZTON_GPS_SAMPLE_DIR to run private sample photo checks.")
        }
        let expanded = (dir as NSString).expandingTildeInPath
        let url = URL(fileURLWithPath: expanded, isDirectory: true).appending(path: filename)
        guard FileManager.default.fileExists(atPath: url.path()) else {
            throw XCTSkip("Sample photo not present: \(filename)")
        }
        let data = try Data(contentsOf: url)
        return try GrayscaleImage.fromImageData(data)
    }

    func testGuidedStripRecognitionOnIMG3898() throws {
        let gray = try loadSampleGrayscale(named: "IMG_3898.jpg")
        XCTAssertEqual(gray.width, 2000)
        XCTAssertEqual(gray.height, 1500)
        XCTAssertNil(gray.exifFocal?.focalLengthMm, "Sample photo has no focal-length EXIF.")

        let leftROI = StripSegmentROI(start: CGPoint(x: 188, y: 454.75), end: CGPoint(x: 489, y: 454.75 - 0.239 * 301))
        let rightNearROI = StripSegmentROI(start: CGPoint(x: 1037, y: 283.75), end: CGPoint(x: 1274, y: 283.75 + 0.186 * 237))
        let rightFarROI = StripSegmentROI(start: CGPoint(x: 1458, y: 360.75), end: CGPoint(x: 1820, y: 360.75 + 0.195 * 362))

        assertDecodedStrip(gray: gray, roi: leftROI, expectedStripID: 1, expectedPhaseRange: 93...99)
        assertDecodedStrip(gray: gray, roi: rightNearROI, expectedStripID: 2, expectedPhaseRange: 215...221)
        assertDecodedStrip(gray: gray, roi: rightFarROI, expectedStripID: 2, expectedPhaseRange: 283...290)

        let outcome = OpticalLocalizer.localizeGuided(image: gray, rois: [leftROI, rightNearROI, rightFarROI], intrinsics: nil)
        guard case .recognizedUncalibrated(let strips, _) = outcome else {
            return XCTFail("Expected recognizedUncalibrated without intrinsics, got \(outcome)")
        }
        XCTAssertGreaterThanOrEqual(strips.count, 3)
    }

    func testGuidedStripRecognitionOnIMG3899() throws {
        let gray = try loadSampleGrayscale(named: "IMG_3899.jpg")
        XCTAssertEqual(gray.width, 2000)
        XCTAssertEqual(gray.height, 1500)
        XCTAssertNil(gray.exifFocal?.focalLengthMm, "Sample photo has no focal-length EXIF.")

        let leftROI = StripSegmentROI(start: CGPoint(x: 188, y: 455.0), end: CGPoint(x: 489, y: 455.0 - 0.239 * 301))
        let rightNearROI = StripSegmentROI(start: CGPoint(x: 1037, y: 279.75), end: CGPoint(x: 1274, y: 279.75 + 0.193 * 237))
        let rightFarROI = StripSegmentROI(start: CGPoint(x: 1458, y: 360.25), end: CGPoint(x: 1820, y: 360.25 + 0.196 * 362))

        assertDecodedStrip(gray: gray, roi: leftROI, expectedStripID: 1, expectedPhaseRange: 93...99)
        assertDecodedStrip(gray: gray, roi: rightNearROI, expectedStripID: 2, expectedPhaseRange: 215...221)
        assertDecodedStrip(gray: gray, roi: rightFarROI, expectedStripID: 2, expectedPhaseRange: 283...290)
    }

    func testAutomaticFullSceneDetectionOnBothPhotos() throws {
        for filename in ["IMG_3898.jpg", "IMG_3899.jpg"] {
            let gray = try loadSampleGrayscale(named: filename)
            let outcome = OpticalLocalizer.localize(image: gray, intrinsics: nil)
            let strips = outcome.detectedStrips
            let stripIDs = Set(strips.map(\.match.stripID))
            print(
                "[AUTO \(filename)] outcome=\(outcome.statusLabel) strips="
                    + strips.map {
                        "#\($0.match.stripID) c\($0.match.startColumn)..\($0.endColumnExclusive - 1) phase=\($0.match.startPhase) \($0.match.matchedBits)/\($0.match.length) margin=\($0.match.marginBits) pitch=\(String(format: "%.1f", $0.meanPitchPx))"
                    }.joined(separator: "; ")
            )
            XCTAssertTrue(
                stripIDs.contains(1) || stripIDs.contains(2),
                "Expected auto-detector to recognize at least one real strip on \(filename), got \(outcome)"
            )
            guard case .recognizedUncalibrated = outcome else {
                return XCTFail("Expected recognizedUncalibrated without intrinsics on \(filename), got \(outcome)")
            }
        }
    }

    private func assertDecodedStrip(
        gray: GrayscaleImage,
        roi: StripSegmentROI,
        expectedStripID: Int,
        expectedPhaseRange: ClosedRange<Int>,
        file: StaticString = #filePath,
        line: UInt = #line
    ) {
        let outcome = GpsStripDecoder.decode(image: gray, roi: roi)
        guard case .decoded(let obs) = outcome else {
            XCTFail("Expected strip #\(expectedStripID) decode, got \(outcome)", file: file, line: line)
            return
        }
        print(
            "[GUIDED] strip=#\(obs.match.stripID) col=\(obs.match.startColumn)..\(obs.endColumnExclusive - 1) phase=\(obs.match.startPhase) bits=\(obs.match.matchedBits)/\(obs.match.length) margin=\(obs.match.marginBits) pitch=\(String(format: "%.1f", obs.meanPitchPx))px"
        )
        XCTAssertEqual(obs.match.stripID, expectedStripID, file: file, line: line)
        XCTAssertTrue(
            expectedPhaseRange.contains(obs.match.startPhase),
            "Unexpected startPhase \(obs.match.startPhase), expected within \(expectedPhaseRange)",
            file: file,
            line: line
        )
        XCTAssertGreaterThanOrEqual(obs.match.agreementRatio, 0.90, file: file, line: line)
        XCTAssertGreaterThanOrEqual(obs.match.marginBits, 3, file: file, line: line)
    }
}
