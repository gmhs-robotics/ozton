import CoreGraphics
import XCTest
@testable import OztonHub

final class FieldOverlayProjectionTests: XCTestCase {
    private let imageRect = CGRect(x: 0, y: 0, width: 1_000, height: 600)

    func testPartialDecodeProjectsCompleteIdentifiedStripOnly() throws {
        let field = GPSField.portable
        let projection = try XCTUnwrap(FieldOverlayProjection(
            pose: pose(stripIDs: [4], map: field.identity),
            field: field, imageRect: imageRect
        ))

        let strips = projection.identifiedStrips(in: field)
        XCTAssertEqual(strips.map(\.id), [4])
        let strip = try XCTUnwrap(strips.first)
        let top = try XCTUnwrap(strip.top)
        XCTAssertEqual(strip.sidesAndBottom.count, 3)
        let landmark = try XCTUnwrap(field.strips.first { $0.id == 4 })
        let expectedWidth = 350 * Double(2 * field.innerWallM) / Double(landmark.startTopCornerM.y)
        XCTAssertEqual(top.end.x - top.start.x, expectedWidth, accuracy: 0.001)
        XCTAssertEqual(strip.sidesAndBottom[1].start.y - top.end.y,
                       350 * Double(2 * field.rowHeightM) / Double(landmark.startTopCornerM.y),
                       accuracy: 0.001)
    }

    func testProjectionRejectsMismatchedMapAndClipsSegmentCrossingCameraPlane() throws {
        let field = GPSField.portable
        XCTAssertNil(FieldOverlayProjection(
            pose: pose(stripIDs: [4], map: FieldMapIdentity(id: field.id, revision: field.revision + 1)),
            field: field, imageRect: imageRect
        ))
        let projection = try XCTUnwrap(FieldOverlayProjection(
            pose: pose(stripIDs: [2], map: field.identity),
            field: field, imageRect: imageRect
        ))
        XCTAssertTrue(projection.identifiedStrips(in: field).isEmpty)
        let segment = try XCTUnwrap(projection.segment(from: SIMD3(0, -1, 0.5), to: SIMD3(1, 2, 0.5)))
        XCTAssertEqual(segment.start.x, imageRect.maxX, accuracy: 0.001)
        XCTAssertEqual(segment.end.x, 675.5, accuracy: 0.001)
        XCTAssertEqual(segment.start.y, segment.end.y, accuracy: 0.001)
    }

    private func pose(stripIDs: [Int], map: FieldMapIdentity) -> GpsPoseEstimate {
        GpsPoseEstimate(
            xM: 0, yM: 0, zM: 0.5, headingRad: 0, reprojectionRMSEPx: 1,
            inlierRatio: 1, pointCount: 4, stripIDs: stripIDs, intrinsicsSource: .synthetic,
            intrinsics: CameraIntrinsics(
                fx: 350, fy: 350, cx: 500, cy: 300, width: 1_000, height: 600, source: .synthetic
            ),
            fieldMap: map
        )
    }
}
