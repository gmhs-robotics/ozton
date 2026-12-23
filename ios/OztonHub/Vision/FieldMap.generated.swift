// Generated from common/ozton-field/catalog/game.toml by ozton-scene's field_swift example.
// See apriltag-LICENSE.txt for the tag36h11 bit layout.

extension GPSField {
    static let portable = GPSField(
        schemaVersion: 1,
        id: "ozton-vex-gps",
        revision: 1,
        innerWallM: 1.78295,
        stripTopM: 0.29,
        rowHeightM: 0.029,
        columnsPerStrip: 127,
        lfsrSeed: 22,
        lfsrTapMask: 195,
        strips: [
            Strip(
                id: 1, phase: 80,
                startTopCornerM: SIMD3(1.7826, 1.78295, 0.29),
                columnTangent: SIMD3(0, -1, 0),
                inwardNormal: SIMD3(-1, 0, 0)
            ),
            Strip(
                id: 2, phase: 207,
                startTopCornerM: SIMD3(1.78295, -1.7826, 0.29),
                columnTangent: SIMD3(-1, 0, 0),
                inwardNormal: SIMD3(0, 1, 0)
            ),
            Strip(
                id: 3, phase: 334,
                startTopCornerM: SIMD3(-1.7826, -1.78295, 0.29),
                columnTangent: SIMD3(0, 1, 0),
                inwardNormal: SIMD3(1, 0, 0)
            ),
            Strip(
                id: 4, phase: 461,
                startTopCornerM: SIMD3(-1.78295, 1.7826, 0.29),
                columnTangent: SIMD3(1, 0, 0),
                inwardNormal: SIMD3(0, -1, 0)
            ),
        ]
    )
}

extension RobotTagFamily {
    static let name = "tag36h11"
    static let widthAtBorder = 8
    static let totalWidth = 10
    static let firstID: UInt32 = 200
    static let lastID: UInt32 = 255
    static let bitCells: [SIMD2<UInt32>] = [
        SIMD2(1, 1), SIMD2(2, 1), SIMD2(3, 1), SIMD2(4, 1), SIMD2(5, 1), SIMD2(2, 2),
        SIMD2(3, 2), SIMD2(4, 2), SIMD2(3, 3), SIMD2(6, 1), SIMD2(6, 2), SIMD2(6, 3),
        SIMD2(6, 4), SIMD2(6, 5), SIMD2(5, 2), SIMD2(5, 3), SIMD2(5, 4), SIMD2(4, 3),
        SIMD2(6, 6), SIMD2(5, 6), SIMD2(4, 6), SIMD2(3, 6), SIMD2(2, 6), SIMD2(5, 5),
        SIMD2(4, 5), SIMD2(3, 5), SIMD2(4, 4), SIMD2(1, 6), SIMD2(1, 5), SIMD2(1, 4),
        SIMD2(1, 3), SIMD2(1, 2), SIMD2(2, 5), SIMD2(2, 4), SIMD2(2, 3), SIMD2(3, 4),
    ]
}
