// Generated from crates/ozton-game/catalog/game.toml by ozton-scene's field_swift example.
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
    static let codes: [UInt64] = [
        0x99f2532ad, 0xe50ec71b4, 0x5df0a36e8, 0x4934e4cea, 0xe34a0b4bd, 0xb7b26b588,
        0x0f255118d, 0xd0c8fa31e, 0x06a50c94f, 0xf28aa9f06, 0x131d194d8, 0x622e3da79,
        0xac7478303, 0xc8f2521d7, 0x6c9c881f5, 0x49e38b60a, 0x513d8df65, 0xd7c2b0785,
        0x9f6f9d75a, 0x9f6966020, 0x1e1a54e33, 0xc04d63419, 0x946e04cd7, 0x1bdac5902,
        0x56469b830, 0xffad59569, 0x86970e7d8, 0x8a4b41e12, 0xad4688e3b, 0x85f8f5df4,
        0xd833a0893, 0x2a36fdd7c, 0xd6a857cf2, 0x8829bc35c, 0x5e50d79bc, 0xfbb8035e4,
        0xc1a95bebf, 0x036b0baf8, 0xe0da964ea, 0xb6483689b, 0x7c8e2f4c1, 0x5b856a23b,
        0x2fc183995, 0xe914b6d70, 0xb31041969, 0x1bb478493, 0x063e2b456, 0xf2a082b9c,
        0x8e5e646ea, 0x08172f8f6, 0x0dacd923e, 0xe5dcf0e2e, 0xbf9446bae, 0x4822d50d1,
        0x26e710bf5, 0xb90ba2a24,
    ]
    static let bitCells: [SIMD2<UInt32>] = [
        SIMD2(1, 1), SIMD2(2, 1), SIMD2(3, 1), SIMD2(4, 1), SIMD2(5, 1), SIMD2(2, 2),
        SIMD2(3, 2), SIMD2(4, 2), SIMD2(3, 3), SIMD2(6, 1), SIMD2(6, 2), SIMD2(6, 3),
        SIMD2(6, 4), SIMD2(6, 5), SIMD2(5, 2), SIMD2(5, 3), SIMD2(5, 4), SIMD2(4, 3),
        SIMD2(6, 6), SIMD2(5, 6), SIMD2(4, 6), SIMD2(3, 6), SIMD2(2, 6), SIMD2(5, 5),
        SIMD2(4, 5), SIMD2(3, 5), SIMD2(4, 4), SIMD2(1, 6), SIMD2(1, 5), SIMD2(1, 4),
        SIMD2(1, 3), SIMD2(1, 2), SIMD2(2, 5), SIMD2(2, 4), SIMD2(2, 3), SIMD2(3, 4),
    ]
}
