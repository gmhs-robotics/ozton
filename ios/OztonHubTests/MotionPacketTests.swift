import Foundation
import XCTest
@testable import OztonHub

final class MotionPacketTests: XCTestCase {
    // Produced by Hub's motion::records::encode with two compact identity
    // rotations, the second translated half a metre on X.
    private let records = Data(base64Encoded: """
        0/ybAEsBkKEPDFJFTkRFUl9QT1NFUw5zY2VuZV9yZXZpc2lvbgYEbWVzaApwcm92ZW5hbmNlBg9kZXJpdmVkX3By
        ZXZpZXcGc291cmNlBgVUcnV0aAxmaXJzdF9lbnRpdHkCAAhlbnRpdGllcwICB2NvbXBhY3QBCHh5el94eXp3BxwA
        AAAAAAAAAAAAAAD/fwAQAAAAAAAAAAAAAP9/dMU=
        """, options: .ignoreUnknownCharacters)!

    private let metadata = Data("""
        {"stream":"test","sequence":1,"mesh":"mesh","geometry":false,"geometryBytes":0,
         "ozlog":6,"center":[0,0,0],"radius":1,"fieldRadius":2,"compact":true,
         "frame":{"seconds":0.25,"duration":1,"source":"Truth"}}
        """.utf8)

    func testRustSnapshotSurvivesPartialDelivery() async throws {
        var reader = PacketReader(motion: true)
        reader.renderRevision = 75
        var packet: CompanionPacket?
        var body = Data()
        for size in [metadata.count, records.count] {
            var length = UInt32(size).bigEndian
            withUnsafeBytes(of: &length) { body.append(contentsOf: $0) }
        }
        body.append(metadata)
        body.append(records)
        try reader.receive(body.dropLast()) { packet = $0 }
        XCTAssertNil(packet)
        try reader.receive(body.suffix(1)) { packet = $0 }
        let snapshot = try await MotionPacket.decode(XCTUnwrap(packet))
        XCTAssertEqual(snapshot.poses.count, 2)
        XCTAssertEqual(snapshot.poses[1].position.x, 0.5)
        XCTAssertTrue(snapshot.batches.isEmpty)
    }

    func testCorruptIncompleteRepeatedAndStaleUpdatesAreRejected() throws {
        let info = try JSONDecoder().decode(MotionInfo.self, from: metadata)
        var damaged = records
        damaged[10] ^= 1
        for body in [damaged, records.dropLast(), records + records] {
            XCTAssertThrowsError(try MotionRecords.decode(body, info: info, revision: 75))
        }
        XCTAssertThrowsError(try MotionRecords.decode(records, info: info, revision: 76))
    }
}
