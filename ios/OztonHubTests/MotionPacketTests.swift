import Foundation
import XCTest
@testable import OztonHub

final class MotionPacketTests: XCTestCase {
    // Produced by Hub's motion::records::encode with two compact identity
    // rotations, the second translated half a metre on X.
    private let records = Data(base64Encoded: """
        0/vYARQAAABPWkZCDAAgAAwAFAAHAAgADAAAAAAAAAQgAAAASwAAAAAAAACQ0AMAAAAAAAAAAAAIAAwABAAIAAgA
        AAAIAAAAGAAAAAwAAABSRU5ERVJfUE9TRVMAAAAABwAAAEwBAAAMAQAA5AAAAMAAAACMAAAAWAAAABQAAAAAAA4A
        EAAIAAcAAAAAAAwADgAAAAAAAAEoAAAABAAAABwAAAAAAAAAAAAAAAAAAAD/fwAQAAAAAAAAAAAAAP9/CAAAAHh5
        el94eXp3AAAAANr///8AAAACEAAAAAEAAAAAAAAAAAAAAAcAAABjb21wYWN0AAAACgAYAAgABwAMAAoAAAAAAAAD
        EAAAAAIAAAAAAAAAAAAAAAgAAABlbnRpdGllcwAAAAAIAAwACAAHAAgAAAAAAAADBAAAAAwAAABmaXJzdF9lbnRp
        dHkAAAAArP///xQAAAAEAAAABQAAAFRydXRoAAAABgAAAHNvdXJjZQAA0P///xwAAAAEAAAADwAAAGRlcml2ZWRf
        cHJldmlldwAKAAAAcHJvdmVuYW5jZQAADAAMAAQAAAAAAAgADAAAABQAAAAEAAAABAAAAG1lc2gAAAAADgAAAHNj
        ZW5lX3JldmlzaW9uAACHNw==
        """, options: .ignoreUnknownCharacters)!

    private let metadata = Data("""
        {"stream":"test","sequence":1,"mesh":"mesh","geometry":false,"geometryBytes":0,
         "ozlog":5,"center":[0,0,0],"radius":1,"fieldRadius":2,"compact":true,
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
