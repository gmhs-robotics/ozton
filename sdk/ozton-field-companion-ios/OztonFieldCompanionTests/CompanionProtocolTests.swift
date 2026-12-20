import Foundation
import XCTest
@testable import OztonFieldCompanion

final class CompanionProtocolTests: XCTestCase {
    func testNormalizeBaseURL() throws {
        let loopback = try CompanionProtocol.normalizeBaseURL("  http://127.0.0.1:8080///  ")
        XCTAssertEqual(loopback.absoluteString, "http://127.0.0.1:8080")
        XCTAssertTrue(CompanionProtocol.isLoopback(loopback))

        let tailscale = try CompanionProtocol.normalizeBaseURL("http://100.80.1.2:9000/")
        XCTAssertEqual(tailscale.absoluteString, "http://100.80.1.2:9000")
        XCTAssertFalse(CompanionProtocol.isLoopback(tailscale))

        XCTAssertEqual(
            CompanionProtocol.statusURL(baseURL: loopback).absoluteString,
            "http://127.0.0.1:8080/v1/status"
        )
        XCTAssertEqual(
            try CompanionProtocol.frameURL(baseURL: loopback, cameraID: "cam_1-a").absoluteString,
            "http://127.0.0.1:8080/v1/cameras/cam_1-a/frame"
        )
        XCTAssertEqual(
            try CompanionProtocol.poseURL(baseURL: loopback, cameraID: "cam_1-a").absoluteString,
            "http://127.0.0.1:8080/v1/cameras/cam_1-a/pose"
        )
    }

    func testRejectsInvalidBaseURLs() {
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL(""))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("ftp://127.0.0.1:8080"))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://user:pass@127.0.0.1:8080"))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://127.0.0.1:8080?token=abc"))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://127.0.0.1:8080#frag"))
    }

    func testCameraIDValidationAndLowercasedUUID() throws {
        let generated = CompanionProtocol.newCameraID()
        XCTAssertEqual(generated, generated.lowercased())
        XCTAssertNotNil(UUID(uuidString: generated))
        XCTAssertEqual(try CompanionProtocol.validateCameraID(generated), generated)
        XCTAssertEqual(try CompanionProtocol.validateCameraID("A_b-123"), "A_b-123")
        XCTAssertEqual(try CompanionProtocol.validateCameraID(String(repeating: "a", count: 64)).count, 64)

        XCTAssertThrowsError(try CompanionProtocol.validateCameraID(""))
        XCTAssertThrowsError(try CompanionProtocol.validateCameraID(String(repeating: "a", count: 65)))
        XCTAssertThrowsError(try CompanionProtocol.validateCameraID("bad/id"))
        XCTAssertThrowsError(try CompanionProtocol.validateCameraID("bad id"))
    }

    func testTokenRedactedInDescriptions() throws {
        let secret = "super-secret-pairing-token-999"
        let config = try CompanionConfiguration(rawBaseURL: "http://127.0.0.1:8080", rawToken: secret)
        XCTAssertFalse(config.description.contains(secret))
        XCTAssertFalse(config.debugDescription.contains(secret))
        XCTAssertTrue(config.description.contains("<redacted>"))
    }

    func testDecodesSharedStatusFixtureAndIgnoresAdditiveFields() throws {
        let fixtureData = try FixtureLoader.loadData(named: "status.json")
        let status = try JSONDecoder().decode(HubStatus.self, from: fixtureData)

        XCTAssertEqual(status.schemaVersion, 1)
        XCTAssertEqual(status.sessions.count, 2)
        XCTAssertEqual(status.sessions[0], HubSession(id: 1, title: "USB · /dev/ttyACM1", kind: .usb))
        XCTAssertEqual(status.sessions[1], HubSession(id: 2, title: "Camera · practice-camera", kind: .camera))

        let additiveJSON = Data(
            """
            {
              "schema_version": 1,
              "future_hub_field": true,
              "sessions": [
                {"id": 9, "title": "Future", "kind": "lidar", "extra": 42}
              ]
            }
            """.utf8
        )
        let additive = try JSONDecoder().decode(HubStatus.self, from: additiveJSON)
        XCTAssertEqual(additive.sessions.first?.kind, .unknown("lidar"))
    }

    func testDecodesAndEncodesSharedPoseFixture() throws {
        let fixtureData = try FixtureLoader.loadData(named: "pose.json")
        let pose = try JSONDecoder().decode(PoseObservation.self, from: fixtureData)

        XCTAssertEqual(pose.sequence, 1)
        XCTAssertEqual(pose.xM, 0.25, accuracy: 1e-12)
        XCTAssertEqual(pose.yM, -0.5, accuracy: 1e-12)
        XCTAssertEqual(pose.headingRad, 1.25, accuracy: 1e-12)

        let reencoded = try JSONEncoder().encode(pose)
        let roundTripped = try JSONDecoder().decode(PoseObservation.self, from: reencoded)
        XCTAssertEqual(roundTripped, pose)
    }
}
