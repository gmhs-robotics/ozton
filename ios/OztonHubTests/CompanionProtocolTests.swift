import Foundation
import XCTest
@testable import OztonHub

final class CompanionProtocolTests: XCTestCase {
    func testPairingQRValidatesTheListenerOriginAndPin() throws {
        let data = try FixtureLoader.loadData(named: "pairing-qr.json")
        let qr = try XCTUnwrap(CompanionPairingCode(scanned: String(decoding: data, as: UTF8.self)))
        XCTAssertEqual(qr.configuration.baseURL.absoluteString, "https://192.168.1.20:8710")
        XCTAssertEqual(qr.configuration.tlsPin?.host, "192.168.1.20")
        XCTAssertEqual(qr.configuration.tlsPin?.port, 8710)
        XCTAssertFalse(String(reflecting: qr).contains(qr.configuration.token))

        let original = try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any])
        for (key, value) in [
            ("kind", "unknown"), ("version", 2), ("token", "wrong"),
            ("fingerprint", "wrong"), ("fingerprint", NSNull()),
            ("url", "https://192.168.1.20:8710/other"),
            ("url", "https://192.168.1.20:70000"),
            ("url", "https://example.com:8710"),
            ("url", "http://192.168.1.20:8710")
        ] as [(String, Any)] {
            var payload = original
            payload[key] = value
            let text = String(decoding: try JSONSerialization.data(withJSONObject: payload), as: UTF8.self)
            XCTAssertNil(CompanionPairingCode(scanned: text), key)
        }
    }

    func testNormalizeBaseURL() throws {
        let loopback = try CompanionProtocol.normalizeBaseURL("  http://127.0.0.1:8080///  ")
        XCTAssertEqual(loopback.absoluteString, "http://127.0.0.1:8080")
        XCTAssertTrue(CompanionProtocol.isLoopback(loopback))

        let localhost = try CompanionProtocol.normalizeBaseURL("http://localhost:8080")
        XCTAssertTrue(CompanionProtocol.isLoopback(localhost))

        let ipv6Loopback = try CompanionProtocol.normalizeBaseURL("http://[::1]:8080")
        XCTAssertTrue(CompanionProtocol.isLoopback(ipv6Loopback))

        let tailscaleLow = try CompanionProtocol.normalizeBaseURL("http://100.64.0.0:9000/")
        XCTAssertEqual(tailscaleLow.absoluteString, "http://100.64.0.0:9000")
        XCTAssertFalse(CompanionProtocol.isLoopback(tailscaleLow))

        let tailscaleHigh = try CompanionProtocol.normalizeBaseURL("http://100.127.255.255:9000")
        XCTAssertFalse(CompanionProtocol.isLoopback(tailscaleHigh))

        let tailscaleV6 = try CompanionProtocol.normalizeBaseURL("http://[fd7a:115c:a1e0::1]:9000")
        XCTAssertFalse(CompanionProtocol.isLoopback(tailscaleV6))

        let httpsHost = try CompanionProtocol.normalizeBaseURL("https://hub.example.ts.net/")
        XCTAssertEqual(httpsHost.absoluteString, "https://hub.example.ts.net")

        XCTAssertEqual(
            CompanionProtocol.statusURL(baseURL: loopback).absoluteString,
            "http://127.0.0.1:8080/v1/status"
        )
        XCTAssertEqual(
            try CompanionProtocol.frameURL(baseURL: loopback, cameraID: "cam_1-a").absoluteString,
            "http://127.0.0.1:8080/v1/cameras/cam_1-a/frame"
        )
        XCTAssertEqual(
            try CompanionProtocol.posesURL(baseURL: loopback, cameraID: "cam_1-a").absoluteString,
            "http://127.0.0.1:8080/v1/cameras/cam_1-a/poses"
        )
    }

    func testRejectsInvalidBaseURLs() {
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL(""))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("ftp://127.0.0.1:8080"))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://user:pass@127.0.0.1:8080"))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://127.0.0.1:8080?token=abc"))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://127.0.0.1:8080#frag"))
        // Plaintext HTTP outside loopback or numeric Tailscale ranges must be rejected.
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://100.63.255.255:8080"))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://100.128.0.0:8080"))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://192.168.1.10:8080"))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://10.0.0.5:8080"))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://hub.example.ts.net:8080"))
        XCTAssertThrowsError(try CompanionProtocol.normalizeBaseURL("http://example.com"))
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
        XCTAssertNil(pose.projection)

        let reencoded = try JSONEncoder().encode(pose)
        let jsonObject = try XCTUnwrap(JSONSerialization.jsonObject(with: reencoded) as? [String: Any])
        XCTAssertNil(jsonObject["projection"])
        let roundTripped = try JSONDecoder().decode(PoseObservation.self, from: reencoded)
        XCTAssertEqual(roundTripped, pose)
    }

    func testDecodesAndEncodesSharedProjectionFixture() throws {
        let fixtureData = try FixtureLoader.loadData(named: "projection.json")
        let pose = try JSONDecoder().decode(PoseObservation.self, from: fixtureData)

        XCTAssertEqual(pose.sequence, 1)
        XCTAssertEqual(pose.xM, 0.0, accuracy: 1e-12)
        XCTAssertEqual(pose.yM, -3.0, accuracy: 1e-12)
        XCTAssertEqual(pose.headingRad, 0.0, accuracy: 1e-12)

        let projection = try XCTUnwrap(pose.projection)
        XCTAssertTrue(projection.isValid)
        XCTAssertEqual(projection.frameSequence, 1)
        XCTAssertEqual(projection.heightM, 2.0, accuracy: 1e-12)
        XCTAssertEqual(projection.forward, [0.0, 0.8, -0.6])
        XCTAssertEqual(projection.up, [0.0, 0.6, 0.8])
        XCTAssertEqual(projection.fx, 0.72, accuracy: 1e-12)
        XCTAssertEqual(projection.fy, 0.96, accuracy: 1e-12)
        XCTAssertEqual(projection.cx, 0.49, accuracy: 1e-12)
        XCTAssertEqual(projection.cy, 0.51, accuracy: 1e-12)
        XCTAssertEqual(projection.fieldMap, FieldMapIdentity(id: "ozton-vex-gps", revision: 1))

        let reencoded = try JSONEncoder().encode(pose)
        let obj = try XCTUnwrap(JSONSerialization.jsonObject(with: reencoded) as? [String: Any])
        let projObj = try XCTUnwrap(obj["projection"] as? [String: Any])
        XCTAssertEqual(
            Set(projObj.keys),
            ["frame_sequence", "height_m", "forward", "up", "fx", "fy", "cx", "cy", "field_map"]
        )
        let roundTripped = try JSONDecoder().decode(PoseObservation.self, from: reencoded)
        XCTAssertEqual(roundTripped, pose)
    }

    func testProjectionValidationRejectsInvalidBasisAndIntrinsics() {
        let nonUnit = PoseProjection(
            frameSequence: 1, heightM: 1.0,
            forward: [0, 2, 0], up: [0, 0, 1],
            fx: 0.8, fy: 1.0, cx: 0.5, cy: 0.5
        )
        XCTAssertFalse(nonUnit.isValid)

        let nonPerpendicular = PoseProjection(
            frameSequence: 1, heightM: 1.0,
            forward: [0, 0.8, 0.6], up: [0, 0, 1],
            fx: 0.8, fy: 1.0, cx: 0.5, cy: 0.5
        )
        XCTAssertFalse(nonPerpendicular.isValid)

        let zeroFrameSeq = PoseProjection(
            frameSequence: 0, heightM: 1.0,
            forward: [0, 1, 0], up: [0, 0, 1],
            fx: 0.8, fy: 1.0, cx: 0.5, cy: 0.5
        )
        XCTAssertFalse(zeroFrameSeq.isValid)

        let badPrincipal = PoseProjection(
            frameSequence: 1, heightM: 1.0,
            forward: [0, 1, 0], up: [0, 0, 1],
            fx: 0.8, fy: 1.0, cx: 1.2, cy: 0.5
        )
        XCTAssertFalse(badPrincipal.isValid)

        let zeroHeight = PoseProjection(
            frameSequence: 1, heightM: 0.0,
            forward: [0, 1, 0], up: [0, 0, 1],
            fx: 0.8, fy: 1.0, cx: 0.5, cy: 0.5
        )
        XCTAssertFalse(zeroHeight.isValid)

        let negativeHeight = PoseProjection(
            frameSequence: 1, heightM: -0.02,
            forward: [0, 1, 0], up: [0, 0, 1],
            fx: 0.8, fy: 1.0, cx: 0.5, cy: 0.5
        )
        XCTAssertFalse(negativeHeight.isValid)
    }
}
