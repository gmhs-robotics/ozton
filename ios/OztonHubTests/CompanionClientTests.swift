import FlatBuffers
import Foundation
import os
import XCTest
@testable import OztonHub

final class CompanionClientTests: XCTestCase {
    private static let hostCounter = OSAllocatedUnfairLock<UInt32>(initialState: 1)

    private func makeUniqueTailscaleHost() -> String {
        let value = Self.hostCounter.withLock { current -> UInt32 in
            let next = current
            current += 1
            return next
        }
        let octet3 = (value >> 8) & 0xFF
        let octet4 = (value & 0xFE) + 1
        return "100.64.\(octet3).\(octet4)"
    }

    private func makeFixtureClient() -> (host: String, config: CompanionConfiguration, client: CompanionClient) {
        let host = makeUniqueTailscaleHost()
        let baseURL = URL(string: "http://\(host):8080")!
        let config = try! CompanionConfiguration(baseURL: baseURL, token: "secret-token-xyz")
        let client = CompanionClient(session: MockURLProtocol.makeSession())
        return (host, config, client)
    }

    func testPinIsLimitedToExactPrivateHTTPSOrigin() throws {
        let pin = try XCTUnwrap(CompanionTLSPin(
            url: URL(string: "https://192.168.44.1:8443")!, fingerprint: String(repeating: "aa", count: 32)
        ))
        let correct = URLProtectionSpace(host: "192.168.44.1", port: 8443, protocol: "https", realm: nil,
                                         authenticationMethod: NSURLAuthenticationMethodServerTrust)
        let otherPort = URLProtectionSpace(host: "192.168.44.1", port: 443, protocol: "https", realm: nil,
                                           authenticationMethod: NSURLAuthenticationMethodServerTrust)
        let otherHost = URLProtectionSpace(host: "192.168.44.2", port: 8443, protocol: "https", realm: nil,
                                           authenticationMethod: NSURLAuthenticationMethodServerTrust)
        XCTAssertTrue(pin.matchesOrigin(correct))
        XCTAssertFalse(pin.matchesOrigin(otherPort))
        XCTAssertFalse(pin.matchesOrigin(otherHost))
        for url in ["http://192.168.44.1:8443", "https://192.0.2.1", "https://100.64.0.3"] {
            XCTAssertThrowsError(try CompanionConfiguration(
                rawBaseURL: url, rawToken: "fixture", rawFingerprint: String(repeating: "a", count: 64)
            ))
        }
        XCTAssertThrowsError(try CompanionConfiguration(
            rawBaseURL: "https://10.0.0.1", rawToken: "fixture", rawFingerprint: String(repeating: "A", count: 64)
        ))
    }

    func testDirectPairingWithLocalTLSFixture() async throws {
        let environment = ProcessInfo.processInfo.environment
        guard let url = environment["OZTON_TLS_TEST_URL"],
              let fingerprint = environment["OZTON_TLS_TEST_FINGERPRINT"] else {
            throw XCTSkip("Set the local TLS fixture URL and fingerprint to test the handshake.")
        }
        let config = try CompanionConfiguration(rawBaseURL: url, rawToken: "tls-fixture", rawFingerprint: fingerprint)
        let client = CompanionClient()
        let status = try await client.fetchStatus(configuration: config)
        XCTAssertEqual(status.schemaVersion, 1)
        try await client.uploadPoses(
            configuration: config, cameraID: "tls-fixture",
            poses: [PoseObservation(
                sequence: 1, xM: 0.2, yM: 0.1, headingRad: 0, captureTimeUnixUs: 1_000_000,
                fieldMap: FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
            )]
        )
        try await client.uploadDiagnostics(
            configuration: config, cameraID: "tls-fixture",
            events: [.init(level: .info, component: .scanner, message: "Field scan started")]
        )
        let otherPin = String(repeating: fingerprint.first == "0" ? "1" : "0", count: 64)
        let wrong = try CompanionConfiguration(rawBaseURL: url, rawToken: "tls-fixture", rawFingerprint: otherPin)
        do {
            _ = try await client.fetchStatus(configuration: wrong)
            XCTFail("A rotated certificate must require the matching listener fingerprint.")
        } catch let error as CompanionError {
            XCTAssertEqual(error, .untrustedHubCertificate)
        }
    }

    func testDiagnosticsUsesBoundedSanitizedEnvelope() async throws {
        let (host, config, client) = makeFixtureClient()
        defer { MockURLProtocol.unregister(host: host) }
        let time = Date(timeIntervalSince1970: 1_000)
        let event = CameraDiagnosticEvent(
            level: .warning, component: .capture, message: String(repeating: "a", count: 300), at: time
        )
        MockURLProtocol.register(host: host) { request in
            XCTAssertEqual(request.url?.path(), "/v1/cameras/demo/diagnostics")
            XCTAssertEqual(request.httpMethod, "POST")
            XCTAssertEqual(request.value(forHTTPHeaderField: "Content-Type"), "application/json")
            XCTAssertEqual(request.value(forHTTPHeaderField: "Authorization"), "Bearer secret-token-xyz")
            let body = try XCTUnwrap(MockURLProtocol.readBody(from: request))
            let json = try XCTUnwrap(JSONSerialization.jsonObject(with: body) as? [String: Any])
            let events = try XCTUnwrap(json["events"] as? [[String: Any]])
            XCTAssertEqual(events.count, 1)
            let first = try XCTUnwrap(events.first)
            XCTAssertEqual(first["time_unix_ms"] as? Int, 1_000_000)
            XCTAssertEqual(first["level"] as? String, "WARN")
            XCTAssertEqual(first["component"] as? String, "capture")
            XCTAssertEqual((first["message"] as? String)?.count, 256)
            return (HTTPURLResponse(url: request.url!, statusCode: 204, httpVersion: nil, headerFields: nil)!, Data())
        }
        try await client.uploadDiagnostics(configuration: config, cameraID: "demo", events: [event])
        do {
            try await client.uploadDiagnostics(
                configuration: config, cameraID: "demo", events: Array(repeating: event, count: 17)
            )
            XCTFail("Oversized batches must be rejected before sending.")
        } catch let error as CompanionError {
            XCTAssertEqual(error, .invalidDiagnosticBatch)
        }
    }

    func testFetchStatusUsesBearerHeaderAndDecodesFixture() async throws {
        let fixtureData = try FixtureLoader.loadData(named: "status.json")
        let (host, config, client) = makeFixtureClient()
        defer { MockURLProtocol.unregister(host: host) }

        MockURLProtocol.register(host: host) { request in
            XCTAssertEqual(request.httpMethod, "GET")
            XCTAssertEqual(request.url?.path(), "/v1/status")
            XCTAssertEqual(request.value(forHTTPHeaderField: "Authorization"), "Bearer secret-token-xyz")
            let response = HTTPURLResponse(
                url: request.url!,
                statusCode: 200,
                httpVersion: "HTTP/1.1",
                headerFields: ["Content-Type": "application/json"]
            )!
            return (response, fixtureData)
        }

        let status = try await client.fetchStatus(configuration: config)
        XCTAssertEqual(status.schemaVersion, 1)
        XCTAssertEqual(status.sessions.count, 2)
    }

    func testFetchStatusEnforcesOneSecondMinimumInterval() async throws {
        let fixtureData = try FixtureLoader.loadData(named: "status.json")
        let host = makeUniqueTailscaleHost()
        let config = try CompanionConfiguration(rawBaseURL: "http://\(host):8080", rawToken: "tok")
        let clock = LockedClock(initial: Date(timeIntervalSince1970: 1_000))
        let client = CompanionClient(session: MockURLProtocol.makeSession(), now: { clock.now() })
        defer { MockURLProtocol.unregister(host: host) }

        MockURLProtocol.register(host: host) { request in
            let response = HTTPURLResponse(url: request.url!, statusCode: 200, httpVersion: nil, headerFields: nil)!
            return (response, fixtureData)
        }

        _ = try await client.fetchStatus(configuration: config)
        clock.advance(by: 0.5)
        do {
            _ = try await client.fetchStatus(configuration: config)
            XCTFail("Expected local rate limit error")
        } catch let error as CompanionError {
            XCTAssertEqual(error, .rateLimitedLocally)
        }

        clock.advance(by: 0.6)
        _ = try await client.fetchStatus(configuration: config)
    }

    func testUploadFrameMatchesProtocolAndSharedJPEG() async throws {
        let frameData = try FixtureLoader.loadData(named: "frame.jpg")
        let (host, config, client) = makeFixtureClient()
        let cameraID = CompanionProtocol.newCameraID()
        defer { MockURLProtocol.unregister(host: host) }

        MockURLProtocol.register(host: host) { request in
            XCTAssertEqual(request.httpMethod, "POST")
            XCTAssertEqual(request.url?.path(), "/v1/cameras/\(cameraID)/frame")
            XCTAssertEqual(request.value(forHTTPHeaderField: "Authorization"), "Bearer secret-token-xyz")
            XCTAssertEqual(request.value(forHTTPHeaderField: "Content-Type"), "image/jpeg")
            XCTAssertEqual(request.value(forHTTPHeaderField: "X-Ozton-Sequence"), "7")
            XCTAssertEqual(MockURLProtocol.readBody(from: request), frameData)
            let response = HTTPURLResponse(url: request.url!, statusCode: 204, httpVersion: nil, headerFields: nil)!
            return (response, Data())
        }

        try await client.uploadFrame(
            configuration: config,
            cameraID: cameraID,
            sequence: 7,
            jpegData: frameData
        )
    }

    func testUploadPoseMatchesProtocolAndSharedFixture() async throws {
        let poseData = try FixtureLoader.loadData(named: "pose.json")
        let fixture = try JSONDecoder().decode(PoseObservation.self, from: poseData)
        let pose = timestampedFixture(fixture)
        let fixtureHex = String(decoding: try FixtureLoader.loadData(named: "pose-v5.hex"), as: UTF8.self)
            .filter { !$0.isWhitespace }
        let digits = Array(fixtureHex)
        let bytes = try stride(from: 0, to: digits.count, by: 2).map {
            try XCTUnwrap(UInt8(String(digits[$0...$0 + 1]), radix: 16))
        }
        try Self.assertCameraRecording(Data(bytes), matches: pose)
        let (host, config, client) = makeFixtureClient()
        let cameraID = CompanionProtocol.newCameraID()
        defer { MockURLProtocol.unregister(host: host) }

        MockURLProtocol.register(host: host) { request in
            XCTAssertEqual(request.httpMethod, "POST")
            XCTAssertEqual(request.url?.path(), "/v1/cameras/\(cameraID)/poses")
            XCTAssertEqual(request.value(forHTTPHeaderField: "Authorization"), "Bearer secret-token-xyz")
            XCTAssertEqual(request.value(forHTTPHeaderField: "Content-Type"), OZLOG.contentType)
            let sent = MockURLProtocol.readBody(from: request)
            try Self.assertCameraRecording(sent, matches: pose)
            let response = HTTPURLResponse(url: request.url!, statusCode: 204, httpVersion: nil, headerFields: nil)!
            return (response, Data())
        }

        try await client.uploadPoses(configuration: config, cameraID: cameraID, poses: [pose])
    }

    func testUploadPoseWithSharedProjectionFixture() async throws {
        let poseData = try FixtureLoader.loadData(named: "projection.json")
        let fixture = try JSONDecoder().decode(PoseObservation.self, from: poseData)
        let pose = timestampedFixture(fixture)
        let (host, config, client) = makeFixtureClient()
        let cameraID = CompanionProtocol.newCameraID()
        defer { MockURLProtocol.unregister(host: host) }

        MockURLProtocol.register(host: host) { request in
            XCTAssertEqual(request.httpMethod, "POST")
            XCTAssertEqual(request.url?.path(), "/v1/cameras/\(cameraID)/poses")
            let sent = MockURLProtocol.readBody(from: request)
            try Self.assertCameraRecording(sent, matches: pose)
            let response = HTTPURLResponse(url: request.url!, statusCode: 204, httpVersion: nil, headerFields: nil)!
            return (response, Data())
        }

        try await client.uploadPoses(configuration: config, cameraID: cameraID, poses: [pose])
    }

    private static func assertCameraRecording(_ data: Data, matches pose: PoseObservation) throws {
        XCTAssertTrue(data.starts(with: OZLOG.header))
        var frames = Array(data.dropFirst(OZLOG.header.count))[...]
        func next() throws -> OzLog_Record {
            guard frames.count >= 6 else { throw CompanionError.invalidPoseBatch }
            XCTAssertEqual(Array(frames.prefix(2)), [0xd3, 0xfb])
            let count = Int(frames[frames.startIndex + 2]) | Int(frames[frames.startIndex + 3]) << 8
            guard frames.count >= count + 6 else { throw CompanionError.invalidPoseBatch }
            var buffer = ByteBuffer(bytes: Array(frames.dropFirst(4).prefix(count)))
            frames = frames.dropFirst(count + 6)
            return try getCheckedRoot(byteBuffer: &buffer, fileId: OzLog_Record.id)
        }
        let source = try next()
        XCTAssertEqual(source.payloadType, .streamsource)
        XCTAssertNil(source.timestampUs)
        let provenance: OzLog_StreamSource = try XCTUnwrap(source.payload(type: OzLog_StreamSource.self))
        XCTAssertEqual(provenance.category, .externalobservation)
        let record = try next()
        XCTAssertTrue(frames.isEmpty)
        XCTAssertEqual(record.timestampUs, pose.captureTimeUnixUs.map(UInt64.init))
        XCTAssertEqual(record.payloadType, .camerapose)
        let camera: OzLog_CameraPose = try XCTUnwrap(record.payload(type: OzLog_CameraPose.self))
        XCTAssertEqual(camera.sequence, pose.sequence)
        XCTAssertEqual(camera.position.xM, pose.xM)
        XCTAssertEqual(camera.position.yM, pose.yM)
        XCTAssertEqual(camera.position.headingRad, pose.headingRad)
        XCTAssertEqual(camera.fieldMap.id, pose.fieldMap?.id)
        XCTAssertEqual(camera.fieldMap.revision, pose.fieldMap.map { UInt64($0.revision) })
        XCTAssertEqual(camera.projection?.frameSequence, pose.projection?.frameSequence)
        XCTAssertEqual(camera.projection?.forward?.z, pose.projection?.forward.last)
        XCTAssertEqual(camera.projection?.fy, pose.projection?.fy)
    }

    private func timestampedFixture(_ fixture: PoseObservation) -> PoseObservation {
        PoseObservation(
            sequence: fixture.sequence, xM: fixture.xM, yM: fixture.yM, headingRad: fixture.headingRad,
            projection: fixture.projection, captureTimeUnixUs: 1_000_000,
            fieldMap: fixture.fieldMap ?? fixture.projection?.fieldMap ?? FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
        )
    }

    func testPoseBatchCountSequenceAndBodyLimits() async throws {
        let (_, config, client) = makeFixtureClient()
        let missingExposure = PoseObservation(sequence: 1, xM: 0, yM: 0, headingRad: 0)
        let pose = timestampedFixture(missingExposure)
        let duplicateExposure = PoseObservation(
            sequence: 2, xM: 0, yM: 0, headingRad: 0,
            captureTimeUnixUs: pose.captureTimeUnixUs, fieldMap: pose.fieldMap
        )
        let oversized = PoseObservation(
            sequence: 1, xM: 0, yM: 0, headingRad: 0,
            captureTimeUnixUs: 1_000_000, fieldMap: FieldMapIdentity(id: String(repeating: "a", count: 32 * 1024), revision: 1)
        )
        for poses in [[], Array(repeating: pose, count: 17), [pose, pose], [pose, duplicateExposure], [oversized], [missingExposure]] {
            do {
                try await client.uploadPoses(configuration: config, cameraID: "test", poses: poses)
                XCTFail("Invalid batches must be rejected before sending.")
            } catch let error as CompanionError {
                XCTAssertEqual(error, .invalidPoseBatch)
            }
        }
    }

    func testBlocksRedirectsWithoutForwardingCredentialsOrJPEG() async throws {
        let (host, config, client) = makeFixtureClient()
        let targetHost = makeUniqueTailscaleHost()
        let frameData = try FixtureLoader.loadData(named: "frame.jpg")
        let cameraID = CompanionProtocol.newCameraID()
        let targetHit = OSAllocatedUnfairLock<Bool>(initialState: false)
        defer {
            MockURLProtocol.unregister(host: host)
            MockURLProtocol.unregister(host: targetHost)
        }

        MockURLProtocol.register(host: targetHost) { request in
            targetHit.withLock { $0 = true }
            let response = HTTPURLResponse(url: request.url!, statusCode: 204, httpVersion: nil, headerFields: nil)!
            return (response, Data())
        }

        MockURLProtocol.register(host: host) { request in
            let response = HTTPURLResponse(
                url: request.url!,
                statusCode: 307,
                httpVersion: "HTTP/1.1",
                headerFields: ["Location": "http://\(targetHost):8080/stolen"]
            )!
            return (response, Data())
        }

        do {
            try await client.uploadFrame(
                configuration: config,
                cameraID: cameraID,
                sequence: 1,
                jpegData: frameData
            )
            XCTFail("Expected redirectBlocked error")
        } catch let error as CompanionError {
            XCTAssertEqual(error, .redirectBlocked(statusCode: 307))
            XCTAssertTrue(error.stopsPublishing)
            XCTAssertFalse(error.localizedDescription.contains(config.token))
        }
        XCTAssertFalse(targetHit.withLock { $0 }, "Redirect target must never receive token or JPEG body.")
    }

    func testErrorMappingDoesNotLeakToken() async throws {
        let (host, config, client) = makeFixtureClient()
        let cameraID = CompanionProtocol.newCameraID()
        let frameData = try FixtureLoader.loadData(named: "frame.jpg")
        defer { MockURLProtocol.unregister(host: host) }

        for (code, expected) in [
            (401, CompanionError.unauthorized(statusCode: 401)),
            (409, CompanionError.staleSequence),
            (429, CompanionError.capacityExceeded),
            (503, CompanionError.serverError(statusCode: 503)),
        ] {
            MockURLProtocol.register(host: host) { request in
                let response = HTTPURLResponse(url: request.url!, statusCode: code, httpVersion: nil, headerFields: nil)!
                return (response, Data())
            }
            do {
                try await client.uploadFrame(
                    configuration: config,
                    cameraID: cameraID,
                    sequence: 1,
                    jpegData: frameData
                )
                XCTFail("Expected HTTP \(code) error")
            } catch let error as CompanionError {
                XCTAssertEqual(error, expected)
                XCTAssertFalse(error.localizedDescription.contains(config.token))
            }
        }
    }
}

final class LockedClock: @unchecked Sendable {
    private let lock = NSLock()
    private var current: Date

    init(initial: Date) {
        self.current = initial
    }

    func now() -> Date {
        lock.lock()
        defer { lock.unlock() }
        return current
    }

    func advance(by interval: TimeInterval) {
        lock.lock()
        defer { lock.unlock() }
        current = current.addingTimeInterval(interval)
    }
}
