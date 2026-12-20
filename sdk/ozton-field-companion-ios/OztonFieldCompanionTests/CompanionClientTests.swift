import Foundation
import os
import XCTest
@testable import OztonFieldCompanion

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
        let pose = try JSONDecoder().decode(PoseObservation.self, from: poseData)
        let (host, config, client) = makeFixtureClient()
        let cameraID = CompanionProtocol.newCameraID()
        defer { MockURLProtocol.unregister(host: host) }

        MockURLProtocol.register(host: host) { request in
            XCTAssertEqual(request.httpMethod, "POST")
            XCTAssertEqual(request.url?.path(), "/v1/cameras/\(cameraID)/pose")
            XCTAssertEqual(request.value(forHTTPHeaderField: "Authorization"), "Bearer secret-token-xyz")
            XCTAssertEqual(request.value(forHTTPHeaderField: "Content-Type"), "application/json")
            let sent = try JSONDecoder().decode(PoseObservation.self, from: MockURLProtocol.readBody(from: request))
            XCTAssertEqual(sent, pose)
            let response = HTTPURLResponse(url: request.url!, statusCode: 204, httpVersion: nil, headerFields: nil)!
            return (response, Data())
        }

        try await client.uploadPose(configuration: config, cameraID: cameraID, pose: pose)
    }

    func testUploadPoseWithSharedProjectionFixture() async throws {
        let poseData = try FixtureLoader.loadData(named: "projection.json")
        let pose = try JSONDecoder().decode(PoseObservation.self, from: poseData)
        let (host, config, client) = makeFixtureClient()
        let cameraID = CompanionProtocol.newCameraID()
        defer { MockURLProtocol.unregister(host: host) }

        MockURLProtocol.register(host: host) { request in
            XCTAssertEqual(request.httpMethod, "POST")
            XCTAssertEqual(request.url?.path(), "/v1/cameras/\(cameraID)/pose")
            let sent = try JSONDecoder().decode(PoseObservation.self, from: MockURLProtocol.readBody(from: request))
            XCTAssertEqual(sent, pose)
            let response = HTTPURLResponse(url: request.url!, statusCode: 204, httpVersion: nil, headerFields: nil)!
            return (response, Data())
        }

        try await client.uploadPose(configuration: config, cameraID: cameraID, pose: pose)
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

private final class LockedClock: @unchecked Sendable {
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
