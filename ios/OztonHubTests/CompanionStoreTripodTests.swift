import Foundation
import ImageIO
import os
import simd
import XCTest
@testable import OztonHub

@MainActor
private final class MockCameraMotionMonitor: CameraMotionMonitoring {
    var isAvailable: Bool = true
    var currentAttitude: CameraAttitude?
    private var handler: (@MainActor (CameraAttitude) -> Void)?
    private(set) var startCount = 0
    private(set) var stopCount = 0

    func start(onAttitude: @escaping @MainActor (CameraAttitude) -> Void) {
        startCount += 1
        handler = onAttitude
    }

    func stop() {
        stopCount += 1
        handler = nil
    }

    func emit(yawDeg: Double) {
        guard let attitude = CameraAttitude(
            quaternion: simd_quatd(angle: yawDeg * .pi / 180.0, axis: SIMD3(0, 0, 1))
        ) else { return }
        currentAttitude = attitude
        handler?(attitude)
    }
}

private final class StubHubURLProtocol: URLProtocol, @unchecked Sendable {
    typealias Handler = @Sendable (URLRequest) throws -> (HTTPURLResponse, Data)
    private static let state = OSAllocatedUnfairLock<Handler?>(initialState: nil)

    static func install(_ handler: @escaping Handler) {
        state.withLock { $0 = handler }
    }

    static func reset() {
        state.withLock { $0 = nil }
    }

    override class func canInit(with request: URLRequest) -> Bool { true }
    override class func canonicalRequest(for request: URLRequest) -> URLRequest { request }

    override func startLoading() {
        guard let handler = Self.state.withLock({ $0 }) else {
            client?.urlProtocol(self, didFailWithError: URLError(.cannotConnectToHost))
            return
        }
        do {
            let (response, data) = try handler(request)
            client?.urlProtocol(self, didReceive: response, cacheStoragePolicy: .notAllowed)
            client?.urlProtocol(self, didLoad: data)
            client?.urlProtocolDidFinishLoading(self)
        } catch {
            client?.urlProtocol(self, didFailWithError: error)
        }
    }

    override func stopLoading() {}
}

@MainActor
final class CompanionStoreTripodTests: XCTestCase {
    private let fieldMap = GPSField.portable.identity

    override func tearDown() {
        StubHubURLProtocol.reset()
        super.tearDown()
    }

    private func makeDefaults() -> UserDefaults {
        let suite = "best.eli.oztonhub.tests.\(UUID().uuidString)"
        let defaults = UserDefaults(suiteName: suite)!
        defaults.removePersistentDomain(forName: suite)
        return defaults
    }

    private func makeClient(
        uploadedPoses: OSAllocatedUnfairLock<[Data]>? = nil
    ) -> CompanionClient {
        let config = URLSessionConfiguration.ephemeral
        config.protocolClasses = [StubHubURLProtocol.self]
        let session = URLSession(configuration: config)
        StubHubURLProtocol.install { request in
            let url = request.url!
            if url.path == "/v1/status" {
                let status = HubStatus(schemaVersion: 1, sessions: [])
                let data = try JSONEncoder().encode(status)
                let response = HTTPURLResponse(url: url, statusCode: 200, httpVersion: nil, headerFields: nil)!
                return (response, data)
            }
            if url.path.hasSuffix("/poses"), let body = Self.readBody(request) {
                uploadedPoses?.withLock { $0.append(body) }
            }
            let response = HTTPURLResponse(url: url, statusCode: 204, httpVersion: nil, headerFields: nil)!
            return (response, Data())
        }
        return CompanionClient(session: session)
    }

    private nonisolated static func readBody(_ request: URLRequest) -> Data? {
        if let body = request.httpBody { return body }
        guard let stream = request.httpBodyStream else { return nil }
        stream.open()
        defer { stream.close() }
        var data = Data()
        let bufferSize = 4096
        let buffer = UnsafeMutablePointer<UInt8>.allocate(capacity: bufferSize)
        defer { buffer.deallocate() }
        while stream.hasBytesAvailable {
            let read = stream.read(buffer, maxLength: bufferSize)
            if read <= 0 { break }
            data.append(buffer, count: read)
        }
        return data
    }

    private func makeIntrinsics() -> CameraIntrinsics {
        CameraIntrinsics(fx: 1400, fy: 1400, cx: 960, cy: 540, width: 1920, height: 1080, source: .captureDevice)
    }

    private func makeFrame(
        id: UInt64,
        exposureUnixUs: Int64,
        orientation: CGImagePropertyOrientation = .right,
        intrinsics: CameraIntrinsics? = nil,
        calibrationID: UUID? = nil,
        robotReference: RobotReference? = nil
    ) -> LiveCameraFrame {
        let k = intrinsics ?? makeIntrinsics()
        let pose = GpsPoseEstimate(
            xM: 0.20,
            yM: -0.90,
            zM: 1.15,
            headingRad: 0.0,
            reprojectionRMSEPx: 0.5,
            inlierRatio: 1.0,
            pointCount: 16,
            stripIDs: [1, 2],
            intrinsicsSource: k.source,
            forwardVector: SIMD3(0, 1, 0),
            upVector: SIMD3(0, 0, 1),
            intrinsics: k,
            fieldMap: fieldMap
        )
        let capturedAt = Date(timeIntervalSince1970: Double(exposureUnixUs) / 1_000_000)
        let metrics = ScannerMetrics(
            gpuTimeMs: 1.0,
            commandTimeMs: 1.5,
            totalTimeMs: 2.0,
            analyzedFPS: 30.0,
            droppedFrames: 0,
            frameWidth: k.width,
            frameHeight: k.height,
            orientation: orientation,
            intrinsics: k,
            capturedAt: capturedAt
        )
        return LiveCameraFrame(
            id: id,
            capturedAt: capturedAt,
            captureUnixUs: UInt64(exposureUnixUs),
            analysis: FieldAnalysis(outlines: [], pose: pose, status: .localized),
            metrics: metrics,
            robotReference: robotReference,
            detectRobotTags: calibrationID != nil,
            exposureUnixUs: exposureUnixUs,
            calibrationID: calibrationID
        )
    }

    func testBufferedFixSurvivesFollowingMissAndKeepsItsOwnExposure() async throws {
        let (frames, continuation) = CompanionStore.cameraFrameStream()
        let reference = RobotReference(
            lockID: UUID().uuidString.lowercased(), tagID: 201, captureUnixUs: 1_000_000,
            xM: 0.1, yM: 0.2, headingRad: 0.3, confidence: 0.9, reprojectionRMSEPx: 0.4
        )
        continuation.yield(makeFrame(id: 1, exposureUnixUs: reference.captureUnixUs, robotReference: reference))
        continuation.yield(makeFrame(id: 2, exposureUnixUs: 1_200_000))
        continuation.finish()

        var queue = PoseBatchQueue()
        let now = Date(timeIntervalSince1970: 1.47)
        for await frame in frames {
            let pose = try XCTUnwrap(frame.analysis.pose).asPoseObservation(
                sequence: frame.id, captureTimeUnixUs: frame.exposureUnixUs, robotReference: frame.robotReference
            )
            XCTAssertEqual(queue.append(pose, capturedAt: frame.capturedAt, now: now), 0)
        }
        XCTAssertLessThanOrEqual(try XCTUnwrap(queue.readyAt), ContinuousClock.now)
        let poses = queue.take(now: now).batch
        XCTAssertEqual(poses.map(\.captureTimeUnixUs), [1_000_000, 1_200_000])
        XCTAssertEqual(poses.map(\.robotReference), [reference, nil])
        XCTAssertTrue(PoseBatch(poses: poses).isValid)
    }

    func testSavedHubMigrationReplacementAndRemoval() throws {
        let pin = String(repeating: "a", count: 64)
        let legacy = Data("""
        {"url":"https://192.168.1.2:8710","token":"original","fingerprint":"\(pin)"}
        """.utf8)
        var directory = try HubPairing(data: legacy)
        let id = directory.cameraID
        let first = try XCTUnwrap(directory.hubs.first)
        let second = try CompanionConfiguration(
            rawBaseURL: "https://192.168.1.3:8710", rawToken: "second", rawFingerprint: pin
        )
        try directory.remember(second)
        try directory.remember(CompanionConfiguration(
            rawBaseURL: first.baseURL.absoluteString + "/", rawToken: "replacement", rawFingerprint: pin
        ))
        var restored = try HubPairing(data: directory.encoded())
        XCTAssertEqual(restored.hubs.map(\.baseURL), [first.baseURL, second.baseURL])
        XCTAssertEqual(restored.hubs.first?.token, "replacement")
        XCTAssertThrowsError(try restored.remember(CompanionConfiguration(
            rawBaseURL: "http://127.0.0.1", rawToken: "local"
        )))
        restored.forget(first.baseURL)
        XCTAssertEqual(restored.hubs.map(\.baseURL), [second.baseURL])
        restored.forget(second.baseURL)
        XCTAssertEqual(try HubPairing(data: restored.encoded()).cameraID, id)
        XCTAssertThrowsError(try HubPairing(data: Data("broken".utf8)))
    }

    func testCameraIdentityAndSequenceSurviveRestartAndHubSwitch() throws {
        let publisher = CameraPublisher(transport: makeClient())
        let first = try CompanionConfiguration(rawBaseURL: "http://localhost:8710", rawToken: "one")
        let second = try CompanionConfiguration(rawBaseURL: "http://localhost:8711", rawToken: "two")
        let id = try HubPairing().cameraID
        publisher.selectCamera(id, at: first.baseURL, lastSequence: 40)
        XCTAssertEqual(publisher.start(configuration: first), id)
        XCTAssertEqual(publisher.nextSequence(at: first.baseURL), 41)
        XCTAssertNil(publisher.claimManualSequence(at: first.baseURL, exposure: 10))
        publisher.stop()
        XCTAssertEqual(publisher.claimManualSequence(at: first.baseURL, exposure: 10), 42)
        XCTAssertNil(publisher.claimManualSequence(at: first.baseURL, exposure: 10))
        XCTAssertEqual(publisher.start(configuration: first), id)
        XCTAssertEqual(publisher.nextSequence(at: first.baseURL), 43)
        publisher.stop()
        publisher.selectCamera(id, at: second.baseURL, lastSequence: 0)
        XCTAssertEqual(publisher.nextSequence(at: second.baseURL), 1)
        publisher.selectCamera(id, at: first.baseURL, lastSequence: 41)
        XCTAssertEqual(publisher.nextSequence(at: first.baseURL), 44)
    }

    func testChangingHubsStopsPublishingAndKeepsThePhoneIdentity() async throws {
        let store = CompanionStore(client: makeClient(), defaults: makeDefaults())
        defer { store.disconnect() }
        store.hubURLInput = "http://localhost:8710"
        store.pairingTokenInput = "one"
        await store.connect()
        store.startPoseStreamIfConnected()
        XCTAssertTrue(store.publisher.isPublishing)
        let id = store.publisher.cameraID
        store.hubURLInput = "http://localhost:8711"
        store.pairingTokenInput = "two"
        await store.connect()
        XCTAssertTrue(store.isConnected)
        XCTAssertFalse(store.publisher.isPublishing)
        XCTAssertEqual(store.publisher.cameraID, id)
        XCTAssertEqual(store.selectedHub?.port, 8711)
        XCTAssertTrue(store.savedHubs.isEmpty)
    }

    func testCalibrationConvergesLocksAutoStartsLiveStreamAndPreservesTagPreference() async throws {
        let motion = MockCameraMotionMonitor()
        let uploads = OSAllocatedUnfairLock<[Data]>(initialState: [])
        let store = CompanionStore(
            client: makeClient(uploadedPoses: uploads),
            motionMonitor: motion,
            calibrator: TripodGPSCalibrator(minSamples: 3, minSpanSeconds: 0.2),
            defaults: makeDefaults()
        )
        defer { store.disconnect() }

        store.hubURLInput = "http://127.0.0.1:42000"
        store.pairingTokenInput = "test-token"
        await store.connect()
        XCTAssertTrue(store.isConnected)
        XCTAssertFalse(store.detectRobotTags)

        store.updateLocalTags([
            ChassisTagMount(id: 201, sizeM: 0.1, heightM: 0.2, rightM: 0, forwardM: 0, topYawRad: 0)
        ])

        store.beginTripodCalibrationSession()
        XCTAssertTrue(store.isTripodCalibrating)
        XCTAssertFalse(store.effectiveDetectRobotTags)
        XCTAssertFalse(store.publisher.isPublishing)
        motion.emit(yawDeg: 0.0)

        let nowUs = Int64(Date().timeIntervalSince1970 * 1_000_000) - 500_000
        for i in 0..<4 {
            let frame = makeFrame(id: UInt64(i + 1), exposureUnixUs: nowUs + Int64(i) * 100_000)
            store.processIncomingCameraFrame(frame)
        }

        let lock = try XCTUnwrap(store.lockedCameraCalibration)
        XCTAssertTrue(store.isTripodTrackingLocked)
        XCTAssertTrue(store.effectiveDetectRobotTags)
        XCTAssertFalse(store.detectRobotTags) // Persisted standby preference remains untouched.
        XCTAssertTrue(store.publisher.isPublishing)

        // Stale GPS frame carrying calibrationID == nil must be rejected while locked.
        store.processIncomingCameraFrame(makeFrame(id: 50, exposureUnixUs: nowUs + 450_000, calibrationID: nil))
        XCTAssertNil(store.liveFrame)

        // Wait briefly so the next exposure timestamp is strictly >= publishRequestedAt and <= now.
        try await Task.sleep(for: .milliseconds(15))
        // Fresh locked frame with matching robot tag session updates liveFrame and feeds publisher.
        let sessionID = try XCTUnwrap(store.robotTagSessionID)
        let freshUs = Int64(Date().timeIntervalSince1970 * 1_000_000) - 1_000
        let robotRef = RobotReference(
            lockID: sessionID.uuidString.lowercased(),
            tagID: 201,
            captureUnixUs: freshUs,
            xM: 0.1,
            yM: 0.2,
            headingRad: 0.3,
            confidence: 0.9,
            reprojectionRMSEPx: 0.4
        )
        let lockedFrame = makeFrame(
            id: 51,
            exposureUnixUs: freshUs,
            calibrationID: lock.id,
            robotReference: robotRef
        )
        store.processIncomingCameraFrame(lockedFrame)
        XCTAssertEqual(store.liveFrame?.id, 51)
        XCTAssertEqual(store.publisher.stats.lastPoseSequence, 1)

        // Exercise the production batch timer, OZLOG encoder and POST to the stub Hub.
        let deadline = ContinuousClock.now.advanced(by: .seconds(2))
        while store.publisher.stats.uploadedPoses == 0 && store.publisher.stats.failedPoses == 0
                && ContinuousClock.now < deadline {
            try await Task.sleep(for: .milliseconds(10))
        }
        XCTAssertEqual(store.publisher.stats.uploadedPoses, 1, store.publisher.lastErrorMessage ?? "No upload")
        let bodies = uploads.withLock { $0 }
        XCTAssertEqual(bodies.count, 1)
        let body = try XCTUnwrap(bodies.first)
        XCTAssertTrue(body.starts(with: OZLOG.header))
        XCTAssertNotNil(body.range(of: Data(robotRef.lockID.utf8)))

        // Moving the tripod invalidates the lock, stops publishing, and clears stale state.
        motion.emit(yawDeg: 3.5)
        guard case .invalidated(let reason) = store.tripodState else {
            return XCTFail("Expected camera-moved invalidation")
        }
        if case .cameraMoved(let angle) = reason {
            XCTAssertGreaterThan(angle, 1.5)
        } else {
            XCTFail("Expected cameraMoved reason, got \(reason)")
        }
        XCTAssertFalse(store.publisher.isPublishing)
        XCTAssertFalse(store.canSendPose())
        XCTAssertNil(store.liveFrame)
        XCTAssertFalse(store.effectiveDetectRobotTags)

        // Late frame from the invalidated calibration must be ignored.
        store.processIncomingCameraFrame(makeFrame(id: 52, exposureUnixUs: freshUs + 20_000, calibrationID: lock.id))
        XCTAssertNil(store.liveFrame)
    }

    func testCancelAndRescanPreserveCleanState() async throws {
        let motion = MockCameraMotionMonitor()
        let store = CompanionStore(
            client: makeClient(),
            motionMonitor: motion,
            calibrator: TripodGPSCalibrator(minSamples: 3, minSpanSeconds: 0.2),
            defaults: makeDefaults()
        )
        defer { store.disconnect() }

        store.beginTripodCalibrationSession()
        XCTAssertTrue(store.isTripodCalibrating)
        store.cancelTripodCalibration()
        XCTAssertEqual(store.tripodState, .idle)
        XCTAssertGreaterThanOrEqual(motion.stopCount, 1)

        // Re-lock and verify orientation change invalidates calibration.
        store.beginTripodCalibrationSession()
        motion.emit(yawDeg: 0.0)
        let nowUs = Int64(Date().timeIntervalSince1970 * 1_000_000) - 500_000
        for i in 0..<4 {
            store.processIncomingCameraFrame(makeFrame(id: UInt64(i + 1), exposureUnixUs: nowUs + Int64(i) * 100_000))
        }
        XCTAssertTrue(store.isTripodTrackingLocked)

        store.updateInterfaceOrientation(.up)
        XCTAssertEqual(store.tripodState, .invalidated(.orientationChanged))

        // Re-scan clears invalidation and restarts calibration cleanly.
        store.beginTripodCalibrationSession()
        XCTAssertTrue(store.isTripodCalibrating)
    }
}
