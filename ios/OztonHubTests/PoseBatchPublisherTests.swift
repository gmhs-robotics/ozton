import Foundation
import XCTest
@testable import OztonHub

@MainActor
final class PoseBatchPublisherTests: XCTestCase {
    private let time = Date(timeIntervalSince1970: 1_000)
    private let estimate = GpsPoseEstimate(
        xM: 0.1, yM: 0.2, zM: 0.9, headingRad: 0.45,
        reprojectionRMSEPx: 0.2, inlierRatio: 1, pointCount: 12,
        stripIDs: [1, 2], intrinsicsSource: .captureDevice,
        fieldMap: FieldMapIdentity(id: "ozton-vex-gps", revision: 1)
    )

    func testSustains120PoseOffersPerSecondWithOneRequestInFlight() async throws {
        let transport = PoseBatchTransport(latency: .milliseconds(10))
        let time = self.time
        let publisher = CameraPublisher(transport: transport, now: { time })
        _ = publisher.start(configuration: try config())
        defer { publisher.stop() }

        let start = ContinuousClock.now
        let captureStart = time.addingTimeInterval(-1)
        for index in 0..<120 {
            try await ContinuousClock().sleep(until: start + .seconds(Double(index) / 120))
            offer(index, from: captureStart, to: publisher)
        }
        try await until { publisher.stats.uploadedPoses == 120 }

        let requests = await transport.requests
        let count = await transport.maxInFlight
        XCTAssertEqual(count, 1)
        XCTAssertLessThan(requests.count, 35)
        XCTAssertGreaterThan(requests.count, 5)
        XCTAssertTrue(requests.allSatisfy { (1...16).contains($0.poses.count) })
        XCTAssertEqual(requests.flatMap(\.poses).map(\.sequence), Array(1...120))
        XCTAssertEqual(publisher.stats.droppedPoses, 0)
        XCTAssertEqual(publisher.stats.uploadedFrames, 0)
        let elapsed = start.duration(to: .now)
        print("120 synthetic pose offers delivered in \(elapsed), \(requests.count) requests, peak \(count) in flight")
    }

    func testBackpressureShedsOldestAndPreservesTimestampsAndSequenceGaps() async throws {
        let transport = PoseBatchTransport(holdFirst: true)
        let time = self.time
        let publisher = CameraPublisher(transport: transport, now: { time })
        _ = publisher.start(configuration: try config())
        defer { publisher.stop() }

        let captureStart = time.addingTimeInterval(-1)
        offer(0, from: captureStart, to: publisher)
        try await until { await transport.firstIsHeld }
        for index in 1...50 {
            offer(index, from: captureStart, to: publisher)
        }
        let heldCount = await transport.requests.count
        XCTAssertEqual(heldCount, 1)
        XCTAssertEqual(publisher.stats.droppedPoses, 18)
        await transport.release()

        try await until { publisher.stats.uploadedPoses == 33 }
        let requests = await transport.requests
        XCTAssertEqual(requests.map { $0.poses.count }, [1, 16, 16])
        let expected = [0] + Array(19...50)
        XCTAssertEqual(requests.flatMap(\.poses).map(\.sequence), expected.map { UInt64($0 + 1) })
        XCTAssertEqual(
            requests.flatMap(\.poses).map(\.captureTimeUnixUs),
            expected.map { stamp(captureStart, index: $0) }
        )
    }

    func testPendingExpiresAndDuplicateOrOutOfOrderExposureIsRejected() async throws {
        let transport = PoseBatchTransport(holdFirst: true)
        let clock = LockedClock(initial: time)
        let publisher = CameraPublisher(transport: transport, now: { clock.now() })
        _ = publisher.start(configuration: try config())
        defer { publisher.stop() }

        let captureStart = time.addingTimeInterval(-1)
        offer(0, from: captureStart, to: publisher)
        try await until { await transport.firstIsHeld }
        offer(1, from: captureStart, to: publisher)
        offer(1, from: captureStart, to: publisher)
        offer(0, from: captureStart, to: publisher)
        clock.advance(by: 3)
        offer(0, from: clock.now(), to: publisher)
        await transport.release()

        try await until { publisher.stats.uploadedPoses == 2 }
        let requests = await transport.requests
        XCTAssertEqual(requests.flatMap(\.poses).map(\.sequence), [1, 3])
        XCTAssertEqual(publisher.stats.droppedPoses, 3)
    }

    func testModeChangeAndReconnectCancelOldWorkWhileKeepingOneLane() async throws {
        let transport = PoseBatchTransport(holdFirst: true)
        let time = self.time
        let publisher = CameraPublisher(transport: transport, now: { time })
        let oldID = publisher.start(configuration: try config())
        defer { publisher.stop() }

        let captureStart = time.addingTimeInterval(-1)
        offer(0, from: captureStart, to: publisher)
        try await until { await transport.firstIsHeld }
        offer(1, from: captureStart, to: publisher)
        publisher.setPreviewEnabled(true)
        publisher.setPreviewEnabled(false)
        XCTAssertEqual(publisher.cameraID, oldID)
        XCTAssertEqual(publisher.stats.droppedPoses, 1)
        offer(2, from: captureStart, to: publisher)
        XCTAssertEqual(publisher.stats.lastPoseSequence, 3)

        let nextID = publisher.start(configuration: try config(port: 8081))
        offer(3, from: captureStart, to: publisher)
        let heldCount = await transport.requests.count
        XCTAssertEqual(heldCount, 1)
        await transport.release()
        try await until { publisher.stats.uploadedPoses == 1 }

        let requests = await transport.requests
        XCTAssertEqual(requests.map(\.cameraID), [oldID, nextID])
        XCTAssertEqual(requests.map(\.port), [8080, 8081])
        XCTAssertEqual(requests.flatMap(\.poses).map(\.sequence), [1, 1])
        XCTAssertEqual(requests.last?.poses.first?.captureTimeUnixUs, stamp(captureStart, index: 3))
    }

    func testManualSendSharesLaneAndBufferedRobotReferencesRecheckTheirLock() async throws {
        let transport = PoseBatchTransport(holdFirst: true)
        let time = self.time
        let configuration = try config()
        let publisher = CameraPublisher(transport: transport, now: { time })
        var verified = true
        let liveID = publisher.start(configuration: configuration, isRobotReferenceVerified: { _ in verified })
        defer { publisher.stop() }
        let captureStart = time.addingTimeInterval(-0.1)
        let lock = UUID().uuidString.lowercased()
        func reference(_ index: Int) -> RobotReference {
            RobotReference(
                lockID: lock, tagID: 200, captureUnixUs: stamp(captureStart, index: index),
                xM: 0, yM: 0, headingRad: 0, confidence: 0.9, reprojectionRMSEPx: 0.1
            )
        }

        offer(0, from: captureStart, to: publisher, take: { reference(0) })
        try await until { await transport.firstIsHeld }
        offer(1, from: captureStart, to: publisher, take: { reference(1) })
        offer(2, from: captureStart, to: publisher, take: { reference(1) })
        verified = false

        var manualReserved = false
        let manual = Task {
            manualReserved = true
            try await publisher.sendManualPose(configuration: configuration, cameraID: "manual") {
                self.estimate.asPoseObservation(sequence: 1, captureTimeUnixUs: self.stamp(captureStart, index: 3))
            }
        }
        try await until { manualReserved }
        await transport.release()
        try await manual.value
        try await until { publisher.stats.uploadedPoses == 3 }

        let requests = await transport.requests
        XCTAssertEqual(requests.map(\.cameraID), [liveID, "manual", liveID])
        XCTAssertEqual(requests.first?.poses.first?.robotReference, reference(0))
        XCTAssertEqual(requests.last?.poses.map(\.sequence), [2, 3])
        XCTAssertTrue(requests.last?.poses.allSatisfy { $0.robotReference == nil } == true)
        let count = await transport.maxInFlight
        XCTAssertEqual(count, 1)
    }

    func testTransientFailureRetriesTheSameBatchBeforeNewSamples() async throws {
        let transport = PoseBatchTransport(holdFirst: true, firstError: .networkFailure("connection lost"))
        let time = self.time
        let publisher = CameraPublisher(transport: transport, now: { time })
        _ = publisher.start(configuration: try config())
        defer { publisher.stop() }
        let captureStart = time.addingTimeInterval(-0.1)

        offer(0, from: captureStart, to: publisher)
        try await until { await transport.firstIsHeld }
        offer(1, from: captureStart, to: publisher)
        await transport.release()
        try await until { publisher.stats.uploadedPoses == 2 }

        let requests = await transport.requests
        XCTAssertEqual(requests.map { $0.poses.map(\.sequence) }, [[1], [1], [2]])
        XCTAssertEqual(requests.first?.poses, requests.dropFirst().first?.poses)
        XCTAssertEqual(publisher.stats.failedPoses, 0)
        let inFlight = await transport.maxInFlight
        XCTAssertEqual(inFlight, 1)
    }

    func testExpiredBatchYieldsToTheNextSample() async throws {
        let transport = PoseBatchTransport(holdFirst: true, firstError: .serverError(statusCode: 503))
        let clock = LockedClock(initial: time)
        let publisher = CameraPublisher(transport: transport, now: clock.now)
        _ = publisher.start(configuration: try config())
        defer { publisher.stop() }

        offer(0, from: time.addingTimeInterval(-0.1), to: publisher)
        try await until { await transport.firstIsHeld }
        clock.advance(by: 3)
        offer(0, from: clock.now().addingTimeInterval(-0.1), to: publisher)
        await transport.release()
        try await until { publisher.stats.uploadedPoses == 1 }

        let requests = await transport.requests
        XCTAssertEqual(requests.map { $0.poses.map(\.sequence) }, [[1], [2]])
        XCTAssertEqual(publisher.stats.failedPoses, 1)
    }

    func testRetrySkipsAPayloadAfterRobotPoseIsNoLongerEligible() async throws {
        let transport = PoseBatchTransport(holdFirst: true, firstError: .networkFailure("connection lost"))
        let time = self.time
        let publisher = CameraPublisher(transport: transport, now: { time })
        var verified = true
        _ = publisher.start(configuration: try config(), isRobotReferenceVerified: { _ in verified })
        defer { publisher.stop() }
        let captureStart = time.addingTimeInterval(-0.1)
        let reference = RobotReference(
            lockID: UUID().uuidString.lowercased(), tagID: 200, captureUnixUs: stamp(captureStart, index: 0),
            xM: 0, yM: 0, headingRad: 0, confidence: 0.9, reprojectionRMSEPx: 0.1
        )

        offer(0, from: captureStart, to: publisher, take: { reference })
        try await until { await transport.firstIsHeld }
        verified = false
        offer(1, from: captureStart, to: publisher)
        await transport.release()
        try await until { publisher.stats.uploadedPoses == 1 }

        let requests = await transport.requests
        XCTAssertEqual(requests.map { $0.poses.map(\.sequence) }, [[1], [2]])
        XCTAssertEqual(requests.first?.poses.first?.robotReference, reference)
        XCTAssertEqual(publisher.stats.failedPoses, 1)
    }

    private func config(port: Int = 8080) throws -> CompanionConfiguration {
        try CompanionConfiguration(rawBaseURL: "http://127.0.0.1:\(port)", rawToken: "fixture")
    }

    private func stamp(_ start: Date, index: Int) -> Int64 {
        Int64((start.timeIntervalSince1970 * 1_000_000 + Double(index) * 1_000_000 / 120).rounded())
    }

    private func offer(_ index: Int, from start: Date, to publisher: CameraPublisher, take: (() -> RobotReference?)? = nil) {
        let exposure = stamp(start, index: index)
        publisher.submitPoseObservation(
            estimate, capturedAt: Date(timeIntervalSince1970: Double(exposure) / 1_000_000),
            captureTimeUnixUs: exposure, takeRobotReference: take
        )
    }

    private func until(_ predicate: @escaping @MainActor () async -> Bool) async throws {
        let deadline = ContinuousClock.now + .seconds(2)
        while await !predicate() {
            guard ContinuousClock.now < deadline else { throw TestError.timedOut }
            try await Task.sleep(for: .milliseconds(5))
        }
    }

    private enum TestError: Error { case timedOut }
}

private actor PoseBatchTransport: CompanionTransport {
    struct Request: Sendable {
        let cameraID: String
        let port: Int
        let poses: [PoseObservation]
    }

    private let holdFirst: Bool
    private let latency: Duration
    private let firstError: CompanionError?
    private var continuation: CheckedContinuation<Void, Never>?
    private var inFlight = 0
    private(set) var maxInFlight = 0
    private(set) var requests: [Request] = []

    init(holdFirst: Bool = false, latency: Duration = .zero, firstError: CompanionError? = nil) {
        self.holdFirst = holdFirst
        self.latency = latency
        self.firstError = firstError
    }

    var firstIsHeld: Bool { continuation != nil }

    func fetchStatus(configuration: CompanionConfiguration) async throws -> HubStatus {
        HubStatus(schemaVersion: 1, sessions: [])
    }

    func uploadFrame(configuration: CompanionConfiguration, cameraID: String, sequence: UInt64, jpegData: Data) async throws {}

    func uploadPoses(configuration: CompanionConfiguration, cameraID: String, poses: [PoseObservation]) async throws {
        inFlight += 1
        maxInFlight = max(maxInFlight, inFlight)
        defer { inFlight -= 1 }
        requests.append(Request(cameraID: cameraID, port: configuration.baseURL.port ?? 0, poses: poses))
        let first = requests.count == 1
        if holdFirst, first {
            await withCheckedContinuation { continuation = $0 }
        }
        try await Task.sleep(for: latency)
        if first, let firstError { throw firstError }
    }

    func release() {
        continuation?.resume()
        continuation = nil
    }
}
