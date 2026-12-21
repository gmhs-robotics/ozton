import CryptoKit
import Foundation
import XCTest
@testable import OztonHub

final class CompanionDiagnosticsTests: XCTestCase {
    func testSpoolSurvivesReopenAndMatchesOnlyTheOriginalPairing() async throws {
        let directory = try makeDirectory()
        let key = SymmetricKey(size: .bits256)
        let clock = LockedClock(initial: Date(timeIntervalSince1970: 1_000))
        let original = try configuration()
        let first = CameraDiagnosticEvent(level: .info, component: .scanner, message: "First", at: clock.now())
        let spool = CompanionDiagnosticSpool(directory: directory, now: { clock.now() }, loadKey: { key })
        await spool.append(first, for: original)

        let disk = try String(contentsOf: directory.appending(path: "pending.json"), encoding: .utf8)
        XCTAssertFalse(disk.contains(original.token))
        XCTAssertFalse(disk.contains(original.baseURL.host()!))
        XCTAssertFalse(disk.contains(String(repeating: "a", count: 64)))

        let reopened = CompanionDiagnosticSpool(directory: directory, now: { clock.now() }, loadKey: { key })
        for other in [
            try configuration(port: 8444), try configuration(token: "test-token-2"),
            try configuration(fingerprint: "b"), try configuration(fingerprint: ""),
        ] {
            let unrelated = await reopened.batch(for: other)
            XCTAssertTrue(unrelated.isEmpty)
        }
        let transmitted = await reopened.batch(for: original)
        XCTAssertEqual(transmitted.map(\.event.message), ["First"])

        let second = CameraDiagnosticEvent(level: .info, component: .scanner, message: "Second", at: clock.now())
        await reopened.append(second, for: original)
        await reopened.acknowledge(transmitted)
        let afterAck = CompanionDiagnosticSpool(directory: directory, now: { clock.now() }, loadKey: { key })
        let remaining = await afterAck.batch(for: original)
        XCTAssertEqual(remaining.map(\.event.message), ["Second"])

        clock.advance(by: 15 * 60 + 1)
        let expired = await afterAck.batch(for: original)
        XCTAssertTrue(expired.isEmpty)
        XCTAssertFalse(FileManager.default.fileExists(atPath: directory.appending(path: "pending.json").path))
    }

    func testSpoolBoundsEventsAndSplitsLargeBatchesWithinHubLimits() async throws {
        let directory = try makeDirectory()
        let key = SymmetricKey(size: .bits256)
        let config = try configuration()
        let spool = CompanionDiagnosticSpool(directory: directory, loadKey: { key })

        for index in 0...CompanionDiagnosticSpool.capacity {
            await spool.append(.init(
                level: .warning, component: .capture,
                message: "\(index)\n" + String(repeating: "🧭", count: 256)
            ), for: config)
        }

        var delivered: [Int] = []
        while true {
            let batch = await spool.batch(for: config)
            if batch.isEmpty { break }
            let messages = batch.map(\.event.message)
            let encoded = try XCTUnwrap(CameraDiagnosticEvent.encodedBatch(batch.map(\.event)))
            XCTAssertLessThanOrEqual(encoded.count, CompanionProtocol.maxDiagnosticBatchBytes)
            XCTAssertLessThan(batch.count, CompanionProtocol.maxDiagnosticEvents)
            for message in messages {
                XCTAssertFalse(message.contains("\n"))
                delivered.append(try XCTUnwrap(Int(message.prefix(while: \.isNumber))))
            }
            await spool.acknowledge(batch)
        }
        XCTAssertEqual(delivered, Array(1...CompanionDiagnosticSpool.capacity))
    }

    @MainActor
    func testTransientFailuresRetryPersistedBatchAndAckOnlyAfterSuccess() async throws {
        let directory = try makeDirectory()
        let key = SymmetricKey(size: .bits256)
        let config = try configuration()
        let spool = CompanionDiagnosticSpool(directory: directory, loadKey: { key })
        let transport = DiagnosticTestTransport(failures: [.capacityExceeded, .serverError(statusCode: 503)])
        let diagnostics = CompanionDiagnostics(spool: spool, send: transport.post)
        defer { diagnostics.stop() }
        await spool.append(.init(level: .info, component: .scanner, message: "Retained"), for: config)
        diagnostics.start(configuration: config)

        try await Self.until { await transport.attempts.count == 3 }
        try await Self.until { await spool.batch(for: config).isEmpty }

        let attempts = await transport.attempts
        XCTAssertEqual(attempts.map(\.messages), [["Retained"], ["Retained"], ["Retained"]])
        XCTAssertGreaterThanOrEqual(attempts[0].at.duration(to: attempts[1].at), .milliseconds(250))
        XCTAssertGreaterThanOrEqual(attempts[1].at.duration(to: attempts[2].at), .milliseconds(500))
    }

    @MainActor
    func testRecordSurvivesNetworkFailureAndRestartsWithTheSamePairing() async throws {
        let directory = try makeDirectory()
        let key = SymmetricKey(size: .bits256)
        let config = try configuration()
        let spool = CompanionDiagnosticSpool(directory: directory, loadKey: { key })
        let offline = DiagnosticTestTransport(failures: [.networkFailure("offline")])
        let first = CompanionDiagnostics(spool: spool, send: offline.post)
        defer { first.stop() }
        first.start(configuration: config)
        first.record(.warning, .capture, "Capture interrupted")
        try await Self.until { await offline.attempts.count == 1 }
        first.stop()

        let restored = CompanionDiagnosticSpool(directory: directory, loadKey: { key })
        let pending = await restored.batch(for: config)
        XCTAssertEqual(pending.map(\.event.message), ["Capture interrupted"])

        let online = DiagnosticTestTransport()
        let newApp = CompanionDiagnostics(spool: restored, send: online.post)
        defer { newApp.stop() }
        newApp.start(configuration: config)
        try await Self.until { await online.attempts.count == 1 }
        try await Self.until { await restored.batch(for: config).isEmpty }
        let attempts = await online.attempts
        XCTAssertEqual(attempts.map(\.messages), [["Capture interrupted"]])
    }

    @MainActor
    func testRepairWaitsForPreviousRequestAndAcknowledgesOnlyItsOwnEvents() async throws {
        let directory = try makeDirectory()
        let key = SymmetricKey(size: .bits256)
        let oldHub = try configuration()
        let newHub = try configuration(port: 8444)
        let spool = CompanionDiagnosticSpool(directory: directory, loadKey: { key })
        let transport = DiagnosticTestTransport(holdFirst: true)
        let diagnostics = CompanionDiagnostics(spool: spool, send: transport.post)
        defer { diagnostics.stop() }
        await spool.append(.init(level: .info, component: .scanner, message: "Previous"), for: oldHub)
        await spool.append(.init(level: .info, component: .scanner, message: "Next"), for: newHub)

        diagnostics.start(configuration: oldHub)
        try await Self.until { await transport.firstRequestIsHeld }
        diagnostics.stop()
        diagnostics.start(configuration: newHub)
        await transport.releaseFirst()

        try await Self.until { await transport.attempts.count == 2 }
        try await Self.until { await spool.batch(for: newHub).isEmpty }
        let oldEvents = await spool.batch(for: oldHub)
        XCTAssertTrue(oldEvents.isEmpty)
        let attempts = await transport.attempts
        XCTAssertEqual(attempts.map(\.port), [8443, 8444])
        XCTAssertEqual(attempts.map(\.messages), [["Previous"], ["Next"]])
        XCTAssertGreaterThanOrEqual(attempts[0].at.duration(to: attempts[1].at), .milliseconds(150))
    }

    private func makeDirectory() throws -> URL {
        let directory = FileManager.default.temporaryDirectory.appending(path: UUID().uuidString, directoryHint: .isDirectory)
        try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
        addTeardownBlock { try FileManager.default.removeItem(at: directory) }
        return directory
    }

    private func configuration(port: Int = 8443, token: String = "test-token-1", fingerprint: String = "a") throws -> CompanionConfiguration {
        try CompanionConfiguration(
            rawBaseURL: "https://192.168.1.64:\(port)", rawToken: token,
            rawFingerprint: String(repeating: fingerprint, count: 64)
        )
    }

    private static func until(_ predicate: @Sendable () async -> Bool) async throws {
        let deadline = ContinuousClock.now + .seconds(3)
        while await !predicate() {
            guard ContinuousClock.now < deadline else { throw DiagnosticTestError.timeout }
            try await Task.sleep(for: .milliseconds(5))
        }
    }

    private enum DiagnosticTestError: Error { case timeout }
}

private actor DiagnosticTestTransport {
    struct Attempt: Sendable {
        let port: Int
        let messages: [String]
        let at: ContinuousClock.Instant
    }

    private(set) var attempts: [Attempt] = []
    private var failures: [CompanionError]
    private let holdFirst: Bool
    private var firstRelease: CheckedContinuation<Void, Never>?

    init(failures: [CompanionError] = [], holdFirst: Bool = false) {
        self.failures = failures
        self.holdFirst = holdFirst
    }

    var firstRequestIsHeld: Bool { firstRelease != nil }

    func post(configuration: CompanionConfiguration, _: String, events: [CameraDiagnosticEvent]) async throws {
        attempts.append(Attempt(port: configuration.baseURL.port ?? 0, messages: events.map(\.message), at: .now))
        if attempts.count == 1, holdFirst {
            await withCheckedContinuation { firstRelease = $0 }
        }
        if !failures.isEmpty { throw failures.removeFirst() }
    }

    func releaseFirst() {
        firstRelease?.resume()
        firstRelease = nil
    }
}
