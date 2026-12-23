import Foundation
import XCTest
@testable import OztonHub

@MainActor
final class CompanionStoreTests: XCTestCase {
    func testReferenceGateConsumesOnlyFreshMatchingExposures() {
        let session = UUID()
        let timestamp: Int64 = 1_700_000_000_000_000
        let now = Date(timeIntervalSince1970: Double(timestamp) / 1_000_000)
        let reference = RobotReference(
            lockID: session.uuidString.lowercased(), tagID: 205, captureUnixUs: timestamp,
            xM: 0, yM: 0, headingRad: 0, confidence: 1, reprojectionRMSEPx: 0
        )
        var gate = RobotReferenceGate()
        XCTAssertNil(gate.take(reference, exposure: timestamp, sessionID: nil, now: now))
        XCTAssertNil(gate.take(reference, exposure: timestamp, sessionID: UUID(), now: now))
        XCTAssertNil(gate.take(reference, exposure: timestamp + 1, sessionID: session, now: now))
        XCTAssertNil(gate.take(reference, exposure: timestamp, sessionID: session, now: now.addingTimeInterval(1)))
        XCTAssertEqual(gate.take(reference, exposure: timestamp, sessionID: session, now: now), reference)
        XCTAssertNil(gate.take(reference, exposure: timestamp, sessionID: session, now: now))
        gate.reset()
        XCTAssertEqual(gate.take(reference, exposure: timestamp, sessionID: session, now: now), reference)
    }

    func testScanConnectsWithoutEnteringCredentials() async throws {
        let suite = "CompanionStoreTests.qr.\(UUID().uuidString)"
        let defaults = try XCTUnwrap(UserDefaults(suiteName: suite))
        defer { defaults.removePersistentDomain(forName: suite) }
        let host = "100.64.98.23"
        let token = String(repeating: "a", count: 48)
        let code = try XCTUnwrap(CompanionPairingCode(scanned: """
            {"kind":"ozton-hub-pairing","version":1,"url":"http://\(host):8710","token":"\(token)"}
            """))
        let status = try FixtureLoader.loadData(named: "status.json")
        MockURLProtocol.register(host: host) { request in
            let authenticated = request.value(forHTTPHeaderField: "Authorization") == "Bearer \(token)"
                && request.url?.path == "/v1/status"
            let response = HTTPURLResponse(
                url: request.url!, statusCode: authenticated ? 200 : 401, httpVersion: nil, headerFields: nil
            )!
            return (response, status)
        }
        defer { MockURLProtocol.unregister(host: host) }
        let client = CompanionClient(session: MockURLProtocol.makeSession())
        let store = CompanionStore(client: client, defaults: defaults)
        defer { store.disconnect() }

        await store.connect(scanned: code)
        XCTAssertTrue(store.isConnected)
        XCTAssertNil(code.configuration.tlsPin)
        XCTAssertTrue(store.certificateFingerprintInput.isEmpty)
        XCTAssertEqual(CompanionStore(defaults: defaults).pairingTokenInput, "")
    }

    func testFieldScanLaunchWaitsForActiveToolsAndOpensOnlyOnce() {
        let store = CompanionStore(launchArguments: ["--open-field-scan"])
        XCTAssertFalse(store.isFieldScanPresented)
        store.presentPendingFieldScan(isSceneActive: false)
        XCTAssertFalse(store.isFieldScanPresented)
        store.presentPendingFieldScan(isSceneActive: true)
        XCTAssertTrue(store.isFieldScanPresented)
        store.isFieldScanPresented = false
        store.presentPendingFieldScan(isSceneActive: true)
        XCTAssertFalse(store.isFieldScanPresented)

        let normalLaunch = CompanionStore(launchArguments: [])
        normalLaunch.presentPendingFieldScan(isSceneActive: true)
        XCTAssertFalse(normalLaunch.isFieldScanPresented)
    }

    func testHubRobotTagsSyncWhileConnectedAndFallBackToLocalMountOffline() async throws {
        let suite = "CompanionStoreTests.hubTags.\(UUID().uuidString)"
        let defaults = try XCTUnwrap(UserDefaults(suiteName: suite))
        defer { defaults.removePersistentDomain(forName: suite) }
        let host = "100.64.98.24"
        let status = Data("""
            {"schema_version":1,"field_map":{"id":"ozton-vex-gps","revision":1},"sessions":[],
             "robot_tag":{"id":203,"size_m":0.12,"height_m":0.25,"right_m":0,"forward_m":0,"top_yaw_rad":0},
             "robot_tags":[
               {"id":203,"size_m":0.12,"height_m":0.25,"right_m":0,"forward_m":0,"top_yaw_rad":0},
               {"id":204,"size_m":0.10,"height_m":0.20,"right_m":0.05,"forward_m":-0.04,"top_yaw_rad":1.57}
             ]}
            """.utf8)
        MockURLProtocol.register(host: host) { request in
            (HTTPURLResponse(url: request.url!, statusCode: 200, httpVersion: nil, headerFields: nil)!, status)
        }
        defer { MockURLProtocol.unregister(host: host) }
        let store = CompanionStore(client: CompanionClient(session: MockURLProtocol.makeSession()), defaults: defaults)
        defer { store.disconnect() }

        let localMount = ChassisTagMount(id: 205, sizeM: 0.11, heightM: 0.25, rightM: 0, forwardM: 0, topYawRad: 0)
        store.setRobotTagMount(localMount)
        XCTAssertEqual(store.activeRobotTagMounts, [localMount])
        XCTAssertFalse(store.isUsingHubSyncedRobotTags)

        store.hubURLInput = "http://\(host):8710"
        store.pairingTokenInput = "fixture-token"
        await store.connect()

        // Hub-supplied robot tags sync automatically while connected and keep scanning opt-in.
        XCTAssertTrue(store.isUsingHubSyncedRobotTags)
        XCTAssertEqual(store.activeRobotTagMounts.map(\.id), [203, 204])
        XCTAssertNotNil(store.robotTagSessionID)
        XCTAssertFalse(store.detectRobotTags)

        // Disconnecting from Hub clears synced tags and preserves the phone-local fallback mount.
        store.disconnect()
        XCTAssertFalse(store.isUsingHubSyncedRobotTags)
        XCTAssertEqual(store.activeRobotTagMounts, [localMount])
        XCTAssertEqual(CompanionStore(defaults: defaults).robotTagMount, localMount)

        store.clearRobotTagMount()
        XCTAssertNil(store.robotTagMount)
        XCTAssertTrue(store.activeRobotTagMounts.isEmpty)
        XCTAssertNil(CompanionStore(defaults: defaults).robotTagMount)
    }

    func testSetupRequiresBothFieldsAndRemembersTheLastSuccessfulHubURL() async throws {
        let suite = "CompanionStoreTests.\(UUID().uuidString)"
        let defaults = try XCTUnwrap(UserDefaults(suiteName: suite))
        defer { defaults.removePersistentDomain(forName: suite) }

        let clock = LockedClock(initial: Date(timeIntervalSince1970: 1_000))
        let client = CompanionClient(session: MockURLProtocol.makeSession(), now: { clock.now() })
        let store = CompanionStore(client: client, defaults: defaults)
        defer { store.disconnect() }
        let firstHost = "100.64.98.21"
        let rejectedHost = "100.64.98.22"
        let firstURL = "http://\(firstHost):8710"
        let status = try FixtureLoader.loadData(named: "status.json")
        MockURLProtocol.register(host: firstHost) { request in
            (HTTPURLResponse(url: request.url!, statusCode: 200, httpVersion: nil, headerFields: nil)!, status)
        }
        MockURLProtocol.register(host: rejectedHost) { request in
            (HTTPURLResponse(url: request.url!, statusCode: 401, httpVersion: nil, headerFields: nil)!, Data())
        }
        defer {
            MockURLProtocol.unregister(host: firstHost)
            MockURLProtocol.unregister(host: rejectedHost)
        }

        XCTAssertEqual(store.hubURLInput, "")
        XCTAssertFalse(store.canConnect)
        store.pairingTokenInput = "fixture-token"
        XCTAssertFalse(store.canConnect)
        store.hubURLInput = firstURL
        store.pairingTokenInput = "  "
        XCTAssertFalse(store.canConnect)
        XCTAssertEqual(CompanionStore(defaults: defaults).hubURLInput, "")

        store.pairingTokenInput = "fixture-token"
        XCTAssertTrue(store.canConnect)
        await store.connect()
        XCTAssertTrue(store.isConnected)

        let sessions = store.sessions
        await store.manualRefresh()
        XCTAssertEqual(store.connectionState, .connected)
        XCTAssertEqual(store.sessions, sessions)
        XCTAssertNil(store.statusErrorMessage)

        store.hubURLInput = "http://\(rejectedHost):8710"
        await store.connect()
        let rejectionMessage = try XCTUnwrap(CompanionError.unauthorized(statusCode: 401).errorDescription)
        XCTAssertEqual(store.connectionState, .authorizationFailed(rejectionMessage))
        let reopened = CompanionStore(defaults: defaults)
        XCTAssertEqual(reopened.hubURLInput, firstURL)
        XCTAssertEqual(reopened.pairingTokenInput, "")
        XCTAssertFalse(reopened.canConnect)
    }

    func testOfflineScannerAndStreamingSeparation() async throws {
        let suite = "CompanionStoreTests.offline.\(UUID().uuidString)"
        let defaults = try XCTUnwrap(UserDefaults(suiteName: suite))
        defer { defaults.removePersistentDomain(forName: suite) }

        let store = CompanionStore(defaults: defaults)
        defer { store.disconnect() }

        XCTAssertFalse(store.isConnected)
        XCTAssertFalse(store.canStreamToHub)
        XCTAssertFalse(store.canSendPose())
        XCTAssertEqual(store.sendPoseState, .idle)
        XCTAssertFalse(store.publisher.isPublishing)
        XCTAssertFalse(store.detectRobotTags)
        XCTAssertEqual(store.selectedAccent, .gold)
        XCTAssertEqual(store.selectedUnits, .inches)
        XCTAssertEqual(store.selectedAppearance, .dark)
        XCTAssertEqual(OztonUnits.inches.formatLength(meters: 0.97028), "38.2 in")
        XCTAssertEqual(OztonUnits.meters.formatLength(meters: 0.97028), "0.97 m")
        XCTAssertEqual(store.fieldGeometry.id, "ozton-vex-gps")
        XCTAssertEqual(store.fieldGeometry.revision, 1)

        // Calling startCameraPublishing or sendCurrentPose while offline must never transmit.
        await store.startCameraPublishing()
        XCTAssertFalse(store.publisher.isPublishing)
        await store.sendCurrentPose()
        XCTAssertEqual(store.sendPoseState, .idle)
    }

    func testCaptureModePreferencePersistsAndProbesSupportTruthfully() throws {
        let suite = "CompanionStoreTests.captureMode.\(UUID().uuidString)"
        let defaults = try XCTUnwrap(UserDefaults(suiteName: suite))
        defer { defaults.removePersistentDomain(forName: suite) }

        let supported = CameraCaptureSupport(
            isProbed: true,
            hasRearWideCamera: true,
            availableModes: [.uhd4K120, .uhd4K60, .fhd1080p60],
            unavailableReason: nil
        )
        let store = CompanionStore(
            captureSupportProvider: { supported },
            defaults: defaults
        )
        XCTAssertEqual(store.capturePreference, .highestSupported)
        XCTAssertEqual(store.captureSupport, .unprobed)

        store.refreshCameraSupport()
        XCTAssertEqual(store.captureSupport, supported)
        XCTAssertEqual(store.captureSupport.highestSupported, .uhd4K120)
        XCTAssertTrue(store.captureSupport.isSupported(.uhd4K120))
        XCTAssertFalse(store.captureSupport.isSupported(.vga480p30))

        store.capturePreference = .explicit(.uhd4K120)
        XCTAssertEqual(
            defaults.string(forKey: CompanionStore.savedCaptureModeKey),
            "3840x2160@120"
        )
        XCTAssertEqual(
            CompanionStore(defaults: defaults).capturePreference,
            .explicit(.uhd4K120)
        )

        store.capturePreference = .highestSupported
        XCTAssertEqual(
            defaults.string(forKey: CompanionStore.savedCaptureModeKey),
            "auto"
        )

        defaults.set("corrupt-mode", forKey: CompanionStore.savedCaptureModeKey)
        XCTAssertEqual(
            CompanionStore(defaults: defaults).capturePreference,
            .highestSupported
        )
    }
}
