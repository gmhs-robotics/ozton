import Foundation
import XCTest
@testable import OztonFieldCompanion

@MainActor
final class CompanionStoreTests: XCTestCase {
    func testSetupRequiresBothFieldsAndRemembersTheLastSuccessfulHubURL() async throws {
        let suite = "CompanionStoreTests.\(UUID().uuidString)"
        let defaults = try XCTUnwrap(UserDefaults(suiteName: suite))
        defer { defaults.removePersistentDomain(forName: suite) }

        let client = CompanionClient(session: MockURLProtocol.makeSession())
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

        store.hubURLInput = "http://\(rejectedHost):8710"
        await store.connect()
        XCTAssertFalse(store.isConnected)
        let reopened = CompanionStore(defaults: defaults)
        XCTAssertEqual(reopened.hubURLInput, firstURL)
        XCTAssertEqual(reopened.pairingTokenInput, "")
        XCTAssertFalse(reopened.canConnect)
    }
}
