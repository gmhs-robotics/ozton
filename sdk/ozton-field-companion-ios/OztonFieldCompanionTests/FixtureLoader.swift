import Foundation
import XCTest

/// Resolves shared protocol v1 fixtures without duplicating them into the iOS project.
///
/// Resolution order:
/// 1. Repository-relative path: `sdk/ozton-hub/companion/v1/` (used once integrated).
/// 2. `OZTON_COMPANION_FIXTURES_DIR` environment variable (pass via
///    `TEST_RUNNER_OZTON_COMPANION_FIXTURES_DIR` in detached worktree verification).
enum FixtureLoader {
    static func directoryURL(sourceFile: StaticString = #filePath) throws -> URL {
        let fileManager = FileManager.default
        let sourceURL = URL(fileURLWithPath: String(describing: sourceFile))
        let repoRelative = sourceURL
            .deletingLastPathComponent() // OztonFieldCompanionTests
            .deletingLastPathComponent() // ozton-field-companion-ios
            .deletingLastPathComponent() // sdk
            .appending(path: "ozton-hub/companion/v1")

        if fileManager.fileExists(atPath: repoRelative.appending(path: "status.json").path()) {
            return repoRelative
        }

        if let envPath = ProcessInfo.processInfo.environment["OZTON_COMPANION_FIXTURES_DIR"],
           !envPath.isEmpty
        {
            let expanded = (envPath as NSString).expandingTildeInPath
            let envURL = URL(fileURLWithPath: expanded, isDirectory: true)
            if fileManager.fileExists(atPath: envURL.appending(path: "status.json").path()) {
                return envURL
            }
            throw XCTSkip("OZTON_COMPANION_FIXTURES_DIR does not contain status.json: \(expanded)")
        }

        throw FixtureError.missingFixtures(searchedPath: repoRelative.path())
    }

    static func loadData(named filename: String, sourceFile: StaticString = #filePath) throws -> Data {
        let url = try directoryURL(sourceFile: sourceFile).appending(path: filename)
        return try Data(contentsOf: url)
    }

    enum FixtureError: LocalizedError {
        case missingFixtures(searchedPath: String)

        var errorDescription: String? {
            switch self {
            case .missingFixtures(let path):
                "Shared protocol v1 fixtures not found at \(path). Integrate sdk/ozton-hub/companion/v1/ or pass TEST_RUNNER_OZTON_COMPANION_FIXTURES_DIR."
            }
        }
    }
}
