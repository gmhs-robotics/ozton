import Foundation

struct CompanionPairingCode: Sendable, CustomDebugStringConvertible {
    let configuration: CompanionConfiguration
    let fingerprint: String?

    private struct Payload: Decodable {
        let kind: String
        let version: Int
        let url: String
        let token: String
        let fingerprint: String?
    }

    init?(scanned text: String) {
        guard text.utf8.count <= 512,
              let payload = try? JSONDecoder().decode(Payload.self, from: Data(text.utf8)),
              payload.kind == "ozton-hub-pairing",
              payload.version == 1,
              payload.token.utf8.count == 48,
              payload.token.utf8.allSatisfy({ (48...57).contains($0) || (97...102).contains($0) }),
              let config = try? CompanionConfiguration(
                  rawBaseURL: payload.url, rawToken: payload.token, rawFingerprint: payload.fingerprint ?? ""
              ),
              let port = config.baseURL.port, (1...65535).contains(port),
              config.baseURL.path.isEmpty,
              !CompanionProtocol.isLoopback(config.baseURL) else { return nil }

        switch config.baseURL.scheme {
        case "https" where config.tlsPin != nil:
            break
        case "http" where payload.fingerprint == nil:
            // URL normalization and the loopback check restrict this to numeric Tailscale hosts.
            break
        default:
            return nil
        }
        self.configuration = config
        self.fingerprint = payload.fingerprint
    }

    var debugDescription: String { "CompanionPairingCode(<redacted>)" }
}
