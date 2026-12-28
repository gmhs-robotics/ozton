import CryptoKit
import Foundation
import os
import Security

/// The fingerprint and origin come from the same per-listener Hub pairing details.
struct CompanionTLSPin: Equatable, Sendable {
    let host: String
    let port: Int
    private let digest: Data

    init?(url: URL, fingerprint: String) {
        guard url.scheme == "https", let host = url.host,
              CompanionProtocol.isPrivateIPv4Host(host) || CompanionProtocol.isNumericTailscaleHost(host),
              fingerprint.utf8.count == 64 else { return nil }
        var digest = Data()
        for i in stride(from: 0, to: fingerprint.utf8.count, by: 2) {
            let start = fingerprint.utf8.index(fingerprint.utf8.startIndex, offsetBy: i)
            let end = fingerprint.utf8.index(start, offsetBy: 2)
            let hex = fingerprint.utf8[start..<end]
            guard hex.allSatisfy({ (48...57).contains($0) || (97...102).contains($0) }),
                  let byte = UInt8(String(decoding: hex, as: UTF8.self), radix: 16) else { return nil }
            digest.append(byte)
        }
        self.host = host
        self.port = url.port ?? 443
        self.digest = digest
    }

    var fingerprintDigest: Data { digest }

    func matchesOrigin(_ space: URLProtectionSpace) -> Bool {
        !space.isProxy() && space.protocol == "https" && space.host == host && space.port == port
    }

    func evaluates(_ trust: SecTrust) -> Bool {
        guard SecTrustSetNetworkFetchAllowed(trust, false) == errSecSuccess,
              let leaf = (SecTrustCopyCertificateChain(trust) as? [SecCertificate])?.first,
              Data(SHA256.hash(data: SecCertificateCopyData(leaf) as Data)) == digest,
              SecTrustSetPolicies(trust, SecPolicyCreateSSL(true, host as CFString)) == errSecSuccess,
              SecTrustSetAnchorCertificates(trust, [leaf] as CFArray) == errSecSuccess,
              SecTrustSetAnchorCertificatesOnly(trust, true) == errSecSuccess else { return false }
        return SecTrustEvaluateWithError(trust, nil)
    }
}

/// A dedicated ephemeral session owns one pin, so pooled connections cannot carry
/// over between pinned origins or from a system-trusted session.
final class CompanionSessionDelegate: NSObject, URLSessionTaskDelegate, Sendable {
    let pin: CompanionTLSPin?
    private let rejectedTrust = OSAllocatedUnfairLock(initialState: false)

    init(pin: CompanionTLSPin? = nil) {
        self.pin = pin
    }

    var didRejectTrust: Bool { rejectedTrust.withLock { $0 } }

    func urlSession(
        _ session: URLSession,
        didReceive challenge: URLAuthenticationChallenge,
        completionHandler: @escaping @Sendable (URLSession.AuthChallengeDisposition, URLCredential?) -> Void
    ) {
        guard let pin, challenge.protectionSpace.authenticationMethod == NSURLAuthenticationMethodServerTrust else {
            completionHandler(.performDefaultHandling, nil)
            return
        }
        guard pin.matchesOrigin(challenge.protectionSpace), let trust = challenge.protectionSpace.serverTrust,
              pin.evaluates(trust) else {
            rejectedTrust.withLock { $0 = true }
            completionHandler(.cancelAuthenticationChallenge, nil)
            return
        }
        completionHandler(.useCredential, URLCredential(trust: trust))
    }

    func urlSession(
        _ session: URLSession,
        task: URLSessionTask,
        willPerformHTTPRedirection response: HTTPURLResponse,
        newRequest request: URLRequest,
        completionHandler: @escaping @Sendable (URLRequest?) -> Void
    ) {
        completionHandler(nil)
    }
}
