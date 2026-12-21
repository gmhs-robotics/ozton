import Foundation

/// Transport abstraction used by status polling and camera publishing.
protocol CompanionTransport: Sendable {
    func fetchStatus(configuration: CompanionConfiguration) async throws -> HubStatus
    func uploadFrame(
        configuration: CompanionConfiguration,
        cameraID: String,
        sequence: UInt64,
        jpegData: Data
    ) async throws
    func uploadPose(
        configuration: CompanionConfiguration,
        cameraID: String,
        pose: PoseObservation
    ) async throws
}

/// Rejects all HTTP redirects so bearer tokens and frame payloads are never forwarded.
final class RedirectBlockingDelegate: NSObject, URLSessionTaskDelegate, Sendable {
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

/// Ephemeral HTTP client implementing Ozton Field Companion protocol v1.
///
/// Uses `URLSessionConfiguration.ephemeral` with caching disabled and HTTP redirects
/// blocked so bearer tokens and frames are never persisted or forwarded. Errors never
/// include the pairing token.
actor CompanionClient: CompanionTransport {
    private let session: URLSession
    private let redirectDelegate: RedirectBlockingDelegate
    private let now: @Sendable () -> Date
    private var lastStatusRequestDate: Date?

    init(
        session: URLSession? = nil,
        now: @escaping @Sendable () -> Date = Date.init
    ) {
        let delegate = RedirectBlockingDelegate()
        self.redirectDelegate = delegate
        if let session {
            self.session = session
        } else {
            let configuration = URLSessionConfiguration.ephemeral
            configuration.requestCachePolicy = .reloadIgnoringLocalCacheData
            configuration.urlCache = nil
            configuration.httpCookieAcceptPolicy = .never
            configuration.httpShouldSetCookies = false
            configuration.waitsForConnectivity = false
            configuration.timeoutIntervalForRequest = CompanionProtocol.statusRequestTimeout
            configuration.timeoutIntervalForResource = CompanionProtocol.statusRequestTimeout
            self.session = URLSession(configuration: configuration, delegate: delegate, delegateQueue: nil)
        }
        self.now = now
    }

    func fetchStatus(configuration: CompanionConfiguration) async throws -> HubStatus {
        let currentDate = now()
        if let lastStatusRequestDate,
           currentDate.timeIntervalSince(lastStatusRequestDate) < CompanionProtocol.minimumStatusPollInterval
        {
            throw CompanionError.rateLimitedLocally
        }
        self.lastStatusRequestDate = currentDate

        var request = makeAuthorizedRequest(
            url: CompanionProtocol.statusURL(baseURL: configuration.baseURL),
            method: "GET",
            token: configuration.token,
            timeout: CompanionProtocol.statusRequestTimeout
        )
        request.setValue(CompanionProtocol.jsonContentType, forHTTPHeaderField: "Accept")

        let (data, response) = try await perform(request: request)
        try validateHTTPStatus(response: response, expected: 200)

        do {
            return try JSONDecoder().decode(HubStatus.self, from: data)
        } catch {
            throw CompanionError.decodingFailure(sanitizedMessage(from: error))
        }
    }

    func uploadFrame(
        configuration: CompanionConfiguration,
        cameraID: String,
        sequence: UInt64,
        jpegData: Data
    ) async throws {
        guard sequence >= 1 else {
            throw CompanionError.invalidSequence
        }
        guard !jpegData.isEmpty, jpegData.count <= CompanionProtocol.maxFrameBytes else {
            throw CompanionError.invalidFrameSize(jpegData.count)
        }

        let url = try CompanionProtocol.frameURL(baseURL: configuration.baseURL, cameraID: cameraID)
        var request = makeAuthorizedRequest(
            url: url,
            method: "POST",
            token: configuration.token,
            timeout: CompanionProtocol.frameRequestTimeout
        )
        request.setValue(CompanionProtocol.jpegContentType, forHTTPHeaderField: CompanionProtocol.contentTypeHeader)
        request.setValue(String(sequence), forHTTPHeaderField: CompanionProtocol.sequenceHeader)
        request.httpBody = jpegData

        let (_, response) = try await perform(request: request)
        try validateHTTPStatus(response: response, expected: 204)
    }

    func uploadPose(
        configuration: CompanionConfiguration,
        cameraID: String,
        pose: PoseObservation
    ) async throws {
        guard pose.sequence >= 1 else {
            throw CompanionError.invalidSequence
        }

        let url = try CompanionProtocol.poseURL(baseURL: configuration.baseURL, cameraID: cameraID)
        var request = makeAuthorizedRequest(
            url: url,
            method: "POST",
            token: configuration.token,
            timeout: CompanionProtocol.poseRequestTimeout
        )
        request.setValue(CompanionProtocol.jsonContentType, forHTTPHeaderField: CompanionProtocol.contentTypeHeader)
        request.httpBody = try JSONEncoder().encode(pose)

        let (_, response) = try await perform(request: request)
        try validateHTTPStatus(response: response, expected: 204)
    }

    private func makeAuthorizedRequest(
        url: URL,
        method: String,
        token: String,
        timeout: TimeInterval
    ) -> URLRequest {
        var request = URLRequest(url: url, cachePolicy: .reloadIgnoringLocalCacheData, timeoutInterval: timeout)
        request.httpMethod = method
        request.setValue("Bearer \(token)", forHTTPHeaderField: CompanionProtocol.authorizationHeader)
        return request
    }

    private func perform(request: URLRequest) async throws -> (Data, HTTPURLResponse) {
        let data: Data
        let response: URLResponse
        do {
            (data, response) = try await session.data(for: request, delegate: redirectDelegate)
        } catch let error as URLError {
            if error.code == .cancelled {
                throw CancellationError()
            }
            throw CompanionError.networkFailure(sanitizedURLErrorMessage(error))
        } catch is CancellationError {
            throw CancellationError()
        } catch {
            throw CompanionError.networkFailure(sanitizedMessage(from: error))
        }

        guard let httpResponse = response as? HTTPURLResponse else {
            throw CompanionError.invalidResponse
        }
        return (data, httpResponse)
    }

    private func validateHTTPStatus(response: HTTPURLResponse, expected: Int) throws {
        if response.statusCode == expected {
            return
        }
        switch response.statusCode {
        case 300...399:
            throw CompanionError.redirectBlocked(statusCode: response.statusCode)
        case 401, 403:
            throw CompanionError.unauthorized(statusCode: response.statusCode)
        case 409:
            throw CompanionError.staleSequence
        case 429:
            throw CompanionError.capacityExceeded
        default:
            throw CompanionError.serverError(statusCode: response.statusCode)
        }
    }

    private func sanitizedURLErrorMessage(_ error: URLError) -> String {
        switch error.code {
        case .timedOut:
            "Request timed out."
        case .cannotConnectToHost:
            "Could not connect to Hub host."
        case .cannotFindHost:
            "Could not resolve Hub hostname."
        case .networkConnectionLost:
            "Connection lost."
        case .notConnectedToInternet:
            "No active network connection."
        case .secureConnectionFailed:
            "TLS connection failed."
        case .appTransportSecurityRequiresSecureConnection:
            "HTTP blocked by App Transport Security."
        default:
            "Connection failed (URLError \(error.errorCode))."
        }
    }

    private func sanitizedMessage(from error: Error) -> String {
        if let decodingError = error as? DecodingError {
            switch decodingError {
            case .keyNotFound(let key, _):
                return "Missing field '\(key.stringValue)'."
            case .typeMismatch(_, let context):
                return "Unexpected type at '\(context.codingPath.map(\.stringValue).joined(separator: "."))'."
            case .valueNotFound(_, let context):
                return "Missing value at '\(context.codingPath.map(\.stringValue).joined(separator: "."))'."
            case .dataCorrupted:
                return "Malformed JSON payload."
            @unknown default:
                return "Unable to decode JSON payload."
            }
        }
        return "Unexpected client error."
    }
}
