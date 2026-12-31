import Foundation

/// Pose transport shared by manual sends and the camera publisher.
protocol CompanionTransport: Sendable {
    func uploadPoses(
        configuration: CompanionConfiguration,
        cameraID: String,
        poses: [PoseObservation]
    ) async throws
}

/// Ephemeral HTTP client implementing Ozton Field Companion protocol v1.
///
/// Uses `URLSessionConfiguration.ephemeral` with caching disabled and HTTP redirects
/// blocked so bearer tokens and frames are never persisted or forwarded. Errors never
/// include the pairing token.
actor CompanionClient: CompanionTransport {
    private let session: URLSession
    private let sessionDelegate: CompanionSessionDelegate
    private let now: @Sendable () -> Date
    private var lastStatusRequest: (configuration: CompanionConfiguration, date: Date)?
    private var pinnedSessions: [URL: (session: URLSession, delegate: CompanionSessionDelegate)] = [:]

    init(
        session: URLSession? = nil,
        now: @escaping @Sendable () -> Date = Date.init
    ) {
        let delegate = CompanionSessionDelegate()
        self.sessionDelegate = delegate
        self.session = session ?? Self.makeSession(delegate: delegate)
        self.now = now
    }

    private static func makeSession(delegate: CompanionSessionDelegate) -> URLSession {
        let configuration = URLSessionConfiguration.ephemeral
        configuration.requestCachePolicy = .reloadIgnoringLocalCacheData
        configuration.urlCache = nil
        configuration.urlCredentialStorage = nil
        configuration.httpCookieAcceptPolicy = .never
        configuration.httpShouldSetCookies = false
        configuration.waitsForConnectivity = false
        configuration.timeoutIntervalForRequest = CompanionProtocol.statusRequestTimeout
        // Continuous feeds use the inactivity timeout instead of a total download deadline.
        return URLSession(configuration: configuration, delegate: delegate, delegateQueue: nil)
    }

    func session(for configuration: CompanionConfiguration) -> (URLSession, CompanionSessionDelegate) {
        guard let pin = configuration.tlsPin else { return (session, sessionDelegate) }
        if let pinnedSession = pinnedSessions[configuration.baseURL], pinnedSession.delegate.pin == pin {
            return (pinnedSession.session, pinnedSession.delegate)
        }
        let delegate = CompanionSessionDelegate(pin: pin)
        let newSession = Self.makeSession(delegate: delegate)
        pinnedSessions[configuration.baseURL]?.session.invalidateAndCancel()
        pinnedSessions[configuration.baseURL] = (newSession, delegate)
        return (newSession, delegate)
    }

    func release(_ url: URL) {
        if lastStatusRequest?.configuration.baseURL == url { lastStatusRequest = nil }
        pinnedSessions.removeValue(forKey: url)?.session.invalidateAndCancel()
    }

    func fetchStatus(configuration: CompanionConfiguration, cameraID: String) async throws -> HubStatus {
        let currentDate = now()
        if let lastStatusRequest, lastStatusRequest.configuration.baseURL == configuration.baseURL,
           lastStatusRequest.configuration.tlsPin == configuration.tlsPin,
           lastStatusRequest.configuration.token == configuration.token,
           currentDate.timeIntervalSince(lastStatusRequest.date) < CompanionProtocol.minimumStatusPollInterval
        {
            throw CompanionError.rateLimitedLocally
        }
        lastStatusRequest = (configuration, currentDate)

        return try await monitor(configuration, path: "status", cameraID: cameraID)
    }

    func decide(_ configuration: CompanionConfiguration, id: String, allow: Bool) async throws {
        guard configuration.tlsPin != nil else { throw CompanionError.invalidFingerprint }
        struct Decision: Encodable {
            let id: String
            let allow: Bool
        }
        try await send(configuration, path: "mcp/decision", body: Decision(id: id, allow: allow))
    }

    func send<T: Encodable & Sendable>(_ configuration: CompanionConfiguration, path: String, body: T) async throws {
        guard configuration.tlsPin != nil || path == "feedback" else { throw CompanionError.invalidFingerprint }
        var request = makeAuthorizedRequest(
            url: configuration.baseURL.appending(path: "v1/\(path)"),
            method: "POST", token: configuration.token, timeout: CompanionProtocol.statusRequestTimeout
        )
        request.setValue(CompanionProtocol.jsonContentType, forHTTPHeaderField: CompanionProtocol.contentTypeHeader)
        request.httpBody = try JSONEncoder().encode(body)
        let (_, response) = try await perform(request: request, configuration: configuration)
        try validateHTTPStatus(response: response, expected: 204)
    }

    func robot(_ configuration: CompanionConfiguration, view: RobotViewRequest) async throws -> RobotReply {
        var request = makeAuthorizedRequest(
            url: configuration.baseURL.appending(path: "v1/robot/\(view.revision)"),
            method: "POST", token: configuration.token, timeout: CompanionProtocol.statusRequestTimeout
        )
        request.setValue(CompanionProtocol.jsonContentType, forHTTPHeaderField: CompanionProtocol.contentTypeHeader)
        request.httpBody = try JSONEncoder().encode(view)
        let (data, response) = try await perform(request: request, configuration: configuration)
        try validateHTTPStatus(response: response, expected: 200)
        if view.pick != nil {
            let hit = try JSONDecoder().decode([Float]?.self, from: data)
            guard let hit else { return .point(nil) }
            guard hit.count == 3, hit.allSatisfy(\.isFinite) else { throw CompanionError.invalidResponse }
            return .point(SIMD3(hit[0], hit[2], -hit[1]))
        }
        guard response.mimeType == "image/jpeg", data.count <= CompanionProtocol.maxFrameBytes,
              let projection = response.value(forHTTPHeaderField: "X-Ozton-Projection") else {
            throw CompanionError.invalidResponse
        }
        let values = try JSONDecoder().decode([Float].self, from: Data(projection.utf8))
        guard values.count == 16, values.allSatisfy(\.isFinite) else { throw CompanionError.invalidResponse }
        return .frame(RobotFrame(view: view, jpeg: data, projection: values))
    }

    func monitor<T: Decodable & Sendable>(_ configuration: CompanionConfiguration, path: String, cameraID: String? = nil) async throws -> T {
        var request = makeAuthorizedRequest(
            url: configuration.baseURL.appending(path: "v1/\(path)"),
            method: "GET", token: configuration.token, timeout: CompanionProtocol.statusRequestTimeout
        )
        if configuration.tlsPin != nil, let cameraID {
            request.setValue(cameraID, forHTTPHeaderField: "X-Ozton-Phone")
        }
        request.setValue("application/json", forHTTPHeaderField: "Accept")

        let (data, response) = try await perform(request: request, configuration: configuration)
        try validateHTTPStatus(response: response, expected: 200)

        do {
            return try JSONDecoder().decode(T.self, from: data)
        } catch {
            throw CompanionError.decodingFailure(sanitizedMessage(from: error))
        }
    }

    func uploadPoses(
        configuration: CompanionConfiguration,
        cameraID: String,
        poses: [PoseObservation]
    ) async throws {
        try Task.checkCancellation()
        let batch = PoseBatch(poses: poses)
        guard batch.isValid else { throw CompanionError.invalidPoseBatch }
        let body = try OZLOG.encode(batch)
        guard body.count <= CompanionProtocol.maxPoseBatchBytes else { throw CompanionError.invalidPoseBatch }

        let url = try CompanionProtocol.posesURL(baseURL: configuration.baseURL, cameraID: cameraID)
        var request = makeAuthorizedRequest(
            url: url,
            method: "POST",
            token: configuration.token,
            timeout: CompanionProtocol.poseRequestTimeout
        )
        request.setValue(OZLOG.contentType, forHTTPHeaderField: CompanionProtocol.contentTypeHeader)
        request.httpBody = body

        let (_, response) = try await perform(request: request, configuration: configuration)
        try validateHTTPStatus(response: response, expected: 204)
    }

    func uploadDiagnostics(
        configuration: CompanionConfiguration, cameraID: String, events: [CameraDiagnosticEvent]
    ) async throws {
        guard let body = CameraDiagnosticEvent.encodedBatch(events) else {
            throw CompanionError.invalidDiagnosticBatch
        }
        let id = try CompanionProtocol.validateCameraID(cameraID)
        let url = configuration.baseURL.appending(path: "v1/cameras/\(id)/diagnostics")
        var request = makeAuthorizedRequest(
            url: url, method: "POST", token: configuration.token, timeout: CompanionProtocol.poseRequestTimeout
        )
        request.setValue(CompanionProtocol.jsonContentType, forHTTPHeaderField: CompanionProtocol.contentTypeHeader)
        request.httpBody = body
        let (_, response) = try await perform(request: request, configuration: configuration)
        try validateHTTPStatus(response: response, expected: 204)
    }

    func makeAuthorizedRequest(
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

    private func perform(
        request: URLRequest, configuration: CompanionConfiguration
    ) async throws -> (Data, HTTPURLResponse) {
        try Task.checkCancellation()
        let (requestSession, delegate) = session(for: configuration)
        let data: Data
        let response: URLResponse
        do {
            (data, response) = try await requestSession.data(for: request, delegate: delegate)
        } catch let error as URLError {
            if delegate.didRejectTrust { throw CompanionError.untrustedHubCertificate }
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
