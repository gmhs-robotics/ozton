import Foundation
import os

struct CompanionPacket: Sendable {
    let metadata: Data
    let image: Data
    var renderRevision: UInt64?
}

struct PacketReader {
    var renderRevision: UInt64?
    private var pending = Data()
    private let limit: Int

    init(motion: Bool = false) {
        limit = motion ? 48 * 1024 * 1024 : CompanionProtocol.maxFrameBytes
    }

    mutating func receive(_ data: Data, emit: (CompanionPacket) -> Void) throws {
        // URLSession has already expanded HTTP gzip. Bound each partial
        // packet even if a single callback delivers many complete packets.
        var incoming = data[...]
        repeat {
            let room = 8 + 1_048_576 + limit - pending.count
            guard room > 0 else { throw CompanionError.invalidResponse }
            pending.append(contentsOf: incoming.prefix(room))
            incoming = incoming.dropFirst(room)
            try drain(emit: emit)
        } while !incoming.isEmpty
    }

    private mutating func drain(emit: (CompanionPacket) -> Void) throws {
        while pending.count >= 8 {
            let (metadata, image) = pending.withUnsafeBytes { bytes in
                (Int(bytes.loadUnaligned(as: UInt32.self).bigEndian),
                 Int(bytes.loadUnaligned(fromByteOffset: 4, as: UInt32.self).bigEndian))
            }
            guard metadata > 0, metadata <= 1_048_576, image <= limit else {
                throw CompanionError.invalidResponse
            }
            let end = 8 + metadata + image
            guard pending.count >= end else { return }
            let body = pending.dropFirst(8)
            emit(CompanionPacket(metadata: Data(body.prefix(metadata)),
                                 image: Data(body.dropFirst(metadata).prefix(image)),
                                 renderRevision: renderRevision))
            pending.removeFirst(end)
        }
    }
}

/// URLSession owns the delegate. Closing the consumer cancels the HTTP request,
/// even when no further bytes arrive. Only complete packets can replace a frame.
final class CompanionStream: NSObject, URLSessionDataDelegate, Sendable {
    typealias Feed = AsyncThrowingStream<CompanionPacket, any Error>
    private let output: Feed.Continuation
    private let reader: OSAllocatedUnfairLock<PacketReader>

    private let revision: UInt64?

    init(output: Feed.Continuation, revision: UInt64?) {
        self.revision = revision
        reader = OSAllocatedUnfairLock(initialState: PacketReader(motion: revision != nil))
        self.output = output
    }

    func urlSession(_ session: URLSession, task: URLSessionTask, willPerformHTTPRedirection response: HTTPURLResponse,
                    newRequest request: URLRequest, completionHandler: @escaping @Sendable (URLRequest?) -> Void) {
        completionHandler(nil)
    }

    func urlSession(_ session: URLSession, dataTask: URLSessionDataTask, didReceive response: URLResponse,
                    completionHandler: @escaping @Sendable (URLSession.ResponseDisposition) -> Void) {
        if let status = (response as? HTTPURLResponse)?.statusCode, status == 401 || status == 403 {
            output.finish(throwing: CompanionError.unauthorized(statusCode: status))
            completionHandler(.cancel)
            return
        }
        guard (response as? HTTPURLResponse)?.statusCode == 200,
              response.mimeType == "application/vnd.ozton.stream" else {
            output.finish(throwing: CompanionError.invalidResponse)
            completionHandler(.cancel)
            return
        }
        // Older Hubs ignore the offer and return the original pose prefix.
        if let selection = (response as? HTTPURLResponse)?.value(forHTTPHeaderField: "Ozton-Subscription") {
            guard selection == "render/6", let revision else {
                output.finish(throwing: CompanionError.invalidResponse)
                completionHandler(.cancel)
                return
            }
            reader.withLock { $0.renderRevision = revision }
        }
        completionHandler(.allow)
    }

    func urlSession(_ session: URLSession, dataTask: URLSessionDataTask, didReceive data: Data) {
        do {
            try reader.withLock { reader in
                try reader.receive(data) { _ = output.yield($0) }
            }
        } catch {
            output.finish(throwing: error)
            dataTask.cancel()
        }
    }

    func urlSession(_ session: URLSession, task: URLSessionTask, didCompleteWithError error: (any Error)?) {
        output.finish(throwing: error)
    }
}

struct FieldControl: Encodable, Sendable {
    enum Action: String, Encodable, Sendable { case play, pause, seek, step, cancel }
    let action: Action
    var session: UInt64?
    var seconds: Double?
    var forward: Bool?
    var job: String?
}

struct ViewFeedback: Encodable, Sendable {
    let stream: String
    let sequence: UInt64
    let view: RobotViewRequest
}

struct LiveMetadata: Decodable, Sendable {
    let stream: String
    let sequence: UInt64
    let projection: [Float]
    let frame: FieldSnapshot
}

extension CompanionClient {
    func packets(_ configuration: CompanionConfiguration, view: RobotViewRequest?, presenceOnly: Bool = false) throws -> CompanionStream.Feed {
        try Task.checkCancellation()
        let path = view.map { "live/\($0.revision)" } ?? "events"
        var request = makeAuthorizedRequest(
            url: configuration.baseURL.appending(path: "v1/\(path)"),
            method: view == nil ? "GET" : "POST", token: configuration.token,
            timeout: CompanionProtocol.statusRequestTimeout
        )
        if presenceOnly {
            request.setValue("presence", forHTTPHeaderField: "Ozton-Subscription")
        }
        if let view {
            request.setValue("application/json", forHTTPHeaderField: "Content-Type")
            if view.motion {
                request.setValue("render/6", forHTTPHeaderField: "Ozton-Subscription")
            }
            request.httpBody = try JSONEncoder().encode(view)
        }
        let (feed, output) = CompanionStream.Feed.makeStream(bufferingPolicy: .bufferingNewest(1))
        let task = session(for: configuration).0.dataTask(with: request)
        task.delegate = CompanionStream(output: output, revision: view?.motion == true ? view?.revision : nil)
        output.onTermination = { [weak task] _ in task?.cancel() }
        task.resume()
        return feed
    }
}

/// Periodically polls `GET /v1/status` while keeping the rate at or below 1 Hz.
@MainActor
final class StatusPoller {
    private let interval: TimeInterval
    private var task: Task<Void, Never>?

    init(interval: TimeInterval = CompanionProtocol.defaultStatusPollInterval) {
        self.interval = max(interval, CompanionProtocol.minimumStatusPollInterval)
    }

    var isRunning: Bool {
        task != nil
    }

    func start(
        immediate: Bool = false,
        operation: @escaping @MainActor () async -> Void
    ) {
        stop()
        let sleepNanoseconds = UInt64(interval * 1_000_000_000)
        task = Task { [weak self] in
            if immediate {
                await operation()
            }
            while !Task.isCancelled {
                try? await Task.sleep(nanoseconds: sleepNanoseconds)
                guard !Task.isCancelled, self != nil else { break }
                await operation()
            }
        }
    }

    func stop() {
        task?.cancel()
        task = nil
    }

    deinit {
        task?.cancel()
    }
}
