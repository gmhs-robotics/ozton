import Foundation
import os

struct CompanionPacket: Sendable {
    let metadata: Data
    let image: Data
}

struct PacketReader {
    private var pending = Data()
    private let limit: Int

    init(motion: Bool = false) {
        limit = motion ? 48 * 1024 * 1024 : CompanionProtocol.maxFrameBytes
    }

    mutating func receive(_ data: Data, emit: (CompanionPacket) -> Void) throws {
        pending.append(data)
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
            emit(CompanionPacket(metadata: Data(body.prefix(metadata)), image: Data(body.dropFirst(metadata).prefix(image))))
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

    init(output: Feed.Continuation, motion: Bool = false) {
        reader = OSAllocatedUnfairLock(initialState: PacketReader(motion: motion))
        self.output = output
    }

    func urlSession(_ session: URLSession, task: URLSessionTask, willPerformHTTPRedirection response: HTTPURLResponse,
                    newRequest request: URLRequest, completionHandler: @escaping @Sendable (URLRequest?) -> Void) {
        completionHandler(nil)
    }

    func urlSession(_ session: URLSession, dataTask: URLSessionDataTask, didReceive response: URLResponse,
                    completionHandler: @escaping @Sendable (URLSession.ResponseDisposition) -> Void) {
        guard (response as? HTTPURLResponse)?.statusCode == 200,
              response.mimeType == "application/vnd.ozton.stream" else {
            output.finish(throwing: CompanionError.invalidResponse)
            completionHandler(.cancel)
            return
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
    func packets(_ configuration: CompanionConfiguration, view: RobotViewRequest?) throws -> CompanionStream.Feed {
        try Task.checkCancellation()
        let path = view.map { "live/\($0.revision)" } ?? "events"
        var request = makeAuthorizedRequest(
            url: configuration.baseURL.appending(path: "v1/\(path)"),
            method: view == nil ? "GET" : "POST", token: configuration.token,
            timeout: CompanionProtocol.statusRequestTimeout
        )
        if let view {
            request.setValue("application/json", forHTTPHeaderField: "Content-Type")
            request.httpBody = try JSONEncoder().encode(view)
        }
        let (feed, output) = CompanionStream.Feed.makeStream(bufferingPolicy: .bufferingNewest(1))
        let task = session(for: configuration).0.dataTask(with: request)
        task.delegate = CompanionStream(output: output, motion: view?.motion == true)
        output.onTermination = { [weak task] _ in task?.cancel() }
        task.resume()
        return feed
    }
}
