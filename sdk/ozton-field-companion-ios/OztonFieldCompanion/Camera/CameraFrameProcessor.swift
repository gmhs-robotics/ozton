import CoreVideo
import Foundation
import ImageIO

/// Called on the capture delegate's serial queue. AVFoundation discards queued frames
/// when GPU processing exceeds the sampling budget.
final class CameraFrameProcessor {
    private lazy var vision = MetalFieldVision.make()
    private let clock = ContinuousClock()
    private var nextFrameAt: ContinuousClock.Instant?
    private var nextID: UInt64 = 0

    func process(_ buffer: CVPixelBuffer, orientation: CGImagePropertyOrientation,
                 intrinsics: CameraIntrinsics?) -> LiveCameraFrame? {
        let now = clock.now
        if let nextFrameAt, now < nextFrameAt { return nil }
        nextFrameAt = now + .milliseconds(125)
        nextID &+= 1
        let capturedAt = Date()
        guard let jpeg = try? FrameEncoder.encode(pixelBuffer: buffer, orientation: orientation) else {
            return nil
        }
        let analysis = vision?.analyze(buffer, orientation: orientation, intrinsics: intrinsics) ?? .unavailable
        return LiveCameraFrame(id: nextID, capturedAt: capturedAt, image: AnalyzedFieldImage(jpeg: jpeg, analysis: analysis))
    }
}
