import Foundation
import ImageIO

/// A short presentation hold bridges isolated detector misses. LiveFrame remains the
/// sole source for measurement, robot pose composition, logging, and upload decisions.
struct ScannerOverlayState {
    struct Snapshot {
        let width: Int
        let height: Int
        let outlines: [FieldOutline]
        let pose: GpsPoseEstimate?
    }

    private static let minimumHold: TimeInterval = 0.10
    private static let maxCaptureAge: TimeInterval = 0.5

    private struct Sample<Value> {
        let value: Value
        let capturedAt: Date
        let presentedAt: Date
        let hold: TimeInterval

        func fresh(at now: Date) -> Value? {
            guard (0...hold).contains(now.timeIntervalSince(presentedAt)),
                  (0...ScannerOverlayState.maxCaptureAge).contains(now.timeIntervalSince(capturedAt)) else {
                return nil
            }
            return value
        }
    }

    private(set) var orientation: CGImagePropertyOrientation = .right
    private var width = 0
    private var height = 0
    private var gpsOutlines: Sample<[FieldOutline]>?
    private var tagOutlines: Sample<[FieldOutline]>?
    private var localized: Sample<GpsPoseEstimate>?

    init(orientation: CGImagePropertyOrientation = .right) {
        self.orientation = orientation
    }

    mutating func clear() { self = Self(orientation: orientation) }

    mutating func observe(_ frame: LiveCameraFrame, presentedAt: Date) {
        let metrics = frame.metrics
        guard orientation == metrics.orientation else { return }
        if width != metrics.frameWidth || height != metrics.frameHeight {
            clear()
            width = metrics.frameWidth
            height = metrics.frameHeight
        }
        let gps = frame.analysis.outlines.filter { $0.kind == .gps }
        let tags = frame.analysis.outlines.filter { $0.kind == .robotTag }
        // Time spent analyzing an exposure does not consume its display interval.
        // Allow one missed result at the measured cadence, within the capture age limit.
        let fps = metrics.analyzedFPS
        let hold = fps.isFinite && fps > 0 ? max(Self.minimumHold, 2 / fps) : Self.minimumHold
        if !gps.isEmpty {
            gpsOutlines = Sample(value: gps, capturedAt: frame.capturedAt, presentedAt: presentedAt, hold: hold)
        }
        if !tags.isEmpty {
            tagOutlines = Sample(value: tags, capturedAt: frame.capturedAt, presentedAt: presentedAt, hold: hold)
        }
        if let pose = frame.analysis.pose {
            localized = Sample(value: pose, capturedAt: frame.capturedAt, presentedAt: presentedAt, hold: hold)
        }
    }

    func snapshot(at now: Date) -> Snapshot? {
        let outlines = (gpsOutlines?.fresh(at: now) ?? []) + (tagOutlines?.fresh(at: now) ?? [])
        let pose = localized?.fresh(at: now)
        guard !outlines.isEmpty || pose != nil else { return nil }
        return Snapshot(width: width, height: height, outlines: outlines, pose: pose)
    }
}
