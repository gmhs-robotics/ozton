import CoreMedia
import Foundation

/// Relates synchronized capture presentation time to Unix time once per session.
/// Keeps inter-frame ordering on the capture clock even if wall time is adjusted.
struct CameraExposureClock {
    private var anchor: (host: CMTime, unix: Double)?

    mutating func unixMicroseconds(for exposure: CMTime, hostNow: CMTime, wallNow: Date) -> Int64? {
        let age = CMTimeSubtract(hostNow, exposure).seconds
        guard age.isFinite && (0...0.5).contains(age) else { return nil }
        if anchor == nil { anchor = (hostNow, wallNow.timeIntervalSince1970) }
        guard let anchor else { return nil }
        let elapsed = CMTimeSubtract(exposure, anchor.host).seconds
        let value = ((anchor.unix + elapsed) * 1_000_000).rounded()
        guard value.isFinite, value > 0, value < Double(Int64.max) else { return nil }
        let wallAge = wallNow.timeIntervalSince1970 - value / 1_000_000
        guard (-0.001...0.5).contains(wallAge) else { return nil }
        return Int64(value)
    }
}
