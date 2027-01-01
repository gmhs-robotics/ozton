import CoreMedia
import Foundation

/// Keeps frame spacing on the capture clock while its wall-time mapping is valid.
struct CameraExposureClock {
    private var anchor: (host: CMTime, unix: Double)?
    private var last: (exposure: CMTime, unixUs: Int64)?

    mutating func unixMicroseconds(for exposure: CMTime, hostNow: CMTime, wallNow: Date) -> Int64? {
        let age = CMTimeSubtract(hostNow, exposure).seconds
        guard age.isFinite && (0...0.5).contains(age) else { return nil }
        if let last, CMTimeCompare(exposure, last.exposure) <= 0 { return nil }
        let wall = wallNow.timeIntervalSince1970
        var unix = wall - age
        if let anchor {
            let mapped = anchor.unix + CMTimeSubtract(exposure, anchor.host).seconds
            if (-0.001...0.5).contains(wall - mapped) {
                unix = mapped
            } else {
                // A clock adjustment would otherwise reject every remaining frame
                // until the scan restarts. Preserve the measured presentation age.
                self.anchor = nil
            }
        }
        let value = (unix * 1_000_000).rounded()
        guard value.isFinite, value > 0, value <= Double(1 << 53) else { return nil }
        if anchor == nil { anchor = (hostNow, wall) }
        let unixUs = Int64(value)
        guard unixUs > (last?.unixUs ?? 0) else { return nil }
        last = (exposure, unixUs)
        return unixUs
    }
}
