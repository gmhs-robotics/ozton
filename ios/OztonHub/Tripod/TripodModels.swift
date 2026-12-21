import Foundation

/// Measured relative to the robot origin with Ozton's right, forward, up axes.
struct ChassisTagMount: Hashable, Codable, Sendable {
    let id: UInt32
    let sizeM: Double
    let heightM: Double
    let rightM: Double
    let forwardM: Double
    let topYawRad: Double

    enum CodingKeys: String, CodingKey {
        case id
        case sizeM = "size_m"
        case heightM = "height_m"
        case rightM = "right_m"
        case forwardM = "forward_m"
        case topYawRad = "top_yaw_rad"
    }

    var isValid: Bool {
        (200...255).contains(id) &&
        [sizeM, heightM, rightM, forwardM, topYawRad].allSatisfy { Float($0).isFinite } &&
        Float(sizeM) > 0 && Float(heightM) > 0
    }
}

struct TripodRequest: Equatable, Sendable {
    let id: UUID
    let mount: ChassisTagMount
}

struct RobotReference: Hashable, Codable, Sendable {
    let lockID: String
    let tagID: UInt32
    let captureUnixUs: Int64
    let xM: Double
    let yM: Double
    let headingRad: Double
    let confidence: Double
    let reprojectionRMSEPx: Double

    enum CodingKeys: String, CodingKey {
        case lockID = "lock_id"
        case tagID = "tag_id"
        case captureUnixUs = "capture_unix_us"
        case xM = "x_m"
        case yM = "y_m"
        case headingRad = "heading_rad"
        case confidence
        case reprojectionRMSEPx = "reprojection_rmse_px"
    }

    func isFresh(at now: Date) -> Bool {
        guard captureUnixUs > 0, captureUnixUs <= (1 << 53), (200...255).contains(tagID),
              let uuid = UUID(uuidString: lockID), uuid.uuidString.lowercased() == lockID,
              [xM, yM, headingRad, confidence, reprojectionRMSEPx].allSatisfy(\.isFinite),
              (-Double.pi...Double.pi).contains(headingRad),
              (0...1).contains(confidence), reprojectionRMSEPx >= 0 else { return false }
        let age = now.timeIntervalSince1970 - Double(captureUnixUs) / 1_000_000
        return (0...0.5).contains(age)
    }
}

struct RobotTagFit: Sendable {
    let xM: Double
    let yM: Double
    let headingRad: Double
    let confidence: Double
    let reprojectionRMSEPx: Double
}

struct TripodAnchor: Sendable {
    let request: TripodRequest
    let pose: GpsPoseEstimate
}

enum TripodFrameState: Sendable {
    case inactive
    case acquiring(UUID)
    case unverified(UUID)
    case verified(UUID, RobotReference?)
    case invalidated(UUID)

    var id: UUID? {
        switch self {
        case .inactive: nil
        case .acquiring(let id), .unverified(let id), .verified(let id, _), .invalidated(let id): id
        }
    }

    var reference: RobotReference? {
        guard case .verified(_, let reference) = self else { return nil }
        return reference
    }
}
