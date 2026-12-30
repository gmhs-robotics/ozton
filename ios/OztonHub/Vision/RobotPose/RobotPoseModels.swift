import Foundation

/// Locally measured chassis AprilTag mount relative to the robot origin
/// in Ozton's right, forward, up axes (meters, radians).
struct ChassisTagMount: Hashable, Codable, Sendable {
    let id: UInt32
    let sizeM: Double
    let heightM: Double
    let rightM: Double
    let forwardM: Double
    let topYawRad: Double
    var sideMount: Bool? = nil

    enum CodingKeys: String, CodingKey {
        case id
        case sizeM = "size_m"
        case heightM = "height_m"
        case rightM = "right_m"
        case forwardM = "forward_m"
        case topYawRad = "top_yaw_rad"
        case sideMount = "side_mount"
    }

    var isValid: Bool {
        RobotTagFamily.robotIDRange.contains(id) &&
        [sizeM, heightM, rightM, forwardM, topYawRad].allSatisfy { Float($0).isFinite } &&
        Float(sizeM) > 0 && Float(heightM) > 0
    }
}

/// Composed same-exposure robot pose reference serialized over companion/v1.
/// The `lock_id` wire field carries the local phone mount-session UUID for Hub
/// monotonicity and provenance without any stationary lock workflow.
struct RobotReference: Hashable, Codable, Sendable {
    let lockID: String
    let tagID: UInt32
    let captureUnixUs: Int64
    let xM: Double
    let yM: Double
    let headingRad: Double
    let confidence: Double
    let reprojectionRMSEPx: Double
    var xStdM: Double? = nil
    var yStdM: Double? = nil
    var headingStdRad: Double? = nil

    enum CodingKeys: String, CodingKey {
        case lockID = "lock_id"
        case tagID = "tag_id"
        case captureUnixUs = "capture_unix_us"
        case xM = "x_m"
        case yM = "y_m"
        case headingRad = "heading_rad"
        case xStdM = "x_std_m"
        case yStdM = "y_std_m"
        case headingStdRad = "heading_std_rad"
        case confidence
        case reprojectionRMSEPx = "reprojection_rmse_px"
    }

    func isFresh(at now: Date) -> Bool {
        guard captureUnixUs > 0, captureUnixUs <= (1 << 53),
              RobotTagFamily.robotIDRange.contains(tagID),
              let uuid = UUID(uuidString: lockID), uuid.uuidString.lowercased() == lockID,
              [xM, yM, headingRad, confidence, reprojectionRMSEPx].allSatisfy(\.isFinite),
              (-Double.pi...Double.pi).contains(headingRad),
              (0...1).contains(confidence), reprojectionRMSEPx >= 0 else { return false }
        let age = now.timeIntervalSince1970 - Double(captureUnixUs) / 1_000_000
        return (0...0.5).contains(age)
    }
}

/// Geometric fit result of a horizontal up-facing chassis tag against a camera pose.
struct RobotTagFit: Equatable, Sendable {
    let tagID: UInt32
    let xM: Double
    let yM: Double
    let headingRad: Double
    let confidence: Double
    let reprojectionRMSEPx: Double
}
