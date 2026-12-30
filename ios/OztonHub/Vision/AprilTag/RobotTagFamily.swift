/// Independent AprilTag family definition for optional chassis marker detection.
/// Kept completely separate from GPS field geometry.
enum RobotTagFamily {
    static let robotIDRange: ClosedRange<UInt32> = firstID...lastID
}
