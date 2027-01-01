import Foundation

enum RobotTagMountStorage {
    private static let key = "ozton.hub.robotTagMount"

    static func load(from defaults: UserDefaults) -> [ChassisTagMount] {
        guard let data = defaults.data(forKey: key) else { return [] }
        let decoder = JSONDecoder()
        let mounts = (try? decoder.decode([ChassisTagMount].self, from: data))
            ?? (try? decoder.decode(ChassisTagMount.self, from: data)).map { [$0] } ?? []
        var seen = Set<UInt32>()
        return mounts.filter { $0.isValid && seen.insert($0.id).inserted }
    }

    static func save(_ mounts: [ChassisTagMount], to defaults: UserDefaults) {
        guard let data = try? JSONEncoder().encode(mounts) else { return }
        defaults.set(data, forKey: key)
    }
}

/// Live streaming and one-shot sharing consume the same exposure at most once.
struct RobotReferenceGate {
    private var lastExposure: Int64?

    mutating func reset() {
        lastExposure = nil
    }

    mutating func take(
        _ reference: RobotReference?,
        exposure: Int64?,
        sessionID: UUID?,
        now: Date = Date()
    ) -> RobotReference? {
        guard let reference, let sessionID,
              reference.lockID == sessionID.uuidString.lowercased(),
              reference.captureUnixUs == exposure,
              reference.isFresh(at: now),
              reference.captureUnixUs > (lastExposure ?? 0)
        else { return nil }
        lastExposure = reference.captureUnixUs
        return reference
    }
}
