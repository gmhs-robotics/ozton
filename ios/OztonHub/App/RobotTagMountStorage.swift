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
