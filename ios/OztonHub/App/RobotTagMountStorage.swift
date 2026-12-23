import Foundation

/// The surveyed mount belongs to this phone, independent of the connected Hub.
enum RobotTagMountStorage {
    private static let key = "ozton.hub.robotTagMount"

    static func load(from defaults: UserDefaults) -> ChassisTagMount? {
        guard let data = defaults.data(forKey: key),
              let mount = try? JSONDecoder().decode(ChassisTagMount.self, from: data),
              mount.isValid
        else { return nil }
        return mount
    }

    static func save(_ mount: ChassisTagMount?, to defaults: UserDefaults) {
        guard let mount else {
            defaults.removeObject(forKey: key)
            return
        }
        guard mount.isValid, let data = try? JSONEncoder().encode(mount) else { return }
        defaults.set(data, forKey: key)
    }
}
