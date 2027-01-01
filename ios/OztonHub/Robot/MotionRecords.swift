import Foundation

/// Entity numbers are absolute pose slots in the installed mesh. Only a
/// complete, contiguous snapshot can replace the renderer's current poses.
enum MotionRecords {
    static func decode(_ records: Data, info: MotionInfo, revision: UInt64) throws -> Data {
        let compact = info.compact == true
        let stride = compact ? 14 : 28
        guard let mesh = info.mesh, !mesh.isEmpty, records.count <= 512 * 1024,
              let micros = UInt64(exactly: (info.frame.seconds * 1_000_000).rounded(.down))
        else { throw CompanionError.invalidResponse }
        var data = Data()
        var total: Int?
        var timestamp: UInt64?
        try OZLOG.records(records) { record in
            guard record.stream == revision, let time = record.time,
                  timestamp == nil || timestamp == time, abs(Double(time) - Double(micros)) <= 1,
                  record.kind == "RENDER_POSES" else { throw CompanionError.invalidResponse }
            timestamp = time
            let fields = record.fields
            guard fields["provenance"] == .text("derived_preview"),
                  fields["scene_revision"] == .text(mesh),
                  fields["compact"] == .bool(compact),
                  fields["first_entity"] == .unsigned(UInt64(data.count / stride)),
                  case let .unsigned(entities)? = fields["entities"],
                  let count = Int(exactly: entities), (2...8192).contains(count),
                  total == nil || total == count,
                  case let .bytes(poses)? = fields["xyz_xyzw"],
                  !poses.isEmpty, poses.count.isMultiple(of: stride),
                  data.count + poses.count <= count * stride
            else { throw CompanionError.invalidResponse }
            total = count
            data.append(poses)
        }
        guard let total, data.count == total * stride else { throw CompanionError.invalidResponse }
        return data
    }
}
