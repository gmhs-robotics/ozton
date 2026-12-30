import FlatBuffers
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
            guard record.streamId == revision, let time = record.timestampUs,
                  timestamp == nil || timestamp == time, abs(Double(time) - Double(micros)) <= 1,
                  record.payloadType == .event, let event = record.payload(type: OzLog_Event.self),
                  event.kind == "RENDER_POSES" else { throw CompanionError.invalidResponse }
            timestamp = time
            var fields = [String: OzLog_Field]()
            for field in event.fields {
                guard let name = field.name, fields.updateValue(field, forKey: name) == nil
                else { throw CompanionError.invalidResponse }
            }
            guard fields["provenance"]?.type == .text, fields["provenance"]?.text == "derived_preview",
                  fields["scene_revision"]?.type == .text, fields["scene_revision"]?.text == mesh,
                  fields["compact"]?.type == .bool, fields["compact"]?.scalar == (compact ? 1 : 0),
                  fields["first_entity"]?.type == .unsigned,
                  fields["first_entity"]?.scalar == UInt64(data.count / stride),
                  let entities = fields["entities"], entities.type == .unsigned,
                  let count = Int(exactly: entities.scalar), (2...8192).contains(count),
                  total == nil || total == count, let poses = fields["xyz_xyzw"], poses.type == .bytes,
                  !poses.bytes.isEmpty, poses.bytes.count.isMultiple(of: stride),
                  data.count + poses.bytes.count <= count * stride
            else { throw CompanionError.invalidResponse }
            total = count
            data.append(contentsOf: poses.bytes)
        }
        guard let total, data.count == total * stride else { throw CompanionError.invalidResponse }
        return data
    }
}
