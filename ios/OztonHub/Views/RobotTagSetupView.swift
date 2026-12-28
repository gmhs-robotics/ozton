import SwiftUI

struct RobotTagSetupView: View {
    @Environment(\.dismiss) private var dismiss
    @State private var id: Int?
    @State private var size: Double?
    @State private var height: Double?
    @State private var right: Double?
    @State private var forward: Double?
    @State private var yaw: Double?
    let save: (ChassisTagMount) -> Void

    init(mount: ChassisTagMount?, save: @escaping (ChassisTagMount) -> Void) {
        _id = State(initialValue: mount.map { Int($0.id) })
        _size = State(initialValue: mount?.sizeM)
        _height = State(initialValue: mount?.heightM)
        _right = State(initialValue: mount?.rightM)
        _forward = State(initialValue: mount?.forwardM)
        _yaw = State(initialValue: mount.map { $0.topYawRad * 180 / .pi })
        self.save = save
    }

    var body: some View {
        NavigationStack {
            OztonList {
                Section {
                    LabeledContent("Tag ID (200–255)") {
                        TextField("200–255", value: $id, format: .number)
                            .keyboardType(.numberPad)
                            .multilineTextAlignment(.trailing)
                            .accessibilityLabel("Tag ID")
                    }
                    decimal("Black edge size (m)", value: $size)
                    decimal("Tag height above floor (m)", value: $height)
                } header: {
                    Text("Up-facing tag36h11")
                }
                Section {
                    decimal("Center right of origin (m)", value: $right)
                    decimal("Center forward of origin (m)", value: $forward)
                    decimal("Printed top yaw (degrees)", value: $yaw)
                } header: {
                    Text("Local robot mount")
                } footer: {
                    Text("Stored locally on this iPhone. Measure from the robot origin. Use negative offsets for left or behind. Zero yaw points forward, and positive yaw turns left.")
                }
            }
            .navigationTitle("Tag mount setup")
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Cancel") { dismiss() }
                }
                ToolbarItem(placement: .confirmationAction) {
                    Button("Save") {
                        guard let mount else { return }
                        save(mount)
                        dismiss()
                    }
                    .disabled(mount == nil)
                }
            }
        }
    }

    private func decimal(_ title: String, value: Binding<Double?>) -> some View {
        LabeledContent(title) {
            TextField("Enter value", value: value, format: .number)
                .keyboardType(.numbersAndPunctuation)
                .multilineTextAlignment(.trailing)
                .accessibilityLabel(title)
        }
    }

    private var mount: ChassisTagMount? {
        guard let id, let tagID = UInt32(exactly: id), let size, let height,
              let right, let forward, let yaw else { return nil }
        let mount = ChassisTagMount(
            id: tagID, sizeM: size, heightM: height, rightM: right, forwardM: forward,
            topYawRad: yaw.truncatingRemainder(dividingBy: 360) * .pi / 180
        )
        return mount.isValid ? mount : nil
    }
}
