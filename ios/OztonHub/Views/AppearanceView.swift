import SwiftUI

struct AppearanceView: View {
    @Environment(\.oztonPalette) private var palette
    @Environment(\.colorScheme) private var scheme
    @Bindable var store: CompanionStore

    var body: some View {
        OztonList {
            Section("Mode") {
                Picker("Mode", selection: $store.selectedAppearance) {
                    ForEach(OztonAppearance.allCases) { mode in
                        Text(mode.rawValue).tag(mode)
                    }
                }
                .pickerStyle(.segmented)
                .labelsHidden()
            }
            Section("Theme") {
                ForEach(OztonTheme.allCases) { theme in
                    let preview = theme.palette(for: scheme, accent: store.selectedAccent, dark: store.darkVariant)
                    choice(theme.rawValue, selected: store.selectedTheme == theme) {
                        store.selectedTheme = theme
                    } sample: {
                        ThemePreview(colors: preview).padding(.vertical, 6)
                    }
                }
            }
            if store.selectedTheme == .ozton {
                Section("Accent") {
                    ForEach(OztonAccent.allCases) { accent in
                        choice(accent.title, selected: store.selectedAccent == accent) {
                            store.selectedAccent = accent
                        } sample: {
                            Circle()
                                .fill(OztonPalette.tint(accent, light: scheme == .light))
                                .frame(width: 22, height: 22)
                        }
                    }
                }
            } else {
                Section {
                    ForEach(CatppuccinDark.allCases) { variant in
                        choice(variant.rawValue, selected: store.darkVariant == variant) {
                            store.darkVariant = variant
                        } sample: {
                            ThemePreview(colors: variant.palette).padding(.vertical, 6)
                        }
                    }
                } header: {
                    Text("Dark variant")
                } footer: {
                    Text("Light mode uses Latte. System switches between Latte and the selected dark variant.")
                }
            }
        }
        .navigationTitle("Appearance")
        .navigationBarTitleDisplayMode(.inline)
    }

    private func choice<Sample: View>(
        _ title: String, selected: Bool, action: @escaping () -> Void,
        @ViewBuilder sample: () -> Sample
    ) -> some View {
        Button(action: action) {
            HStack(spacing: 14) {
                sample().accessibilityHidden(true)
                Text(title).foregroundStyle(palette.text)
                Spacer()
                if selected {
                    Image(systemName: "checkmark").fontWeight(.semibold)
                }
            }
            .frame(maxWidth: .infinity, minHeight: 44)
            .contentShape(Rectangle())
        }
        .accessibilityAddTraits(selected ? .isSelected : [])
    }
}

/// A miniature field route shows the surface, grid, waypoint and action colors together.
struct ThemePreview: View {
    let colors: OztonPalette

    var body: some View {
        Canvas { context, size in
            let bounds = CGRect(origin: .zero, size: size)
            context.fill(Path(bounds), with: .color(colors.bg))
            var grid = Path()
            for x in stride(from: CGFloat.zero, to: size.width, by: 14) {
                grid.move(to: CGPoint(x: x, y: 0))
                grid.addLine(to: CGPoint(x: x, y: size.height))
            }
            for y in stride(from: CGFloat.zero, to: size.height, by: 14) {
                grid.move(to: CGPoint(x: 0, y: y))
                grid.addLine(to: CGPoint(x: size.width, y: y))
            }
            context.stroke(grid, with: .color(colors.border), lineWidth: 0.7)
            let start = CGPoint(x: 13, y: 31)
            let end = CGPoint(x: 57, y: 11)
            var path = Path()
            path.move(to: start)
            path.addCurve(to: end, control1: CGPoint(x: 40, y: 31), control2: CGPoint(x: 28, y: 11))
            context.stroke(path, with: .color(colors.accent), lineWidth: 2.5)
            context.fill(Path(ellipseIn: CGRect(x: start.x - 3, y: start.y - 3, width: 6, height: 6)),
                         with: .color(colors.text))
            let robot = Path(roundedRect: CGRect(x: end.x - 5, y: end.y - 5, width: 10, height: 10), cornerRadius: 3)
            context.fill(robot, with: .color(colors.accent))
        }
        .frame(width: 70, height: 42)
        .clipShape(RoundedRectangle(cornerRadius: 8))
        .overlay(RoundedRectangle(cornerRadius: 8).strokeBorder(colors.outline.opacity(0.5)))
        .accessibilityHidden(true)
    }
}
