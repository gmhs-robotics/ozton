import SwiftUI

/// Matches the desktop Ozton Hub accent choices in `sdk/ozton-hub/src/desktop_theme.rs`.
enum OztonAccent: String, CaseIterable, Identifiable, Sendable {
    case overrideGold = "override"
    case classicCyan = "cyan"
    case pushBackOrange = "push_back"
    case highStakesLime = "high_stakes"

    var id: String { rawValue }

    var title: String {
        switch self {
        case .overrideGold: "Override Gold"
        case .classicCyan: "Classic Cyan"
        case .pushBackOrange: "Push Back Orange"
        case .highStakesLime: "High Stakes Lime"
        }
    }

    func color(for scheme: ColorScheme) -> Color {
        switch (scheme, self) {
        case (.light, .overrideGold): Color(hex: 0x7C6100)
        case (_, .overrideGold): Color(hex: 0xF5C518)
        case (.light, .classicCyan): Color(hex: 0x076C85)
        case (_, .classicCyan): Color(hex: 0x53CCE9)
        case (.light, .pushBackOrange): Color(hex: 0x9D5100)
        case (_, .pushBackOrange): Color(hex: 0xF39A3B)
        case (.light, .highStakesLime): Color(hex: 0x506E01)
        case (_, .highStakesLime): Color(hex: 0xBFF03C)
        }
    }
}

/// Exact desktop Ozton Hub surface & semantic color tokens.
struct OztonPalette: Sendable {
    let bg: Color
    let panel: Color
    let raised: Color
    let border: Color
    let deep: Color
    let text: Color
    let dim: Color
    let dimmer: Color
    let accent: Color
    let yellow: Color
    let red: Color
    let blue: Color
    let green: Color

    init(colorScheme: ColorScheme, accent: OztonAccent = .overrideGold) {
        self.accent = accent.color(for: colorScheme)
        if colorScheme == .light {
            bg = Color(hex: 0xE5E8ED)
            panel = Color(hex: 0xFBFCFD)
            raised = Color(hex: 0xEDF0F4)
            border = Color(hex: 0xBDC4CE)
            deep = Color(hex: 0xD3D8E0)
            text = Color(hex: 0x12151A)
            dim = Color(hex: 0x515864)
            dimmer = Color(hex: 0x727A87)
            yellow = Color(hex: 0x796103)
            red = Color(hex: 0xC8111C)
            blue = Color(hex: 0x0D50FB)
            green = Color(hex: 0x1E732C)
        } else {
            bg = Color(hex: 0x121317)
            panel = Color(hex: 0x1B1D22)
            raised = Color(hex: 0x22242A)
            border = Color(hex: 0x3A3C43)
            deep = Color(hex: 0x0C0D10)
            text = Color(hex: 0xECECEE)
            dim = Color(hex: 0x8B8D95)
            dimmer = Color(hex: 0x62646B)
            yellow = Color(hex: 0xEBC328)
            red = Color(hex: 0xE0414A)
            blue = Color(hex: 0x4D7BF0)
            green = Color(hex: 0x4FBF62)
        }
    }
}

extension Color {
    init(hex: UInt32, alpha: Double = 1.0) {
        self.init(
            red: Double((hex >> 16) & 0xFF) / 255.0,
            green: Double((hex >> 8) & 0xFF) / 255.0,
            blue: Double(hex & 0xFF) / 255.0,
            opacity: alpha
        )
    }
}

struct OztonEyebrow: View {
    let text: String
    let palette: OztonPalette

    var body: some View {
        Text(text.uppercased())
            .font(.caption2.weight(.bold).monospaced())
            .tracking(1.1)
            .foregroundStyle(palette.accent)
    }
}

struct OztonMetricTile: View {
    let label: String
    let value: String
    let valueColor: Color
    let palette: OztonPalette

    var body: some View {
        VStack(alignment: .leading, spacing: 2) {
            Text(label)
                .font(.caption2)
                .foregroundStyle(palette.dim)
            Text(value)
                .font(.subheadline.weight(.semibold).monospacedDigit())
                .foregroundStyle(valueColor)
                .lineLimit(1)
                .minimumScaleFactor(0.8)
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding(.horizontal, 10)
        .padding(.vertical, 7)
        .background(palette.raised, in: RoundedRectangle(cornerRadius: 6))
        .overlay(
            RoundedRectangle(cornerRadius: 6)
                .strokeBorder(palette.border, lineWidth: 1)
        )
        .accessibilityElement(children: .combine)
        .accessibilityLabel("\(label): \(value)")
    }
}
