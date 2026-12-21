import SwiftUI

/// Matches the Ozton Design Contract v2.1 `#tokens` accent choices.
enum OztonAccent: String, CaseIterable, Identifiable, Sendable {
    case overrideGold = "Override"
    case classicCyan = "Cyan"
    case pushBackOrange = "PushBack"
    case highStakesLime = "HighStakes"

    var id: String { rawValue }

    var title: String {
        switch self {
        case .overrideGold: "Override"
        case .classicCyan: "Cyan"
        case .pushBackOrange: "Push Back"
        case .highStakesLime: "High Stakes"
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

enum OztonAppearance: String, CaseIterable, Identifiable, Sendable {
    case dark = "Dark"
    case light = "Light"
    case system = "System"

    var id: String { rawValue }

    var colorScheme: ColorScheme? {
        switch self {
        case .dark: .dark
        case .light: .light
        case .system: nil
        }
    }
}

enum OztonUnits: String, CaseIterable, Identifiable, Sendable {
    case inches = "Inches"
    case meters = "Meters"

    var id: String { rawValue }

    func formatLength(meters: Double) -> String {
        switch self {
        case .inches:
            String(format: "%.1f in", meters / 0.0254)
        case .meters:
            String(format: "%.2f m", meters)
        }
    }
}

/// Exact Ozton Design Contract v2.1 `#tokens` surface & semantic color tokens.
struct OztonPalette: Sendable {
    let brand: Color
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
    let onAction: Color
    let muted: Color
    let outline: Color
    let danger: Color
    let dangerPressed: Color
    let onDanger: Color

    init(colorScheme: ColorScheme, accent: OztonAccent = .overrideGold) {
        self.brand = Color(hex: 0xF5C518)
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
            onAction = .white
            muted = Color(hex: 0x515864)
            outline = Color(hex: 0x6E737E)
            danger = Color(hex: 0xA81924)
            dangerPressed = Color(hex: 0x791020)
            onDanger = Color(hex: 0xFBFCFD)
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
            onAction = Color(hex: 0x121317)
            muted = Color(hex: 0xB7BAC4)
            outline = Color(hex: 0x848894)
            danger = Color(hex: 0xFF969A)
            dangerPressed = Color(hex: 0xFFCBCF)
            onDanger = Color(hex: 0x1B1D22)
        }
    }
}

/// Exact Ozton Design Contract v2.1 `#mark` (64×64 viewBox) vector shape.
struct OztonMarkShape: Shape {
    func path(in rect: CGRect) -> Path {
        let sx = rect.width / 64.0
        let sy = rect.height / 64.0
        func p(_ x: CGFloat, _ y: CGFloat) -> CGPoint {
            CGPoint(x: rect.minX + x * sx, y: rect.minY + y * sy)
        }
        var path = Path()
        path.move(to: p(16, 2))
        path.addLine(to: p(48, 2))
        path.addLine(to: p(59, 13))
        path.addLine(to: p(22, 50))
        path.addLine(to: p(43, 50))
        path.addLine(to: p(50, 43))
        path.addLine(to: p(50, 31))
        path.addLine(to: p(62, 19))
        path.addLine(to: p(62, 48))
        path.addLine(to: p(48, 62))
        path.addLine(to: p(16, 62))
        path.addLine(to: p(5, 51))
        path.addLine(to: p(42, 14))
        path.addLine(to: p(21, 14))
        path.addLine(to: p(14, 21))
        path.addLine(to: p(14, 33))
        path.addLine(to: p(2, 45))
        path.addLine(to: p(2, 16))
        path.closeSubpath()
        return path
    }
}

/// v2.1 iOS prominent primary button (50 pt min height, 16 pt inset, 12 pt radius).
struct OztonPrimaryButtonStyle: ButtonStyle {
    let palette: OztonPalette
    @Environment(\.isEnabled) private var isEnabled

    func makeBody(configuration: Configuration) -> some View {
        configuration.label
            .font(.headline)
            .frame(maxWidth: .infinity, minHeight: 50)
            .padding(.horizontal, 16)
            .foregroundStyle(isEnabled ? palette.onAction : palette.muted)
            .background(
                RoundedRectangle(cornerRadius: 12)
                    .fill(isEnabled ? palette.accent.opacity(configuration.isPressed ? 0.86 : 1.0) : palette.panel)
            )
            .overlay(
                RoundedRectangle(cornerRadius: 12)
                    .strokeBorder(
                        isEnabled ? Color.clear : palette.outline,
                        style: StrokeStyle(lineWidth: 1, dash: isEnabled ? [] : [5, 4])
                    )
            )
    }
}

/// v2.1 iOS secondary button (50 pt min height, 16 pt inset, 12 pt radius, 1 pt outline).
struct OztonSecondaryButtonStyle: ButtonStyle {
    let palette: OztonPalette
    @Environment(\.isEnabled) private var isEnabled

    func makeBody(configuration: Configuration) -> some View {
        configuration.label
            .font(.headline)
            .frame(maxWidth: .infinity, minHeight: 50)
            .padding(.horizontal, 16)
            .foregroundStyle(isEnabled ? palette.text : palette.muted)
            .background(
                RoundedRectangle(cornerRadius: 12)
                    .fill(palette.raised.opacity(configuration.isPressed ? 0.78 : 1.0))
            )
            .overlay(
                RoundedRectangle(cornerRadius: 12)
                    .strokeBorder(
                        palette.outline,
                        style: StrokeStyle(lineWidth: 1, dash: isEnabled ? [] : [5, 4])
                    )
            )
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

struct OztonBrandBar: View {
    let palette: OztonPalette
    let statusTitle: String
    let isConnected: Bool
    let onTapStatus: () -> Void

    var body: some View {
        HStack(spacing: 10) {
            OztonMarkShape()
                .fill(palette.text)
                .frame(width: 24, height: 24)
                .accessibilityHidden(true)
            Text("Ozton Hub")
                .font(.headline)
                .foregroundStyle(palette.text)
            Spacer()
            Button(action: onTapStatus) {
                Text(statusTitle)
                    .font(.subheadline.weight(.medium))
                    .foregroundStyle(isConnected ? palette.green : palette.accent)
                    .frame(minHeight: 44)
            }
            .accessibilityLabel("Hub connection: \(statusTitle)")
            .accessibilityHint("Opens Hub connection controls")
        }
    }
}
