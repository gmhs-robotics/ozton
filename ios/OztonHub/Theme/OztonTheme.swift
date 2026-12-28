import SwiftUI

/// Matches the Ozton Design Contract v2.1 `#tokens` accent choices.
enum OztonAccent: String, CaseIterable, Identifiable, Sendable {
    case gold = "Gold"
    case classicCyan = "Cyan"
    case pushBackOrange = "PushBack"
    case highStakesLime = "HighStakes"

    var id: String { rawValue }

    var title: String {
        switch self {
        case .gold: "Gold"
        case .classicCyan: "Cyan"
        case .pushBackOrange: "Push Back"
        case .highStakesLime: "High Stakes"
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
            String(format: "%.3f m", meters)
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
            Text("Ozton")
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
