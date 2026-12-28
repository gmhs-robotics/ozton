import SwiftUI

enum OztonTheme: String, CaseIterable, Identifiable {
    case ozton = "Ozton"
    case catppuccin = "Catppuccin"

    var id: Self { self }

    func palette(for scheme: ColorScheme, accent: OztonAccent, dark: CatppuccinDark) -> OztonPalette {
        let light = scheme == .light
        switch self {
        case .ozton:
            var palette: OztonPalette = light ? .light : .dark
            palette.accent = OztonPalette.tint(accent, light: light)
            return palette
        case .catppuccin:
            return light ? .latte : dark.palette
        }
    }
}

enum CatppuccinDark: String, CaseIterable, Identifiable {
    case frappe = "Frappé"
    case macchiato = "Macchiato"
    case mocha = "Mocha"

    var id: Self { self }

    var palette: OztonPalette {
        switch self {
        case .frappe: .frappe
        case .macchiato: .macchiato
        case .mocha: .mocha
        }
    }
}

struct OztonPalette: Sendable {
    let bg: Color
    let panel: Color
    let raised: Color
    let border: Color
    let outline: Color
    let text: Color
    let muted: Color
    let dim: Color
    let green: Color
    let danger: Color
    let onAction: Color
    var accent: Color
}

extension EnvironmentValues {
    @Entry var oztonPalette: OztonPalette = .dark
    @Entry var oztonUnits: OztonUnits = .inches
}

/// Native grouped rows keep their system navigation, accessibility and editing behavior.
struct OztonList<Content: View>: View {
    @Environment(\.oztonPalette) private var palette
    @ViewBuilder let content: Content

    var body: some View {
        List {
            content.listRowBackground(palette.panel)
        }
        .scrollContentBackground(.hidden)
        .background(palette.bg)
        .tint(palette.accent)
    }
}
