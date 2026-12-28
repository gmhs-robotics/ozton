// Generated from hub/ozton-hub/themes by cargo xtask themes.
import SwiftUI

extension OztonPalette {
    static let dark = OztonPalette(
        bg: Color(hex: 0x121317),
        panel: Color(hex: 0x1B1D22),
        raised: Color(hex: 0x22242A),
        border: Color(hex: 0x3A3C43),
        outline: Color(hex: 0x848894),
        text: Color(hex: 0xECECEE),
        muted: Color(hex: 0xB7BAC4),
        dim: Color(hex: 0x8B8D95),
        green: Color(hex: 0x4FBF62),
        danger: Color(hex: 0xFF969A),
        onAction: Color(hex: 0x121317),
        accent: Color(hex: 0xF5C518)
    )

    static let light = OztonPalette(
        bg: Color(hex: 0xF3F5F8),
        panel: Color(hex: 0xFFFFFF),
        raised: Color(hex: 0xF2F4F8),
        border: Color(hex: 0xD8DEE7),
        outline: Color(hex: 0x778090),
        text: Color(hex: 0x161920),
        muted: Color(hex: 0x404756),
        dim: Color(hex: 0x576070),
        green: Color(hex: 0x1B7A3B),
        danger: Color(hex: 0xC2232D),
        onAction: Color(hex: 0xFFFFFF),
        accent: Color(hex: 0x9A6700)
    )

    static let latte = OztonPalette(
        bg: Color(hex: 0xEFF1F5),
        panel: Color(hex: 0xE6E9EF),
        raised: Color(hex: 0xF5F6FA),
        border: Color(hex: 0xBCC0CC),
        outline: Color(hex: 0x7C7F93),
        text: Color(hex: 0x4C4F69),
        muted: Color(hex: 0x5C5F77),
        dim: Color(hex: 0x5C5F77),
        green: Color(hex: 0x2C7A1F),
        danger: Color(hex: 0xD20F39),
        onAction: Color(hex: 0xFFFFFF),
        accent: Color(hex: 0x8839EF)
    )

    static let frappe = OztonPalette(
        bg: Color(hex: 0x292C3C),
        panel: Color(hex: 0x303446),
        raised: Color(hex: 0x414559),
        border: Color(hex: 0x51576D),
        outline: Color(hex: 0x838BA7),
        text: Color(hex: 0xC6D0F5),
        muted: Color(hex: 0xB5BFE2),
        dim: Color(hex: 0xA5ADCE),
        green: Color(hex: 0xA6D189),
        danger: Color(hex: 0xE78284),
        onAction: Color(hex: 0x232634),
        accent: Color(hex: 0xCA9EE6)
    )

    static let macchiato = OztonPalette(
        bg: Color(hex: 0x1E2030),
        panel: Color(hex: 0x24273A),
        raised: Color(hex: 0x363A4F),
        border: Color(hex: 0x494D64),
        outline: Color(hex: 0x6E738D),
        text: Color(hex: 0xCAD3F5),
        muted: Color(hex: 0xB8C0E0),
        dim: Color(hex: 0xA5ADCB),
        green: Color(hex: 0xA6DA95),
        danger: Color(hex: 0xED8796),
        onAction: Color(hex: 0x181926),
        accent: Color(hex: 0xC6A0F6)
    )

    static let mocha = OztonPalette(
        bg: Color(hex: 0x181825),
        panel: Color(hex: 0x1E1E2E),
        raised: Color(hex: 0x313244),
        border: Color(hex: 0x45475A),
        outline: Color(hex: 0x6C7086),
        text: Color(hex: 0xCDD6F4),
        muted: Color(hex: 0xBAC2DE),
        dim: Color(hex: 0xA6ADC8),
        green: Color(hex: 0xA6E3A1),
        danger: Color(hex: 0xF38BA8),
        onAction: Color(hex: 0x11111B),
        accent: Color(hex: 0xCBA6F7)
    )

    static func tint(_ accent: OztonAccent, light: Bool) -> Color {
        switch accent {
        case .gold: light ? Color(hex: 0x9A6700) : Color(hex: 0xF5C518)
        case .classicCyan: light ? Color(hex: 0x0A708A) : Color(hex: 0x53CCE9)
        case .pushBackOrange: light ? Color(hex: 0xB35008) : Color(hex: 0xF39A3B)
        case .highStakesLime: light ? Color(hex: 0x4B6E06) : Color(hex: 0xBFF03C)
        }
    }
}
