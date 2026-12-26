// SPDX-License-Identifier: GPL-3.0-only
import SwiftUI

/// Grey floor, dark ink, and one accent, the yellow of the printed parts, for what is in use.
/// Red only when something is in the way or wrong.
enum Look {
    static let floor = Color(red: 0.871, green: 0.878, blue: 0.882)
    static let ink = Color(red: 0.086, green: 0.094, blue: 0.106)
    static let accent = Color(red: 1.0, green: 0.725, blue: 0.071)
    static let warning = Color(red: 0.80, green: 0.16, blue: 0.10)

    static let title = Font.system(size: 28, weight: .semibold)
    static let text = Font.system(size: 16)
    static let label = Font.system(size: 15, weight: .medium)
    static let small = Font.system(size: 13)
}

/// The one thing to do next.
struct Main: ButtonStyle {
    func makeBody(configuration: Configuration) -> some View {
        configuration.label.font(Look.label).foregroundStyle(.white)
            .padding(.horizontal, 24).frame(minHeight: 46)
            .background(Look.ink.opacity(configuration.isPressed ? 0.7 : 1), in: Capsule())
            .contentShape(Capsule())
    }
}
private struct QuietFill: EnvironmentKey { static let defaultValue = Color.white.opacity(0.55) }
extension EnvironmentValues { var quietFill: Color { get { self[QuietFill.self] } set { self[QuietFill.self] = newValue } } }

/// Everything else.
struct Quiet: ButtonStyle {
    @Environment(\.quietFill) private var fill
    func makeBody(configuration: Configuration) -> some View {
        configuration.label.font(Look.label).foregroundStyle(Look.ink)
            .padding(.horizontal, 20).frame(minHeight: 46)
            .background(fill, in: Capsule()).opacity(configuration.isPressed ? 0.6 : 1)
            .contentShape(Capsule())
    }
}
