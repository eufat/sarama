// SPDX-License-Identifier: GPL-3.0-only
import SwiftUI

/// Checks the twelve servos one at a time. The picture shows what each should do; the person looks
/// at the real leg and says whether it does. Only after all twelve does the robot stand up.
struct Servos: View {
    let robot: Robot, stage: Stage
    let close: () -> Void
    @State private var servo = 0
    @State private var step = 0
    @State private var away = false
    @State private var measured = 20

    private let legs = ["Front left", "Front right", "Rear left", "Rear right"], parts = ["Shoulder", "Thigh", "Shin"]
    /// The shoulder may move only 6 degrees inward.
    private var swing: Int { servo % 3 == 0 ? 16 : 20 }

    /// The printed gauge of the clip-on robot shows the middle to half a degree.
    private var gauge: String {
        ["With the gauge: a bank card just fits between the short tip and the thigh.",
         "With the gauge: the short tip points at the dimple in the thigh.",
         "With the gauge: the long tip points at the dimple in the foot."][servo % 3]
    }

    var body: some View {
        HStack(alignment: .top, spacing: 0) {
            VStack(alignment: .leading, spacing: 12) {
                Button(action: close) { Image(systemName: "xmark").font(.system(size: 17, weight: .semibold)).frame(width: 44, height: 44, alignment: .leading).contentShape(Rectangle()) }
                    .buttonStyle(.plain).accessibilityLabel("Close")
                Spacer()
                dots
            }
            Spacer()
            card
        }
        .padding(.horizontal, 16).padding(.vertical, 14)
        .onAppear { choose((0..<12).first { !checked($0) } ?? 0) }
        .onDisappear { robot.order(.jogEnd); stage.highlight(nil) }
        // The robot lets go of a servo after 8 seconds without word, so keep saying it.
        .task(id: "\(servo) \(step)") { while !Task.isCancelled { try? await Task.sleep(for: .seconds(4)); if !Task.isCancelled { hold() } } }
    }

    /// One dot per servo, in legs of three: full when checked, yellow for this one.
    private var dots: some View {
        HStack(spacing: 14) {
            ForEach(0..<4) { leg in
                HStack(spacing: 6) {
                    ForEach(0..<3) { k in
                        let i = leg * 3 + k
                        Circle().fill(i == servo ? Look.accent : checked(i) ? Look.ink : .clear)
                            .overlay(Circle().stroke(Look.ink.opacity(i == servo ? 0 : 0.5), lineWidth: 1)).frame(width: 9, height: 9)
                    }
                }
            }
        }
        .accessibilityElement().accessibilityLabel("\((0..<12).filter(checked).count) of 12 servos checked")
    }

    private var card: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack(spacing: 0) {
                Text(Stage.channels ? "\(servo + 1) of 12: channel \(servo), plug J\(10 + servo)" : "Servo \(servo + 1) of 12, plug J\(10 + servo)").font(Look.small)
                Spacer()
                arrow("chevron.left", "Servo before", servo - 1)
                arrow("chevron.right", "Next servo", servo + 1)
            }
            .frame(height: 24)
            Text("\(legs[servo / 3]) \(parts[servo % 3].lowercased())").font(.system(size: 21, weight: .semibold))
            switch step {
            case 0:
                Text("Hold the robot up. Does this part point the way you see here?").font(Look.text).fixedSize(horizontal: false, vertical: true)
                stepper("Pulse", "\(robot.mid) µs", less: { nudge(-5) }, more: { nudge(5) })
                if Stage.channels { Text(gauge).font(Look.small).fixedSize(horizontal: false, vertical: true) }
                Text("Far off? Switch off and refit the arm one tooth over.").font(Look.small).fixedSize(horizontal: false, vertical: true)
                Spacer(minLength: 0)
                Button("Yes") { step = 1; away = false }.buttonStyle(Main())
            case 1:
                Text("Tap Move. Does it go the same way as here?").font(Look.text).fixedSize(horizontal: false, vertical: true)
                Button(away ? "Move back" : "Move") { away.toggle(); hold() }.buttonStyle(Quiet())
                Spacer(minLength: 0)
                HStack(spacing: 8) {
                    Button("Yes") { step = 2; away = false; measured = swing; hold() }.buttonStyle(Main())
                    Button("No, turn it round") { robot.order(.setSign, UInt8(servo), Int16(-robot.sign)); hold() }.buttonStyle(Quiet())
                }
            default:
                Text("Tap Swing and measure the angle from end to end. It should be \(swing)°.").font(Look.text).fixedSize(horizontal: false, vertical: true)
                Button("Swing") { away.toggle(); hold() }.buttonStyle(Quiet()).padding(.bottom, -2)
                stepper("Measured angle", "\(measured)°", less: { measured = max(measured - 1, swing - 6) }, more: { measured = min(measured + 1, swing + 6) })
                Spacer(minLength: 0)
                Button("Save") { finish() }.buttonStyle(Main())
            }
        }
        .padding(16)
        .frame(width: 320, alignment: .leading).frame(maxHeight: .infinity)
        .background(.white.opacity(0.94), in: RoundedRectangle(cornerRadius: 22))
        .environment(\.quietFill, Look.floor)
    }
    private func arrow(_ picture: String, _ name: String, _ to: Int) -> some View {
        Button { choose((to + 12) % 12) } label: { Image(systemName: picture).font(.system(size: 14, weight: .semibold)).frame(width: 40, height: 40).contentShape(Rectangle()) }
            .buttonStyle(.plain).accessibilityLabel(name)
    }
    private func stepper(_ name: String, _ value: String, less: @escaping () -> Void, more: @escaping () -> Void) -> some View {
        HStack(spacing: 6) {
            Button("−", action: less).buttonStyle(Quiet()).accessibilityLabel("\(name) less")
            Text(value).font(Look.text.weight(.medium)).monospacedDigit().frame(width: 84)
            Button("+", action: more).buttonStyle(Quiet()).accessibilityLabel("\(name) more")
        }
    }

    private func checked(_ i: Int) -> Bool { robot.approved >> UInt16(i) & 1 == 1 }
    private func choose(_ i: Int) {
        servo = i; step = 0; away = false
        stage.view = .servo(i)
        stage.highlight(i)
        hold()
    }
    /// Sends the servo where this step wants it.
    private func hold() {
        let far: Int16 = switch step { case 0: 0; case 1: away ? 50 : 0; default: away ? 100 : servo % 3 == 0 ? -60 : -100 }
        robot.order(.jog, UInt8(servo), far)
    }
    private func nudge(_ d: Int) { robot.order(.setMid, UInt8(servo), Int16(robot.mid + d)); hold() }
    private func finish() {
        if measured != swing { robot.order(.setScale, UInt8(servo), Int16(min(max(robot.scale * swing / measured, 700), 1300))) }
        robot.order(.approve, UInt8(servo), 1) { _ in
            robot.order(.jogEnd)
            if let next = (0..<12).first(where: { !checked($0) && $0 != servo }) { choose(next) } else { close() }
        }
    }
}
