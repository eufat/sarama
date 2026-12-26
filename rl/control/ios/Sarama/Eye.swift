// SPDX-License-Identifier: GPL-3.0-only
import Network
import Observation
import SwiftUI

/// What the robot's camera sees: one JPEG after the other from its head board, about 15 a second. It
/// has a line of its own and waits for the steering, never the other way round.
@MainActor @Observable
final class Eye {
    private(set) var picture: UIImage?           // nil: nothing in the last two seconds
    var wanted = UserDefaults.standard.object(forKey: "camera") as? Bool ?? true { didSet { UserDefaults.standard.set(wanted, forKey: "camera") } }
    var upsideDown = UserDefaults.standard.bool(forKey: "upsideDown") { didSet { UserDefaults.standard.set(upsideDown, forKey: "upsideDown") } }
    var large = false                             // the camera fills the screen and the robot takes the small window

    @ObservationIgnored private var line: Line?
    @ObservationIgnored private var last = Date.distantPast
    @ObservationIgnored private var opened = Date.distantPast

    /// Called about five times a second. `host`: where the robot is, nil when there is no camera to look through.
    func tend(_ host: String?) {
        guard let host, wanted else { if line != nil { line?.close(); line = nil }; if picture != nil { picture = nil }; if large { large = false }; return }
        if picture != nil, Date.now.timeIntervalSince(last) > 2 { picture = nil }
        // A camera that has fallen silent: hang up and call again.
        if line == nil || Date.now.timeIntervalSince(max(last, opened)) > 3 {
            line?.close()
            opened = .now
            line = Line(host) { [weak self] p in Task { @MainActor in self?.take(p) } }
        }
    }
    private func take(_ p: UIImage) { if line != nil { picture = p; last = .now } }

    /// One call to http://robot:81/stream. Plain TCP, so that it stays on the robot's Wi-Fi, which has no internet.
    private final class Line: @unchecked Sendable {
        private let queue = DispatchQueue(label: "sarama.eye", qos: .userInitiated), connection: NWConnection, show: (UIImage) -> Void
        private var raw = Data(), body = Data(), begun = false

        init(_ host: String, show: @escaping (UIImage) -> Void) {
            self.show = show
            let way = NWParameters.tcp
            way.serviceClass = .responsiveData
            if host == Link.robot { way.requiredInterfaceType = .wifi }
            connection = NWConnection(host: .init(host), port: 81, using: way)
            connection.start(queue: queue)
            connection.send(content: Data("GET /stream HTTP/1.1\r\nHost: \(host)\r\n\r\n".utf8), completion: .idempotent)
            read()
        }
        func close() { connection.cancel() }

        private func read() {
            connection.receive(minimumIncompleteLength: 1, maximumLength: 1 << 16) { [weak self] data, _, end, error in
                guard let self else { return }
                if let data { self.raw.append(data); self.unwrap() }
                if !end, error == nil { self.read() }
            }
        }
        private static let gap = Data("\r\n\r\n".utf8), line = Data("\r\n".utf8)
        /// Takes off HTTP's own packing (sizes in hexadecimal, each on a line of its own), then the pictures' headers.
        private func unwrap() {
            if !begun {
                guard let r = raw.range(of: Self.gap) else { return }
                raw = Data(raw[r.upperBound...]); begun = true
            }
            while let r = raw.range(of: Self.line), let n = Int(String(decoding: raw[..<r.lowerBound], as: UTF8.self), radix: 16) {
                guard n > 0, raw.endIndex - r.upperBound >= n + 2 else { break }
                body.append(raw[r.upperBound..<r.upperBound + n])
                raw = Data(raw[(r.upperBound + n + 2)...])
            }
            var newest: Data?
            while let r = body.range(of: Self.gap) {
                let head = String(decoding: body[..<r.lowerBound], as: UTF8.self)
                guard let at = head.range(of: "Content-Length: "), let n = Int(head[at.upperBound...].prefix { $0.isNumber }), n < 1 << 20 else { connection.cancel(); return }
                guard body.endIndex - r.upperBound >= n else { break }
                newest = Data(body[r.upperBound..<r.upperBound + n])
                body = Data(body[(r.upperBound + n)...])
            }
            // When the phone is behind, only the newest picture counts.
            if let newest, let p = UIImage(data: newest)?.preparingForDisplay() { show(p) }
        }
    }
}

/// The camera's picture: all of it, or filling a small window.
struct EyeView: View {
    let eye: Eye
    var whole = true
    var body: some View {
        Color.black.overlay {
            if let p = eye.picture { Image(uiImage: p).resizable().aspectRatio(contentMode: whole ? .fit : .fill).rotationEffect(.degrees(eye.upsideDown ? 180 : 0)) }
            else { Text("Waiting for the camera").font(Look.small).foregroundStyle(.white) }
        }
        .clipped()
        .accessibilityElement().accessibilityLabel("Camera picture")
    }
}

/// The small window: the camera, or the 3D robot while the camera fills the screen. A tap swaps them.
struct Window: View {
    let eye: Eye, stage: Stage
    var body: some View {
        Button { eye.large.toggle() } label: {
            Group { if eye.large { StageView(stage: stage) } else { EyeView(eye: eye, whole: false) } }
                .frame(width: 128, height: 96)  // the thumb below it needs its room, also on the smallest iPhone
                .clipShape(RoundedRectangle(cornerRadius: 12))
                .contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .accessibilityLabel(eye.large ? "Show the robot large" : "Show the camera large")
    }
}

/// The colour of words that lie straight on the picture behind them.
private struct OnPicture: EnvironmentKey { static let defaultValue = false }
extension EnvironmentValues { var onPicture: Bool { get { self[OnPicture.self] } set { self[OnPicture.self] = newValue } } }
struct Words: ViewModifier {
    @Environment(\.onPicture) private var onPicture
    var alarm = false
    func body(content: Content) -> some View {
        content.foregroundStyle(alarm ? (onPicture ? Color(red: 1, green: 0.62, blue: 0.55) : Look.warning) : onPicture ? .white : Look.ink)
            .shadow(color: .black.opacity(onPicture ? 0.7 : 0), radius: 3)
    }
}
extension View { func words(alarm: Bool = false) -> some View { modifier(Words(alarm: alarm)) } }
