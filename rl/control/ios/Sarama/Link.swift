// SPDX-License-Identifier: GPL-3.0-only
import Foundation
import Network

/// The wire to the robot: small UDP packets, at least 60 a second, and one at once whenever a thumb moves.
/// Runs outside the main thread, so drawing never delays steering.
final class Link: @unchecked Sendable {
    private let queue = DispatchQueue(label: "sarama.link", qos: .userInteractive)
    private let lock = NSLock()
    private var connection: NWConnection?
    private var timer: DispatchSourceTimer?
    private var wish = SaramaWish(fwd: 0, left: 0, turn: 0, learned: true, driver: true, order: 0, orderNumber: 0, arg: 0, value: 0)
    private var number: UInt16 = .random(in: 0...UInt16.max)
    private var lastSent: UInt64 = 0, lastHeard: UInt64 = 0
    private var delays: [Double] = [], sent = 0, answered = 0
    private var lastStatus = SaramaStatus()
    private var hasStatus = false

    /// The address of the robot in its own Wi-Fi, always the same.
    static let robot = "192.168.4.1"

    func open(_ host: String) {
        close()
        let way = NWParameters.udp
        way.serviceClass = .interactiveVoice            // first in line in the Wi-Fi queue
        // The robot's Wi-Fi has no internet. Without this the phone may send the packets over mobile data.
        if host == Link.robot { way.requiredInterfaceType = .wifi }
        let c = NWConnection(host: .init(host), port: .init(rawValue: sarama_port())!, using: way)
        c.stateUpdateHandler = { [weak self, weak c] state in
            // Not joined yet, or joined a moment ago: ask for a new way there.
            if case .waiting = state { self?.queue.asyncAfter(deadline: .now() + 0.5) { c?.restart() } }
        }
        connection = c
        c.start(queue: queue)
        listen(c)
        let t = DispatchSource.makeTimerSource(flags: .strict, queue: queue)
        t.schedule(deadline: .now(), repeating: .microseconds(16_667), leeway: .microseconds(500))
        t.setEventHandler { [weak self] in self?.send(atLeast: 12) }
        t.resume()
        timer = t
    }

    func close() {
        timer?.cancel(); timer = nil
        connection?.cancel(); connection = nil
        lock.withLock { hasStatus = false; lastHeard = 0; delays = []; sent = 0; answered = 0 }
    }

    /// Changes the wish. `now` sends it without waiting for the clock.
    func ask(now: Bool = false, _ change: (inout SaramaWish) -> Void) {
        lock.withLock { change(&wish) }
        if now { send(atLeast: 4) }
    }

    /// The newest word from the robot; nil when it has been silent for a second.
    func latest() -> SaramaStatus? {
        lock.withLock { hasStatus && Self.now() - lastHeard < 1_000_000_000 ? lastStatus : nil }
    }

    /// The practice robot speaks through here too, so that the picture has one source.
    func pretend(_ s: SaramaStatus) { lock.withLock { lastStatus = s; hasStatus = true; lastHeard = Self.now() } }

    /// The middle delay there and back in ms, and the share of packets without an answer.
    func health() -> (delay: Double, lost: Double)? {
        lock.withLock {
            guard delays.count > 10 else { return nil }
            defer { sent = 0; answered = 0 }
            return (delays.sorted()[delays.count / 2], sent > 20 ? max(0, 1 - Double(answered) / Double(sent)) : 0)
        }
    }

    private static func now() -> UInt64 { DispatchTime.now().uptimeNanoseconds }

    private func send(atLeast ms: UInt64) {
        var bytes = [UInt8](repeating: 0, count: 32)
        let n: Int32? = lock.withLock {
            let t = Self.now()
            guard let c = connection, c.state == .ready, t - lastSent >= ms * 1_000_000 else { return nil }
            lastSent = t
            number &+= 1
            sent += 1
            return sarama_pack(&wish, number, UInt32(truncatingIfNeeded: t / 100_000), &bytes)
        }
        guard let n else { return }
        connection?.send(content: Data(bytes.prefix(Int(n))), completion: .idempotent)
    }

    private func listen(_ c: NWConnection) {
        c.receiveMessage { [weak self, weak c] data, _, _, error in
            guard let self, let c else { return }
            if let data { self.take(data) }
            if error == nil { self.listen(c) } else { self.queue.asyncAfter(deadline: .now() + 0.2) { [weak c] in if let c, c.state != .cancelled { self.listen(c) } } }
        }
    }

    private func take(_ data: Data) {
        var s = SaramaStatus()
        guard data.withUnsafeBytes({ sarama_unpack($0.bindMemory(to: UInt8.self).baseAddress, Int32(data.count), &s) }) else { return }
        lock.withLock {
            let t = Self.now()
            let trip = Double(UInt32(truncatingIfNeeded: t / 100_000) &- s.clock) / 10
            // A straggler from before the newest one: count it, but do not go back in time.
            answered += 1
            if trip < 2000 { delays.append(trip); if delays.count > 90 { delays.removeFirst() } }
            if hasStatus, Int32(bitPattern: s.clock &- lastStatus.clock) < 0 { return }
            lastStatus = s
            hasStatus = true
            lastHeard = t
        }
    }
}
