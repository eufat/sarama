// SPDX-License-Identifier: GPL-3.0-only
import Observation
import SwiftUI

enum Order: UInt8 { case none, getUp, rest, halt, cutPower, play, jog, jogEnd, setMid, setSign, setScale, approve }
enum Answer: UInt8 { case done, notNow, locked, bad }

/// The numbers of the trained movements, as in the robot's program.
enum Skill: UInt8 { case walk, trot, back, side, turn, balance, recover, wave, sit, lie, shake, bow, nod, look, legLift }

enum Phase: UInt8 { case limp, gettingUp, standing, driving, moving, lyingDown, resting }
enum Trouble: UInt8 { case none, fell, noSensor, late, notLevel, flat, noServoBoard, noLegs }
enum Battery { case fine, low, empty, noBalancePlug, missing, tooStrong }

struct Move: Identifiable {
    let skill: Skill, name: String, picture: String
    var id: UInt8 { skill.rawValue }
    static let all = [
        Move(skill: .sit, name: "Sit", picture: "sit"), Move(skill: .wave, name: "Wave", picture: "wave"),
        Move(skill: .shake, name: "Shake", picture: "shake"), Move(skill: .bow, name: "Bow", picture: "bow"),
        Move(skill: .nod, name: "Nod", picture: "nod"), Move(skill: .look, name: "Look", picture: "look"),
        Move(skill: .legLift, name: "Leg lift", picture: "legLift"),
    ]
}

/// The one robot this app talks to: a real one over Wi-Fi, or the practice robot inside the phone.
@MainActor @Observable
final class Robot {
    enum Mode: Equatable { case real, practice }

    // What the screens show. Set only when it changes, so the screens redraw only then.
    private(set) var mode = Mode.real
    private(set) var connected = false
    private(set) var phase = Phase.limp
    private(set) var trouble = Trouble.none
    private(set) var skill: Skill?
    private(set) var unlocked = true
    private(set) var approved: UInt16 = 0x0FFF
    private(set) var steering = true          // false: another phone has the wheel
    private(set) var wall = false
    private(set) var distance: Int?           // cm to what is ahead
    private(set) var sensorReady = false
    private(set) var simulated = false       // a robot in the physics simulation on a computer
    private(set) var charge: Int?             // percent, roughly: worked out from the voltage
    private(set) var volts = 0.0
    private(set) var camera = false          // the head board has a working camera
    private(set) var battery = Battery.fine
    private(set) var delay: Double?           // ms, there and back
    private(set) var lost = 0.0
    private(set) var signal = 0
    private(set) var stepTime = 0.0
    private(set) var late = 0
    private(set) var refusal: String?         // why the last order was not carried out

    var learned = UserDefaults.standard.object(forKey: "learned") as? Bool ?? true {
        didSet { UserDefaults.standard.set(learned, forKey: "learned"); link.ask { [learned] in $0.learned = learned } }
    }
    private(set) var host = Link.robot        // the app always looks for the real robot first
    var computer: String { UserDefaults.standard.string(forKey: "computer") ?? "" }     // the last one with a simulated robot

    var eye = Eye()
    @ObservationIgnored let link = Link()
    @ObservationIgnored weak var pads: PadsView?
    @ObservationIgnored private var practice: OpaquePointer?
    @ObservationIgnored private var practiceWish = SaramaWish(fwd: 0, left: 0, turn: 0, learned: false, driver: true, order: 0, orderNumber: 0, arg: 0, value: 0)
    @ObservationIgnored private var practiceStatus = SaramaStatus()
    @ObservationIgnored private var clock: Timer?
    @ObservationIgnored private var beat = 0
    @ObservationIgnored private var waiting: [(Order, UInt8, Int16, ((Answer) -> Void)?)] = []
    @ObservationIgnored private var underway: (number: UInt8, since: Date, then: ((Answer) -> Void)?)?
    @ObservationIgnored private var orderNumber = UInt8.random(in: 1...250)
    @ObservationIgnored private var refusalUntil = Date.distantPast
    @ObservationIgnored private var steered = Date.now

    private(set) var next: Skill?             // the move waiting for the robot to stand
    var ready: Bool { connected || mode == .practice }
    var up: Bool { phase == .standing || phase == .driving || phase == .moving }

    /// The settings of the servo being set up, as the robot has them.
    private(set) var servo = 0
    private(set) var sign = 1
    private(set) var mid = 1500
    private(set) var scale = 1000

    func start() {
        guard clock == nil else { return }
        clock = Timer.scheduledTimer(withTimeInterval: 0.02, repeats: true) { [weak self] _ in MainActor.assumeIsolated { self?.tick() } }
        RunLoop.main.add(clock!, forMode: .common)
        if mode == .real { link.ask { [learned] in $0.learned = learned }; link.open(host) }
    }
    func pause() {                                       // the app goes to the background: let go
        steer(forward: 0, left: 0, turn: 0)
        clock?.invalidate(); clock = nil
        link.close()
        eye.tend(nil)
        connected = false
    }
    func choose(_ m: Mode) {
        link.close()
        mode = m
        connected = false; delay = nil; waiting = []; underway = nil; distance = nil; wall = false; charge = nil; battery = .fine
        if m == .practice { practice = sarama_practice_new(); practiceWish.order = 0; tick() } else { link.open(host) }
    }
    func connect(to address: String) {
        host = address
        if address != Link.robot { UserDefaults.standard.set(address, forKey: "computer") }
        choose(.real)
    }

    /// From the thumbs, on every touch event. Goes straight to the radio.
    func steer(forward: Float, left: Float, turn: Float) {
        if mode == .practice { practiceWish.fwd = forward; practiceWish.left = left; practiceWish.turn = turn; return }
        link.ask(now: true) { $0.fwd = forward; $0.left = left; $0.turn = turn }
    }

    /// Orders go one after another; each is repeated in every packet until the robot says it is done.
    func order(_ o: Order, _ arg: UInt8 = 0, _ value: Int16 = 0, then: ((Answer) -> Void)? = nil) {
        if o == .cutPower { waiting = []; underway = nil }        // this one waits for nobody
        waiting.append((o, arg, value, then))
        nextOrder()
    }
    /// A move starts from standing. Whatever it is doing now is cut short first.
    func play(_ skill: Skill) {
        next = skill
        if phase == .moving { order(.halt) }
        steer(forward: 0, left: 0, turn: 0)
    }
    func halt() { next = nil; pads?.letGo(); steer(forward: 0, left: 0, turn: 0); order(.halt) }
    func getUp() {
        order(.getUp) { [weak self] a in
            guard let self, a != .done else { return }
            if trouble == .flat || trouble == .noServoBoard || trouble == .noLegs { return }        // the status line says it
            refuse(a == .locked ? "Check the servos first." : sensorReady ? "Put it flat on its belly and let go of it." : "The motion sensor is not ready. Leave the robot flat and still.")
        }
    }
    private func refuse(_ why: String) { refusal = why; refusalUntil = .now + 4 }

    private func nextOrder() {
        guard underway == nil, !waiting.isEmpty else { return }
        let (o, arg, value, then) = waiting.removeFirst()
        orderNumber &+= 1
        let n = orderNumber
        underway = (n, .now, then)
        let change: (inout SaramaWish) -> Void = { $0.order = o.rawValue; $0.orderNumber = n; $0.arg = arg; $0.value = value }
        if mode == .practice { change(&practiceWish) } else { link.ask(now: true, change) }
    }

    private func tick() {
        if mode == .practice, let practice { sarama_practice_step(practice, &practiceWish, &practiceStatus); link.pretend(practiceStatus) }
        beat += 1
        if beat % 10 == 0 { eye.tend(connected && camera ? host : nil) }
        let s = link.latest()
        if connected != (s != nil && mode == .real) { connected = s != nil && mode == .real }
        if refusal != nil, Date.now > refusalUntil { refusal = nil }
        guard let s else { steered = .now; if delay != nil { delay = nil }; if next != nil { next = nil }; return }
        if let u = underway {
            if s.orderNumber == u.number { underway = nil; u.then?(Answer(rawValue: s.answer) ?? .bad); nextOrder() }
            else if Date.now.timeIntervalSince(u.since) > 4 { underway = nil; u.then?(.notNow); nextOrder() }
        }
        set(\.phase, Phase(rawValue: s.state) ?? .limp)
        set(\.trouble, Trouble(rawValue: s.trouble) ?? .none)
        if let m = next, underway == nil {
            if phase == .standing { if m == .lie { order(.rest) } else { order(.play, m.rawValue) }; next = nil } else if !up { next = nil }
        }
        set(\.skill, Skill(rawValue: s.skill))
        set(\.unlocked, s.unlocked)
        set(\.approved, s.approved)
        // The robot waits 1.5 s before it obeys another phone, or this one after a new start.
        if s.isDriver { steered = .now }
        set(\.steering, Date.now.timeIntervalSince(steered) < 2.5)
        set(\.wall, s.wall)
        set(\.simulated, s.simulated)
        set(\.camera, s.camera)
        set(\.sensorReady, s.imu)
        set(\.servo, Int(s.servo)); set(\.sign, Int(s.sign)); set(\.mid, Int(s.mid)); set(\.scale, Int(s.scale))
        if beat % 10 == 0 { set(\.distance, s.range >= 0 && s.range < 1300 ? Int(s.range) / 10 : nil) }
        set(\.battery, s.tooStrong ? .tooStrong : s.empty ? .empty : s.low ? .low : s.noBattery && mode == .real ? .missing : s.noBalance ? .noBalancePlug : .fine)
        if beat % 50 == 1 { set(\.charge, s.charge < 0 ? nil : Int(s.charge)); set(\.volts, Double(s.volts)) }
        if beat % 50 == 0, mode == .real, let h = link.health() {
            delay = h.delay; lost = h.lost; signal = Int(s.signal); stepTime = Double(s.stepTime); late = Int(s.late)
        }
    }
    private func set<T: Equatable>(_ path: ReferenceWritableKeyPath<Robot, T>, _ v: T) { if self[keyPath: path] != v { self[keyPath: path] = v } }
}
