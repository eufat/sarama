// SPDX-License-Identifier: GPL-3.0-only
import SceneKit
import SwiftUI

struct Root: View {
    @State var robot: Robot
    @State var stage: Stage
    @State private var details = false
    @State private var settingUp = false
    @State private var choosing = false
    @State private var pictures: [UInt8: UIImage] = [:]
    @Environment(\.scenePhase) private var scenePhase

    private var servos: Bool { robot.ready && settingUp }

    var body: some View {
        ZStack {
            if robot.eye.large, robot.ready, !servos { EyeView(eye: robot.eye).ignoresSafeArea() } else { StageView(stage: stage).ignoresSafeArea() }
            if !robot.ready {
                Connect(robot: robot)
            } else if servos {
                Servos(robot: robot, stage: stage) { settingUp = false }
            } else {
                Drive(robot: robot, stage: stage, pictures: pictures, details: $details, choosing: $choosing) { settingUp = true }
            }
        }
        .foregroundStyle(Look.ink)
        .tint(Look.ink)
        .preferredColorScheme(.light)
        .sheet(isPresented: $details) { Details(robot: robot) { settingUp = true } }
        .persistentSystemOverlays(.hidden)
        .defersSystemGestures(on: .all)
        .statusBarHidden()
        .onAppear {
            let link = robot.link
            stage.source = { link.latest() }
            aim()
            robot.start()
            UIApplication.shared.isIdleTimerDisabled = true
            Task.detached(priority: .utility) { let p = Pictures.make(); await MainActor.run { pictures = p } }
        }
        .onChange(of: scenePhase) { _, now in if now == .active { robot.start() } else if now == .background { robot.pause() } }
        .onChange(of: robot.phase) { aim() }
        .onChange(of: robot.ready) { aim() }
        .onChange(of: servos) { aim() }
        .onChange(of: choosing) { stage.raised = choosing && robot.up }
        .onChange(of: robot.up) { if !robot.up { choosing = false } }
    }
    private func aim() {
        if servos { return }
        stage.highlight(nil)
        stage.view = !robot.ready ? .welcome : robot.phase == .limp || robot.phase == .resting ? .lying : .drive
    }
}

/// Small pictures of the moves, taken from the robot's own poses.
enum Pictures {
    static func make(size: CGFloat = 168) -> [UInt8: UIImage] {
        guard let device = MTLCreateSystemDefaultDevice() else { return [:] }
        let stage = Stage()
        stage.onlyRobot()
        let eye = SCNNode()
        eye.camera = SCNCamera()
        eye.camera!.fieldOfView = 19; eye.camera!.zNear = 20; eye.camera!.zFar = 5000
        stage.camera.parent!.addChildNode(eye)
        let r = SCNRenderer(device: device)
        r.scene = stage.scene; r.pointOfView = eye
        var home = [Float](repeating: 0, count: 12)
        sarama_home(&home)
        var out: [UInt8: UIImage] = [:]
        for skill in Move.all.map(\.skill) + [.lie] {
            // The moment that says most: the paw at its highest, the nose at its highest, or else the
            // pose furthest from standing.
            let n = Int(sarama_frames(Int32(skill.rawValue)))
            var best: Float = -.infinity, pose = home
            for f in stride(from: 0, to: n, by: 4) {
                var a = [Float](repeating: 0, count: 12)
                sarama_pose(Int32(skill.rawValue), Int32(f), &a)
                var d = zip(a, home).map { ($0 - $1) * ($0 - $1) }.reduce(0, +)
                if skill == .wave || skill == .shake { d = max(abs(a[1] - a[4]), abs(a[2] - a[5])) }
                if skill == .nod { var r: Float = 0, p: Float = 0; sarama_lean(&a, &r, &p); d = -p }
                if d > best { best = d; pose = a }
            }
            if skill == .lie { sarama_folded(&pose) }
            var roll: Float = 0, pitch: Float = 0
            sarama_lean(&pose, &roll, &pitch)
            stage.freeze(pose, roll: roll, pitch: pitch)
            eye.simdPosition = Stage.k * [430, 760, 190]
            Stage.face(eye, Stage.k * [4, 0, 64])
            out[skill.rawValue] = r.snapshot(atTime: 0, with: CGSize(width: size, height: size), antialiasingMode: .multisampling4X)
        }
        return out
    }
}

// MARK: - Connect

struct Connect: View {
    let robot: Robot
    @State private var copied = false
    var body: some View {
        HStack {
            VStack(alignment: .leading, spacing: 18) {
                Text("Connect to Sarama").font(Look.title)
                VStack(alignment: .leading, spacing: 9) {
                    Text("Switch the robot on.")
                    Text("In Settings, join the Wi-Fi “Sarama”.\nPassword: first-step")
                    Text("Come back here.")
                }
                .font(Look.text).lineSpacing(3)
                HStack(spacing: 8) {
                    Button(copied ? "Copied" : "Copy password") { UIPasteboard.general.string = "first-step"; copied = true }.buttonStyle(Main())
                    Button("Practise without it") { robot.choose(.practice) }.buttonStyle(Quiet())
                }
            }
            Spacer(minLength: 0)
        }
        .padding(.horizontal, 24).padding(.vertical, 16)
    }
}

// MARK: - Drive

struct Drive: View {
    let robot: Robot, stage: Stage, pictures: [UInt8: UIImage]
    @Binding var details: Bool
    @Binding var choosing: Bool
    let setUp: () -> Void
    @State private var driving = false

    var body: some View {
        ZStack {
            Pads(robot: robot, enabled: robot.up && robot.steering, waiting: !choosing, driving: $driving).ignoresSafeArea()
            VStack(spacing: 14) {
                HStack(alignment: .firstTextBaseline, spacing: 16) {
                    Status(robot: robot)
                    Spacer()
                    Readings(robot: robot)
                    Button { details = true } label: { Image(systemName: "ellipsis").font(.system(size: 18, weight: .semibold)).words().frame(width: 44, height: 44).contentShape(Rectangle()) }
                        .buttonStyle(.plain).accessibilityLabel("Settings")
                }
                HStack(alignment: .top) {
                    if robot.camera, robot.eye.wanted { Window(eye: robot.eye, stage: stage) }
                    Spacer()
                    StopButton(robot: robot)
                }
                Spacer(minLength: 0)
            }
            .overlay(alignment: .bottom) { bottom }
            .padding(.horizontal, 16).padding(.top, 8).padding(.bottom, 14)
        }
        .environment(\.onPicture, robot.eye.large)
        .animation(.easeOut(duration: 0.16), value: driving)
        .animation(.easeOut(duration: 0.16), value: choosing)
        .onChange(of: driving) { _, now in if now { choosing = false } }
        .sensoryFeedback(.warning, trigger: robot.wall) { _, now in now }
        .sensoryFeedback(.error, trigger: robot.trouble) { _, now in now != .none }
    }

    @ViewBuilder private var bottom: some View {
        if robot.phase == .limp || robot.phase == .resting {
            if robot.unlocked { Button("Get up") { robot.getUp() }.buttonStyle(Main()) }
            else { Button("Check the servos") { setUp() }.buttonStyle(Main()) }
        } else if robot.up, robot.steering, !driving {
            if choosing { Moves(robot: robot, pictures: pictures) { choosing = false } }
            else { Button("Moves") { choosing = true }.buttonStyle(Quiet()) }
        }
    }
}

/// What the robot is doing. A second line only when there is something to know.
struct Status: View {
    let robot: Robot
    var body: some View {
        VStack(alignment: .leading, spacing: 3) {
            Text(title).font(Look.label).words()
            if let note { Text(note).font(Look.small).words(alarm: alarm).frame(maxWidth: 300, alignment: .leading) }
        }
        .accessibilityElement(children: .combine)
    }
    private var title: String {
        switch robot.phase {
        case .limp, .resting: "Lying, servos off"
        case .gettingUp: "Getting up"
        case .standing: "Standing"
        case .lyingDown: "Lying down"
        case .moving: Move.all.first { $0.skill == robot.skill }?.name ?? "Moving"
        case .driving:
            switch robot.skill { case .walk: "Walking"; case .trot: "Trotting"; case .back: "Walking back"; case .side: "Stepping sideways"; case .turn: "Turning"; default: "Driving" }
        }
    }
    private var alarm: Bool { robot.wall || [.low, .empty, .tooStrong].contains(robot.battery) || !robot.up && robot.trouble != .none }
    private var note: String? {
        if robot.battery == .tooStrong { return "This battery is too strong for the servos. Switch the robot off now." }
        if let r = robot.refusal { return r }
        if !robot.steering { return "Another phone is steering. You can watch." }
        if !robot.up {
            switch robot.trouble {
            case .fell: return "It fell over. Put it on its belly, then tap Get up."
            case .noSensor: return "The motion sensor does not answer, so the servos are off."
            case .late: return "A step came too late, so the servos are off."
            case .notLevel: return "Put it flat on its belly."
            case .flat: return robot.battery == .missing ? "The servos have no battery. Connect it and switch the robot on." : "The battery is empty. Switch the robot off and charge it."
            case .noServoBoard: return "The servo board (PCA9685) does not answer. Check its four wires."
            case .noLegs: return "The head board gets nothing from the legs board. Check the two wires between them and the ground."
            case .none: return robot.unlocked ? nil : "Before it can stand up, check its \(12 - robot.approved.nonzeroBitCount) servos."
            }
        }
        if robot.wall { return "Something ahead. Turn or go back." }
        if robot.battery == .low || robot.battery == .empty { return "Battery low. Let it lie down and charge it." }
        if robot.battery == .noBalancePlug { return "The small white battery plug is not in. The robot cannot watch each cell." }
        return nil
    }
}

/// The few numbers worth a look while driving: free way ahead, battery, delay.
struct Readings: View {
    let robot: Robot
    var body: some View {
        HStack(spacing: 16) {
            if let d = robot.distance {
                Text("\(d) cm").words(alarm: robot.wall).accessibilityLabel("\(d) centimetres free ahead")
            }
            if let c = robot.charge {
                HStack(spacing: 5) {
                    Text("\(c) %")
                    Image(systemName: "battery.\(c < 13 ? 0 : c < 38 ? 25 : c < 63 ? 50 : c < 88 ? 75 : 100)percent").font(.system(size: 17))
                }
                .words(alarm: robot.battery == .low || robot.battery == .empty)
                .accessibilityElement().accessibilityLabel("Battery \(c) percent")
            }
            if robot.mode == .practice { Text("Practice").words() }
            else if robot.simulated { Text("Simulated").words() }     // its delay says nothing about the real one; Settings shows it
            else if let d = robot.delay { Text(d < 1 ? "<1 ms" : "\(Int(d.rounded())) ms").words(alarm: d >= 100).accessibilityLabel("Delay \(Int(d.rounded())) milliseconds") }
        }
        .font(Look.label).monospacedDigit()
    }
}

/// Stops on touch, not on release. Held for a second it also switches the servos off.
struct StopButton: View {
    let robot: Robot
    @Environment(\.onPicture) private var onPicture
    @State private var held = false
    @State private var cut: Task<Void, Never>?
    var body: some View {
        ZStack {
            Circle().fill(Look.ink).frame(width: 60, height: 60)
            RoundedRectangle(cornerRadius: 3).fill(.white).frame(width: 18, height: 18)
            Circle().stroke((onPicture ? Color.white : Look.ink).opacity(onPicture ? 0.6 : 0.25), lineWidth: 2).frame(width: 70, height: 70)
            Circle().trim(from: 0, to: held ? 1 : 0).stroke(Look.warning, lineWidth: 4).rotationEffect(.degrees(-90)).frame(width: 70, height: 70)
                .animation(held ? .linear(duration: 1) : .easeOut(duration: 0.1), value: held)
        }
        .frame(width: 76, height: 76)
        .overlay(alignment: .leading) {
            if held { Text("Keep holding: servos off").font(Look.small).words().fixedSize().offset(x: -160) }
        }
        .contentShape(Rectangle())
        .gesture(DragGesture(minimumDistance: 0).onChanged { _ in press() }.onEnded { _ in release() })
        .sensoryFeedback(.impact(weight: .heavy), trigger: held) { _, now in now }
        .accessibilityElement().accessibilityLabel("Stop").accessibilityAddTraits(.isButton)
        .accessibilityAction { halt() }
        .accessibilityAction(named: "Servos off") { robot.order(.cutPower) }
    }
    private func press() {
        guard !held else { return }
        held = true
        halt()
        cut = Task { try? await Task.sleep(for: .seconds(1)); if !Task.isCancelled { robot.order(.cutPower) } }
    }
    private func release() { held = false; cut?.cancel() }
    private func halt() { robot.halt() }
}

struct Moves: View {
    let robot: Robot, pictures: [UInt8: UIImage], close: () -> Void
    var body: some View {
        HStack(spacing: 0) {
            ForEach(Move.all) { m in tile(m.name, m.skill) }
            tile("Lie down", .lie)
            Button(action: close) { Image(systemName: "xmark").font(.system(size: 15, weight: .semibold)).frame(width: 44, height: 72).contentShape(Rectangle()) }
                .buttonStyle(.plain).accessibilityLabel("Close")
        }
        .padding(.leading, 10).padding(.vertical, 6)
        .background(.white.opacity(0.7), in: RoundedRectangle(cornerRadius: 20))
    }
    private func tile(_ name: String, _ skill: Skill) -> some View {
        let on = robot.next.map { $0 == skill } ?? (robot.phase == .moving && robot.skill == skill)
        return Button { robot.play(skill) } label: {
            VStack(spacing: 0) {
                if let p = pictures[skill.rawValue] { Image(uiImage: p).resizable().scaledToFit().frame(height: 54) } else { Color.clear.frame(height: 54) }
                Text(name).font(Look.small).lineLimit(1)
            }
            .frame(width: 70, height: 72)
            .background(on ? Look.accent : .clear, in: RoundedRectangle(cornerRadius: 14))
            .contentShape(Rectangle())
        }
        .buttonStyle(.plain)
    }
}

// MARK: - Settings

struct Details: View {
    @Bindable var robot: Robot
    let setUp: () -> Void
    @State private var computer = ""
    private var address: String { computer.replacingOccurrences(of: ",", with: ".").filter { !$0.isWhitespace } }
    @Environment(\.dismiss) private var dismiss
    var body: some View {
        NavigationStack {
            Form {
                if robot.mode == .real {
                    if robot.volts > 5 {
                        Section("Battery") {
                            row("Charge", robot.charge.map { "about \($0) %" } ?? "–")
                            row("Voltage", String(format: "%.2f V", robot.volts))
                        }
                    }
                    Section("Connection") {
                        row("Delay, there and back", robot.delay.map { String(format: "%.1f ms", $0) } ?? "–")
                        row("Messages lost", String(format: "%.1f %%", robot.lost * 100))
                        row("Signal at the robot", robot.signal == 0 ? "–" : "\(robot.signal) dBm")
                        row("Late steps since start", robot.late == 255 ? "255 or more" : "\(robot.late)")
                    }
                }
                if robot.camera {
                    Section("Camera") {
                        Toggle("Show the picture", isOn: $robot.eye.wanted).tint(Look.accent)
                        Toggle("Turn it upside down", isOn: $robot.eye.upsideDown).tint(Look.accent)
                    }
                }
                Section {
                    Toggle("Learned balance", isOn: $robot.learned).tint(Look.accent)
                } footer: { Text("On: the trained network corrects each step from the motion sensor. Off: the plain walking pattern.") }
                Section {
                    Button("Check the servos") { dismiss(); setUp() }.disabled(robot.up)
                } footer: { if robot.up { Text("Let the robot lie down first.") } }
                Section {
                    if robot.mode == .practice || robot.host != Link.robot { Button("Connect to the robot") { dismiss(); robot.connect(to: Link.robot) } }
                    if robot.mode == .real { Button("Practise without the robot") { dismiss(); robot.choose(.practice) } }
                }
                Section("Simulated robot on a computer") {
                    LabeledContent("Address") {     // not the decimal pad: in many languages it has a comma and no point
                        TextField("192.168.1.20", text: $computer).multilineTextAlignment(.trailing).keyboardType(.numbersAndPunctuation).autocorrectionDisabled().frame(maxWidth: 180)
                    }
                    Button("Connect") { dismiss(); robot.connect(to: address) }.disabled(address.isEmpty)
                }
            }
            .navigationTitle("Settings")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar { ToolbarItem(placement: .confirmationAction) { Button("Done") { dismiss() } } }
        }
        .preferredColorScheme(.light)
        .tint(Look.ink)
        .onAppear { computer = robot.computer }
    }
    private func row(_ a: String, _ b: String) -> some View { LabeledContent(a) { Text(b).monospacedDigit() } }
}
