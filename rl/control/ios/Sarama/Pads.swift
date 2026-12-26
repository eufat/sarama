// SPDX-License-Identifier: GPL-3.0-only
import SwiftUI
import SceneKit
import UIKit

/// The two thumb pads. A pad appears wherever a thumb lands, so nobody has to look for it: left half
/// of the screen to walk, right half to turn. Touches go from here straight to the radio.
final class PadsView: UIView {
    var steer: (Float, Float, Float) -> Void = { _, _, _ in }
    var touched: (Bool) -> Void = { _ in }
    var enabled = true { didSet { if !enabled { letGo() }; alpha = enabled ? 1 : 0; isUserInteractionEnabled = enabled } }

    /// Whether the pads show themselves while no thumb is down.
    var waiting = true { didSet { draw(walk); draw(turn) } }

    private final class Pad {
        let base = CAShapeLayer(), gear = CAShapeLayer(), knob = CAShapeLayer(), word = CATextLayer()
        var touch: UITouch?, center = CGPoint.zero, value = CGPoint.zero, zone = 0
    }
    private let walk = Pad(), turn = Pad()
    private let reach: CGFloat = 66               // from the middle to a full push, in points: about 10 mm
    private let tick = UIImpactFeedbackGenerator(style: .rigid), soft = UIImpactFeedbackGenerator(style: .soft)

    override init(frame: CGRect) {
        super.init(frame: frame)
        isMultipleTouchEnabled = true
        let ink = UIColor(Look.ink)
        for (p, isWalk) in [(walk, true), (turn, false)] {
            let r = reach + 14
            let shape = isWalk ? CGRect(x: -r, y: -r, width: 2 * r, height: 2 * r) : CGRect(x: -r, y: -30, width: 2 * r, height: 60)
            p.base.path = UIBezierPath(roundedRect: shape, cornerRadius: isWalk ? r : 30).cgPath
            p.base.fillColor = UIColor.white.withAlphaComponent(0.35).cgColor
            p.base.strokeColor = ink.withAlphaComponent(0.4).cgColor
            p.base.lineWidth = 1
            if isWalk {                            // inside this ring it walks, outside it trots
                let g = reach * CGFloat(sarama_gear)
                p.gear.path = UIBezierPath(ovalIn: CGRect(x: -g, y: -g, width: 2 * g, height: 2 * g)).cgPath
                p.gear.fillColor = nil; p.gear.strokeColor = ink.withAlphaComponent(0.3).cgColor; p.gear.lineWidth = 1
            }
            p.knob.path = UIBezierPath(ovalIn: CGRect(x: -23, y: -23, width: 46, height: 46)).cgPath
            p.knob.fillColor = UIColor.white.cgColor
            p.knob.shadowOpacity = 0.18; p.knob.shadowRadius = 5; p.knob.shadowOffset = CGSize(width: 0, height: 2)
            p.word.string = isWalk ? "Move" : "Turn"
            p.word.font = UIFont.systemFont(ofSize: 13); p.word.fontSize = 13
            p.word.foregroundColor = ink.cgColor; p.word.alignmentMode = .center
            p.word.bounds = CGRect(x: 0, y: 0, width: 46, height: 17); p.word.position = .zero
            p.knob.addSublayer(p.word)
            for l in [p.base, p.gear, p.knob] { layer.addSublayer(l) }
        }
        isAccessibilityElement = true
        accessibilityLabel = "Steering"
        accessibilityHint = "Actions move the robot for two seconds."
        accessibilityCustomActions = [("Walk ahead", 0.6, 0, 0), ("Walk back", -1, 0, 0), ("Step left", 0, 1, 0), ("Step right", 0, -1, 0), ("Turn left", 0, 0, 1), ("Turn right", 0, 0, -1)].map { name, f, l, t in
            UIAccessibilityCustomAction(name: name) { [weak self] _ in
                self?.steer(Float(f), Float(l), Float(t))
                DispatchQueue.main.asyncAfter(deadline: .now() + 2) { self?.steer(0, 0, 0) }
                return true
            }
        }
    }
    required init?(coder: NSCoder) { fatalError() }

    /// Where a pad waits while no thumb is down.
    private func rest(_ p: Pad) -> CGPoint {
        let x = max(safeAreaInsets.left, safeAreaInsets.right, 20) + reach + 24, y = bounds.height - reach - 40
        return CGPoint(x: p === walk ? x : bounds.width - x, y: y)
    }
    override func layoutSubviews() {
        super.layoutSubviews()
        for p in [walk, turn] { p.word.contentsScale = max(traitCollection.displayScale, 2) }
        draw(walk); draw(turn)
    }

    override func touchesBegan(_ touches: Set<UITouch>, with event: UIEvent?) {
        for t in touches {
            let at = t.location(in: self), p = at.x < bounds.midX ? walk : turn
            guard p.touch == nil else { continue }
            p.touch = t
            // Not quite under the edge of the glass, so there is room to push every way.
            let r = reach * 0.6
            p.center = CGPoint(x: min(max(at.x, r), bounds.width - r), y: min(max(at.y, r), bounds.height - r))
            soft.impactOccurred(intensity: 0.7)
            tick.prepare()
        }
        touched(true)
        read()
    }
    override func touchesMoved(_ touches: Set<UITouch>, with event: UIEvent?) { read() }
    override func touchesEnded(_ touches: Set<UITouch>, with event: UIEvent?) {
        for p in [walk, turn] { if let t = p.touch, touches.contains(t) { p.touch = nil; p.value = .zero; p.zone = 0 } }
        read()
        if walk.touch == nil && turn.touch == nil { touched(false) }
    }
    override func touchesCancelled(_ touches: Set<UITouch>, with event: UIEvent?) { touchesEnded(touches, with: event) }

    func letGo() {
        for p in [walk, turn] { p.touch = nil; p.value = .zero; p.zone = 0 }
        read()
        touched(false)
    }

    /// For the demo and the tests: a thumb without a hand. Points from the middle of the pad, 1 = a full push.
    func pretend(walk w: CGPoint?, turn t: CGFloat?) {
        walk.value = w ?? .zero; turn.value = CGPoint(x: t ?? 0, y: 0)
        walk.center = rest(walk); turn.center = rest(turn)
        send()
        draw(walk, held: w != nil); draw(turn, held: t != nil)
    }

    private func read() {
        for p in [walk, turn] {
            guard let t = p.touch else { continue }
            let at = t.location(in: self)
            var d = CGPoint(x: at.x - p.center.x, y: at.y - p.center.y)
            if p === turn { d.y = 0 }
            let n = hypot(d.x, d.y)
            if n > reach {                         // the pad follows a thumb that wanders off
                let over = (n - reach) / n
                p.center.x += d.x * over; p.center.y += d.y * over
                d.x -= d.x * over; d.y -= d.y * over
            }
            p.value = CGPoint(x: d.x / reach, y: d.y / reach)
            // A tick in the thumb where the walk begins, and where it becomes a trot.
            let far = p === walk ? -p.value.y : abs(p.value.x)
            let zone = p === walk && far > CGFloat(sarama_gear) ? 2 : max(abs(p.value.x), abs(p.value.y)) > CGFloat(sarama_dead) ? 1 : 0
            if zone != p.zone { p.zone = zone; if zone > 0 { tick.impactOccurred(intensity: zone == 2 ? 1 : 0.6) } }
        }
        send()
        draw(walk); draw(turn)
    }
    private func send() { steer(Float(-walk.value.y), Float(-walk.value.x), Float(-turn.value.x)) }

    private func draw(_ p: Pad, held: Bool? = nil) {
        let down = held ?? (p.touch != nil)
        let c = down ? p.center : rest(p)
        CATransaction.begin()
        CATransaction.setDisableActions(true)      // no easing: the knob is where the thumb is
        p.base.position = c; p.gear.position = c
        p.knob.opacity = down || waiting ? 1 : 0
        p.base.opacity = down ? 1 : waiting ? 0.7 : 0; p.gear.opacity = down ? 1 : 0
        p.word.isHidden = down
        p.knob.position = CGPoint(x: c.x + p.value.x * reach, y: c.y + p.value.y * reach)
        // The accent says: this is what the robot follows now.
        p.knob.fillColor = down && max(abs(p.value.x), abs(p.value.y)) > CGFloat(sarama_dead) ? UIColor(Look.accent).cgColor : UIColor.white.cgColor
        CATransaction.commit()
    }
}

struct Pads: UIViewRepresentable {
    let robot: Robot, enabled: Bool, waiting: Bool
    @Binding var driving: Bool
    func makeUIView(context: Context) -> PadsView {
        let v = PadsView()
        v.steer = { [robot] in robot.steer(forward: $0, left: $1, turn: $2) }
        v.touched = { d in if driving != d { driving = d } }
        robot.pads = v
        return v
    }
    func updateUIView(_ v: PadsView, context: Context) {
        if v.enabled != enabled { v.enabled = enabled }
        if v.waiting != waiting { v.waiting = waiting }
    }
}

/// The 3D picture behind everything.
struct StageView: UIViewRepresentable {
    let stage: Stage
    func makeUIView(context: Context) -> SCNView {
        let v = SCNView()
        v.scene = stage.scene
        v.pointOfView = stage.camera
        v.delegate = stage
        v.antialiasingMode = .multisampling4X
        v.preferredFramesPerSecond = 120
        v.rendersContinuously = true
        v.isPlaying = true
        v.isUserInteractionEnabled = false
        v.isAccessibilityElement = false
        return v
    }
    func updateUIView(_ v: SCNView, context: Context) {}
}
