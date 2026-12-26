// SPDX-License-Identifier: GPL-3.0-only
import SceneKit
import SwiftUI

/// The robot in 3D, standing on a floor with a dot every 10 cm. It shows what the real one reports:
/// every joint, the tilt of the body, the way it walked and the wall ahead.
final class Stage: NSObject, SCNSceneRendererDelegate, @unchecked Sendable {
    enum View: Equatable { case welcome, drive, lying, servo(Int) }

    let scene = SCNScene()
    let camera = SCNNode()
    var source: () -> SaramaStatus? = { nil }
    var view = View.welcome
    var raised = false                            // makes room for the moves at the bottom

    private let world = SCNNode()                 // the robot's axes: x ahead, y left, z up, millimetres
    private let body = SCNNode()
    private var joints: [SCNNode] = []
    private var pieces: [[(paint: SCNMaterial, colour: String)]] = Array(repeating: [], count: 13)
    private let wall = SCNNode(), prints = SCNNode()
    private var marks: [(node: SCNNode, born: TimeInterval)] = []
    private let trail = sarama_trail_new()!
    private(set) var place = SaramaPlace()
    private var shown = [Float](repeating: 0, count: 12), roll: Float = 0, pitch: Float = 0, height = Stage.size.lying
    private var last: TimeInterval = 0, look = SIMD3<Float>(60, 0, -40), course: Float = 0
    private var bearing: Float = .pi, reach = 480 * Stage.k, rise = 370 * Stage.k      // the camera, seen from the point it looks at
    private var was = View.welcome, since: Float = 0
    private(set) var glow = -1
    private static let size = sarama_size, ground = size.toe
    static let channels = String(cString: sarama_body) == "MG996R"      // its servos hang on a board with numbered channels
    static let k = size.thigh / 62               // the distances below were chosen for the smaller robot

    override init() {
        super.init()
        sarama_folded(&shown)
        build()
    }

    // MARK: every picture

    func renderer(_ renderer: SCNSceneRenderer, updateAtTime time: TimeInterval) { step(time) }

    func step(_ time: TimeInterval) {
        let dt = Float(last == 0 ? 0.016 : min(max(time - last, 0), 0.1))
        last = time
        let s = source()
        var want = shown
        let limp = s.map { $0.state == Phase.limp.rawValue || $0.state == Phase.resting.rawValue } ?? true
        if let s, !limp || s.powered != 0 { withUnsafeBytes(of: s.angle) { want = Array($0.bindMemory(to: Float.self)) } } else { sarama_folded(&want) }
        // Packets come 60 times a second, pictures up to 120: glide between them, 25 ms behind.
        let glide = 1 - exp(-dt / (limp ? 0.18 : 0.025))
        for i in 0..<12 { shown[i] += (want[i] - shown[i]) * glide }
        roll += ((s?.roll ?? 0) - roll) * glide
        pitch += ((s?.pitch ?? 0) - pitch) * glide

        let real = s.map { $0.signal != 0 } ?? false
        sarama_trail_step(trail, shown, roll, pitch, limp ? 0 : real ? s!.yawRate * dt : .nan, &place)
        let tall = limp ? Self.size.lying : place.height * 1000 + Self.ground
        height += (tall - height) * (1 - exp(-dt / 0.05))
        pose()

        if !limp { withUnsafeBytes(of: place.stepped) { b in let on = b.bindMemory(to: Bool.self); for i in 0..<4 where on[i] { mark(i, time) } } }
        fade(time)
        let ahead = s.map { $0.range > 0 && $0.range < 1300 ? Float($0.range) : -1 } ?? -1
        wall.opacity += CGFloat(((ahead > 0 ? (s!.wall ? 1 : 0.45) : 0) - Float(wall.opacity)) * (1 - exp(-dt / 0.1)))
        if ahead > 0 {
            wall.simdPosition = [place.x * 1000 + cos(place.yaw) * (Self.size.nose + ahead), place.y * 1000 + sin(place.yaw) * (Self.size.nose + ahead), 0]
            wall.simdOrientation = simd_quatf(angle: place.yaw, axis: [0, 0, 1])
        }
        aim(dt)
        followSun()
    }

    /// For still pictures: a pose, at once.
    func freeze(_ angles: [Float], height h: Float? = nil, roll r: Float = 0, pitch p: Float = 0) {
        shown = angles; roll = r; pitch = p
        sarama_trail_step(trail, shown, r, p, 0, &place)
        for _ in 0..<20 { sarama_trail_step(trail, shown, r, p, 0, &place) }
        height = h ?? place.height * 1000 + Self.ground
        pose()
    }

    private func pose() {
        let turn = simd_quatf(angle: place.yaw, axis: [0, 0, 1])
        body.simdPosition = [place.x * 1000, place.y * 1000, height]
        body.simdOrientation = turn * simd_quatf(angle: pitch, axis: [0, 1, 0]) * simd_quatf(angle: roll, axis: [1, 0, 0])
        // As in cad/pose.py: every part is stored where it sits when the robot stands at home.
        for (i, t) in Stage.turned(shown).enumerated() { joints[i].simdTransform = t }
    }
    /// How each joint's parts have moved from where they are drawn, body axes, millimetres.
    static func turned(_ angle: [Float]) -> [simd_float4x4] {
        var out: [simd_float4x4] = []
        for i in 0..<4 {
            let s: Float = i % 2 == 0 ? 1 : -1, P = SIMD3<Float>(i < 2 ? size.hipX : -size.hipX, s * size.hipY, 0)
            let K = P + [-size.thigh * sin(home[1]), 0, -size.thigh * cos(home[1])]
            let A = about([1, 0, 0], s * angle[3 * i], P), un = about([1, 0, 0], -s * home[0], P)
            let H = A * about([0, 1, 0], angle[3 * i + 1] - home[1], P)
            out += [A * un, H * un, H * about([0, 1, 0], home[2] - angle[3 * i + 2], K) * un]
        }
        return out
    }
    private static let home: [Float] = { var a = [Float](repeating: 0, count: 12); sarama_home(&a); return a }()
    private static func about(_ axis: SIMD3<Float>, _ angle: Float, _ p: SIMD3<Float>) -> simd_float4x4 {
        var m = simd_float4x4(simd_quatf(angle: angle, axis: axis))
        let q = p - simd_quatf(angle: angle, axis: axis).act(p)
        m.columns.3 = [q.x, q.y, q.z, 1]
        return m
    }

    // MARK: camera

    private func aim(_ dt: Float) {
        let here = SIMD3<Float>(place.x * 1000, place.y * 1000, 0), k = Stage.k
        var toEye: SIMD3<Float>, toLook: SIMD3<Float>, soft: Float = 0.35
        switch view {
        case .welcome:
            // Beside the text, on the right half.
            let a = place.yaw + 0.62, away = SIMD3<Float>(cos(a), sin(a), 0), side = SIMD3<Float>(-away.y, away.x, 0)
            toEye = here + k * (away * 680 + [0, 0, 240] - side * 165)
            toLook = here + k * ([0, 0, 40] - side * 165)
        case .drive:
            // Behind and above, so that a push up on the stick always leads away from you.
            var d = place.yaw - course
            d -= 2 * .pi * (d / (2 * .pi)).rounded()
            course += d * (1 - exp(-dt / 0.5))
            let a = course + 0.42
            toEye = here + k * [-640 * cos(a), -640 * sin(a), 450]
            toLook = here + k * [40 * cos(course), 40 * sin(course), raised ? -14 : 22]
            soft = 0.18
        case .lying:
            let a = place.yaw + 0.62
            toEye = here + k * [560 * cos(a), 560 * sin(a), 230]
            toLook = here + k * [0, 0, 22]
        case .servo(let i):
            let leg = i / 3, s: Float = leg % 2 == 0 ? 1 : -1, x: Float = leg < 2 ? 83 : -83   // times k
            let turn = simd_quatf(angle: place.yaw, axis: [0, 0, 1])
            // The leg on the left, the panel with the question on the right.
            // A shoulder swings sideways, so it is seen from the front or back; the rest from the side.
            let end: Float = x > 0 ? 1 : -1
            if i % 3 == 0 {
                toEye = here + k * turn.act([x + end * 500, s * 45 + end * 105, 150])
                toLook = here + k * turn.act([x, s * 45 + end * 105, 50])
            } else {
                toEye = here + k * turn.act([x - s * 105 + end * 60, s * 520, 150])
                toLook = here + k * turn.act([x - s * 105, 0, 50])
            }
        }
        // It goes around the robot, never through it, and starts gently when the view changes.
        if view != was { was = view; since = 0 }
        since += dt
        let part = (1 - exp(-dt / soft)) * min(since / 0.25, 1), away = toEye - toLook
        var turn = atan2(away.y, away.x) - bearing
        turn -= 2 * .pi * (turn / (2 * .pi)).rounded()
        look += (toLook - look) * part
        bearing += min(max(turn * part, -3.4 * dt), 3.4 * dt)
        reach += (hypot(away.x, away.y) - reach) * part
        rise += (away.z - rise) * part
        camera.simdPosition = look + [reach * cos(bearing), reach * sin(bearing), rise]
        Stage.face(camera, look)
    }
    /// SceneKit wants the target in its own axes, where up is y.
    static func face(_ n: SCNNode, _ p: SIMD3<Float>) { n.simdLook(at: [p.x, p.z, -p.y], up: [0, 1, 0], localFront: [0, 0, -1]) }
    func settle() { for _ in 0..<200 { aim(0.05) } }

    // MARK: marks on the floor

    private func mark(_ leg: Int, _ time: TimeInterval) {
        guard marks.count < 90 else { return }
        let p = withUnsafeBytes(of: place.foot) { Array($0.bindMemory(to: Float.self)) }
        let n = prints.clone()
        n.geometry = prints.geometry?.copy() as? SCNGeometry
        n.geometry?.firstMaterial = prints.geometry?.firstMaterial?.copy() as? SCNMaterial
        n.simdPosition = [p[2 * leg] * 1000, p[2 * leg + 1] * 1000, 0.6]
        n.simdOrientation = simd_quatf(angle: place.yaw - .pi / 2, axis: [0, 0, 1])
        world.addChildNode(n)
        marks.append((n, time))
    }
    private func fade(_ time: TimeInterval) {
        for m in marks { m.node.opacity = CGFloat(max(0, 1 - pow((time - m.born) / 14, 2))) * 0.3 }
        while let m = marks.first, time - m.born > 14 { m.node.removeFromParentNode(); marks.removeFirst() }
    }

    /// While a servo is checked, only what it moves keeps its colours.
    func highlight(_ servo: Int?) {
        let now = servo ?? -1
        guard now != glow else { return }
        glow = now
        for (i, list) in pieces.enumerated() {
            let moves = now < 0 || i > 0 && (i - 1) / 3 == now / 3 && (i - 1) % 3 >= now % 3
            for p in list { p.paint.diffuse.contents = Stage.colour(moves ? p.colour : "#c3c6c8") }
        }
    }

    // MARK: building

    #if os(macOS)
    typealias Tint = NSColor
    #else
    typealias Tint = UIColor
    #endif
    static func colour(_ hex: String) -> Tint {
        let v = Int(hex.dropFirst(), radix: 16) ?? 0
        return Tint(red: CGFloat(v >> 16) / 255, green: CGFloat(v >> 8 & 255) / 255, blue: CGFloat(v & 255) / 255, alpha: 1)
    }
    private static func colourNamed(_ h: String) -> CGColor { colour(h).cgColor }
    static let floorColour = colour("#dee0e1")

    private func build() {
        world.eulerAngles.x = -.pi / 2                       // SceneKit's up is y
        scene.rootNode.addChildNode(world)
        world.addChildNode(body)
        for _ in 0..<12 { let n = SCNNode(); body.addChildNode(n); joints.append(n) }
        load()

        // The floor is the background itself; only shadows and dots are drawn on it.
        let ground = SCNPlane(width: 12000, height: 12000), m = SCNMaterial()
        m.lightingModel = .shadowOnly
        ground.materials = [m]
        let g = SCNNode(geometry: ground)
        g.castsShadow = false
        world.addChildNode(g)
        let grid = SCNPlane(width: 6000, height: 6000), d = SCNMaterial()
        d.lightingModel = .constant
        d.diffuse.contents = Stage.dots()
        d.diffuse.wrapS = .repeat; d.diffuse.wrapT = .repeat
        d.diffuse.contentsTransform = SCNMatrix4MakeScale(60, 60, 1)       // one picture every 100 mm
        d.diffuse.mipFilter = .linear; d.diffuse.maxAnisotropy = 8
        d.writesToDepthBuffer = false
        grid.materials = [d]
        dotted.geometry = grid
        dotted.castsShadow = false
        dotted.simdPosition = [0, 0, 0.3]
        world.addChildNode(dotted)
        scene.background.contents = Stage.floorColour
        scene.fogColor = Stage.floorColour; scene.fogStartDistance = 1100 * CGFloat(Stage.k); scene.fogEndDistance = 2600 * CGFloat(Stage.k); scene.fogDensityExponent = 1

        let sun = SCNLight()
        sun.type = .directional; sun.intensity = 1050; sun.castsShadow = true
        sun.shadowMode = .deferred; sun.shadowColor = Tint(red: 0.05, green: 0.06, blue: 0.08, alpha: 0.34)
        sun.shadowRadius = 7; sun.shadowSampleCount = 16; sun.shadowMapSize = CGSize(width: 2048, height: 2048)
        sun.orthographicScale = 420 * CGFloat(Stage.k); sun.zNear = 10; sun.zFar = 2500; sun.automaticallyAdjustsShadowProjection = false
        let sunNode = SCNNode()
        sunNode.light = sun
        sunNode.simdPosition = [-380, 520, 900]
        world.addChildNode(sunNode)
        Stage.face(sunNode, [0, 0, 0])
        follow = sunNode
        scene.lightingEnvironment.contents = Stage.room()
        scene.lightingEnvironment.intensity = 1.35

        let c = SCNCamera()
        c.fieldOfView = 34; c.projectionDirection = .vertical; c.zNear = 20; c.zFar = 5000
        c.wantsHDR = false
        camera.camera = c
        world.addChildNode(camera)

        // Something ahead: an arc on the floor where the sensor sees it.
        let arc = CGMutablePath()
        arc.addArc(center: .zero, radius: 300, startAngle: -0.66, endAngle: 0.66, clockwise: false)
        let band = SCNPlane(width: 640, height: 640)
        band.firstMaterial?.lightingModel = .constant
        band.firstMaterial?.diffuse.contents = Stage.paint(1024, 1024) { c in
            c.translateBy(x: 512, y: 512); c.scaleBy(x: 1024 / 640, y: 1024 / 640)
            c.addPath(arc); c.setLineWidth(13); c.setLineCap(.round); c.setStrokeColor(Stage.colourNamed("#cc2a1a")); c.strokePath()
        }
        band.firstMaterial?.writesToDepthBuffer = false
        let w = SCNNode(geometry: band)
        w.simdPosition = [-300, 0, 0.8]; w.castsShadow = false
        wall.addChildNode(w)
        wall.opacity = 0
        world.addChildNode(wall)

        let pad = SCNPlane(width: 30, height: 30)
        pad.firstMaterial?.lightingModel = .constant
        pad.firstMaterial?.diffuse.contents = Stage.paw()
        pad.firstMaterial?.writesToDepthBuffer = false
        prints.geometry = pad
        prints.castsShadow = false
        pose(); aim(10)
    }
    private var follow: SCNNode?
    private let dotted = SCNNode()
    func plain() { scene.fogEndDistance = 0; dotted.isHidden = true }
    func onlyRobot() {
        scene.background.contents = Tint.clear
        scene.fogEndDistance = 0
        dotted.isHidden = true
    }

    private struct Piece: Decodable { let link: Int, color: String, rough: Double, metal: Double, vertex: Int, vertices: Int, index: Int, indices: Int }
    private struct Head: Decodable { let vertices: Int, indices: Int, pieces: [Piece] }

    private func load() {
        guard let url = Bundle.main.url(forResource: "robot-\(String(cString: sarama_body))", withExtension: "bin") ?? Stage.fallback, let data = try? Data(contentsOf: url) else { return }
        let n = Int(data.withUnsafeBytes { $0.loadUnaligned(as: UInt32.self) })
        guard let head = try? JSONDecoder().decode(Head.self, from: data.subdata(in: 4..<4 + n)) else { return }
        let points = 4 + n, normals = points + (head.vertices * 6 + 3) / 4 * 4, faces = normals + head.vertices * 4
        for p in head.pieces {
            var v = [SCNVector3](), nn = [SCNVector3]()
            v.reserveCapacity(p.vertices); nn.reserveCapacity(p.vertices)
            data.withUnsafeBytes { raw in
                for i in p.vertex..<p.vertex + p.vertices {
                    let a = (0..<3).map { Float(raw.loadUnaligned(fromByteOffset: points + (i * 3 + $0) * 2, as: Int16.self)) / 100 }
                    let b = (0..<3).map { Float(raw.loadUnaligned(fromByteOffset: normals + i * 4 + $0, as: Int8.self)) / 127 }
                    v.append(SCNVector3(a[0], a[1], a[2])); nn.append(SCNVector3(b[0], b[1], b[2]))
                }
            }
            let index = data.subdata(in: faces + p.index * 4..<faces + (p.index + p.indices) * 4)
            let g = SCNGeometry(sources: [SCNGeometrySource(vertices: v), SCNGeometrySource(normals: nn)],
                                elements: [SCNGeometryElement(data: index, primitiveType: .triangles, primitiveCount: p.indices / 3, bytesPerIndex: 4)])
            let m = SCNMaterial()
            m.lightingModel = .physicallyBased
            m.diffuse.contents = Stage.colour(p.color)
            m.roughness.contents = NSNumber(value: p.rough + 0.1); m.metalness.contents = NSNumber(value: p.metal)
            g.materials = [m]
            pieces[p.link].append((m, p.color))
            (p.link == 0 ? body : joints[p.link - 1]).addChildNode(SCNNode(geometry: g))
        }
    }
    nonisolated(unsafe) static var fallback: URL?

    // MARK: painted pictures

    private static func paint(_ w: Int, _ h: Int, _ draw: (CGContext) -> Void) -> CGImage {
        let c = CGContext(data: nil, width: w, height: h, bitsPerComponent: 8, bytesPerRow: 0, space: CGColorSpace(name: CGColorSpace.sRGB)!, bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue)!
        draw(c)
        return c.makeImage()!
    }
    private static func dots() -> CGImage {
        paint(256, 256) { c in
            c.setFillColor(CGColor(red: 0.09, green: 0.1, blue: 0.11, alpha: 0.2)); c.fillEllipse(in: CGRect(x: 121, y: 121, width: 14, height: 14))
        }
    }
    private static func paw() -> CGImage {
        paint(128, 128) { c in
            c.setFillColor(colourNamed("#16181b"))
            c.fillEllipse(in: CGRect(x: 36, y: 16, width: 56, height: 48))
            for (x, y) in [(16.0, 58.0), (39.0, 80.0), (67.0, 80.0), (90.0, 58.0)] { c.fillEllipse(in: CGRect(x: x, y: y, width: 22, height: 28)) }
        }
    }
    /// A plain room for reflections: a big window above, a darker floor.
    private static func room() -> CGImage {
        paint(256, 128) { c in
            for y in 0..<128 {
                let up = CGFloat(y) / 127
                let v = 0.16 + 0.62 * pow(up, 1.4)
                c.setFillColor(CGColor(red: v * 0.96, green: v, blue: v * 1.06, alpha: 1)); c.fill(CGRect(x: 0, y: y, width: 256, height: 1))
            }
            c.setFillColor(CGColor(gray: 1, alpha: 1)); c.fill(CGRect(x: 40, y: 84, width: 60, height: 32)); c.fill(CGRect(x: 170, y: 92, width: 34, height: 24))
        }
    }

    func followSun() { follow?.simdPosition = SIMD3<Float>(place.x * 1000, place.y * 1000, 0) + [-380, 520, 900] }
}
