// SPDX-License-Identifier: GPL-3.0-only
// Shows the app's real screens at the size of an iPhone on a Mac, carries out a list of commands and
// saves pictures. Buttons are pressed with real clicks at a place on the screen, in points.
//   Sarama.app/Contents/MacOS/Sarama script.txt out-folder
import SceneKit
import SwiftUI
import UIKit

@main final class Tour: UIResponder, UIApplicationDelegate {
    func application(_ a: UIApplication, configurationForConnecting s: UISceneSession, options: UIScene.ConnectionOptions) -> UISceneConfiguration {
        let c = UISceneConfiguration(name: nil, sessionRole: s.role)
        c.delegateClass = Scene.self
        return c
    }
}

final class Scene: UIResponder, UIWindowSceneDelegate {
    var window: UIWindow?
    let robot = Robot(), stage = Stage()
    var phone = UIView(), child: UIViewController!
    let arguments = Array(CommandLine.arguments.dropFirst())

    func scene(_ scene: UIScene, willConnectTo session: UISceneSession, options: UIScene.ConnectionOptions) {
        let wide = CGSize(width: Double(ProcessInfo.processInfo.environment["WIDTH"] ?? "") ?? 852, height: Double(ProcessInfo.processInfo.environment["HEIGHT"] ?? "") ?? 393)
        let ws = scene as! UIWindowScene
        let whole = CGSize(width: wide.width, height: wide.height + Self.bar)
        ws.sizeRestrictions?.minimumSize = whole; ws.sizeRestrictions?.maximumSize = whole
        ws.titlebar?.titleVisibility = .hidden; ws.titlebar?.toolbar = nil
        let w = UIWindow(windowScene: ws), root = UIViewController()
        w.rootViewController = root
        put(UIHostingController(rootView: Root(robot: robot, stage: stage)), in: root, wide)
        w.makeKeyAndVisible()
        window = w
        Task { await run() }
    }
    static let bar = 44.0  // the Mac's title bar covers this much; a phone has none, so the app starts below it
    func put(_ c: UIViewController, in root: UIViewController, _ wide: CGSize) {
        child?.view.removeFromSuperview(); child?.removeFromParent()
        child = c
        child.additionalSafeAreaInsets = wide.height < 380 ? .zero : .init(top: 0, left: 59, bottom: 21, right: 59)
        child.traitOverrides.verticalSizeClass = .compact
        child.traitOverrides.horizontalSizeClass = .compact
        child.traitOverrides.displayScale = 2
        child.traitOverrides.userInterfaceStyle = .light          // as in Settings.xcconfig
        root.addChild(child)
        child.view.frame = CGRect(origin: CGPoint(x: 0, y: Self.bar), size: wide)
        root.view.addSubview(child.view)
        child.didMove(toParent: root)
    }
    /// One screen by itself, without clicks (they do not arrive while the Mac is locked).
    func open(_ name: String) {
        let size = child.view.bounds.size, root = window!.rootViewController!
        let inner: AnyView = switch name {
        case "settings": AnyView(Details(robot: robot) {})
        case "servos": AnyView(ZStack { StageView(stage: stage).ignoresSafeArea(); Servos(robot: robot, stage: stage) {} })
        default: AnyView(ZStack { StageView(stage: stage).ignoresSafeArea(); Drive(robot: robot, stage: stage, pictures: Pictures.make(), details: .constant(false), choosing: .constant(name == "moves")) {} })
        }
        put(UIHostingController(rootView: inner.foregroundStyle(Look.ink).tint(Look.ink).preferredColorScheme(.light)), in: root, size)
    }

    func run() async {
        guard arguments.count >= 2, let text = try? String(contentsOfFile: arguments[0], encoding: .utf8) else { return }
        var bad = 0
        for line in text.split(separator: "\n") where !line.hasPrefix("#") {
            let w = line.split(separator: " ", maxSplits: 1).map(String.init), rest = w.count > 1 ? w[1] : ""
            let n = rest.split(separator: " ").compactMap { Double($0) }
            switch w[0] {
            case "wait": try? await Task.sleep(for: .seconds(n[0]))
            case "tap": mouse(1, n); try? await Task.sleep(for: .milliseconds(60)); mouse(2, n)
            case "down": mouse(1, n)
            case "drag": mouse(6, n)
            case "up": mouse(2, n)
            case "robot": robot.connect(to: rest)
            case "practise": robot.choose(.practice)
            case "getup": robot.getUp()
            case "open": open(rest)
            case "eye": robot.eye.large = rest == "large"
            case "camera": let ok = robot.eye.picture != nil; print(ok ? "ok    camera picture" : "FAIL  no camera picture"); if !ok { bad += 1 }
            case "thumbs": robot.pads?.pretend(walk: n[0] == 0 && n[1] == 0 ? nil : CGPoint(x: n[0], y: -n[1]), turn: n[2] == 0 ? nil : n[2])
            case "phase": let ok = "\(robot.phase)" == rest; print(ok ? "ok    \(rest)" : "FAIL  \(robot.phase), not \(rest)"); if !ok { bad += 1 }
            case "until":                          // until PHASE, or until ready; at most 12 s
                let end = Date.now + 12
                while (rest == "ready" ? !robot.ready : "\(robot.phase)" != rest) && Date.now < end { try? await Task.sleep(for: .milliseconds(20)) }
                let ok = rest == "ready" ? robot.ready : "\(robot.phase)" == rest
                print(ok ? "ok    \(rest)" : "FAIL  \(robot.phase), not \(rest)"); if !ok { bad += 1 }
            case "delay": print(String(format: "      delay %.2f ms, lost %.2f %%, signal %d", robot.delay ?? -1, robot.lost * 100, robot.signal))
            case "shot": shoot(rest)
            case "film": film(rest)
            case "slide": await slide(n)
            case "glide": await glide(n)
            case "mark": note("mark \(rest)")
            default: print("unknown: \(line)"); bad += 1
            }
        }
        clock?.invalidate(); writer.sync {}
        if taken > 0 { print("      \(taken) pictures looked at, \(kept) different") }
        print(bad == 0 ? "ALL GOOD" : "\(bad) FAILED")
        exit(bad == 0 ? 0 : 1)
    }

    // MARK: recording for the film
    //
    // A record of what the screen showed, on this computer's clock: the flat part of the screen as
    // pictures (only when it changed), and what the 3D part was told, to draw it again later.
    var out: FileHandle?, lastPicture = Data(), clock: CADisplayLink?, taken = 0, kept = 0, thumbs = [0.0, 0, 0]
    let writer = DispatchQueue(label: "record")
    func now() -> Double { Double(DispatchTime.now().uptimeNanoseconds) / 1e9 }
    func film(_ path: String) {
        FileManager.default.createFile(atPath: path, contents: nil)
        out = FileHandle(forWritingAtPath: path)
        find(child.view)?.isHidden = true
        find(child.view)?.isPlaying = false
        child.view.backgroundColor = .clear
        clock = CADisplayLink(target: self, selector: #selector(frame))
        clock?.add(to: .main, forMode: .common)
    }
    /// Blocks: a letter, the time, the length, the bytes.
    func write(_ kind: Character, _ d: Data) {
        let t = now()
        if out != nil { writer.async { self.block(kind, t, d) } }
    }
    func block(_ kind: Character, _ t: Double, _ d: Data) {
        var h = Data([kind.asciiValue!]), t = t, n = UInt32(d.count)
        h.append(Data(bytes: &t, count: 8)); h.append(Data(bytes: &n, count: 4))
        out!.write(h + d)
    }
    func note(_ s: String) { write("N", Data(s.utf8)) }
    @objc func frame() {
        if var s = robot.link.latest() { write("S", Data(bytes: &s, count: MemoryLayout<SaramaStatus>.size)) }
        let view: String = switch stage.view { case .welcome: "welcome"; case .drive: "drive"; case .lying: "lying"; case .servo(let i): "servo \(i)" }
        note("view \(view) \(stage.raised ? 1 : 0) \(stage.glow)")
        let v = child.view!, k = 3, w = Int(v.bounds.width) * k, h = Int(v.bounds.height) * k
        var pixels = Data(count: w * h * 4)
        pixels.withUnsafeMutableBytes { p in
            let c = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4, space: CGColorSpace(name: CGColorSpace.sRGB)!, bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue | CGBitmapInfo.byteOrder32Little.rawValue)!
            c.translateBy(x: 0, y: CGFloat(h)); c.scaleBy(x: CGFloat(k), y: -CGFloat(k))
            UIGraphicsPushContext(c); v.drawHierarchy(in: v.bounds, afterScreenUpdates: false); UIGraphicsPopContext()
        }
        taken += 1
        let t = now()
        writer.async { [self] in
            if pixels != lastPicture, let small = try? (pixels as NSData).compressed(using: .lz4) { block("P", t, small as Data); lastPicture = pixels; kept += 1 }
        }
    }
    /// Both thumbs on the pads, moving to: ahead, left, turn, in so many seconds. All zero lets go.
    func glide(_ n: [Double]) async {
        let t0 = now(), a = thumbs
        while true {
            let u = min((now() - t0) / n[3], 1), e = u * u * (3 - 2 * u), v = (0..<3).map { a[$0] + (n[$0] - a[$0]) * e }
            let end = u >= 1
            robot.pads?.pretend(walk: end && n[0] == 0 && n[1] == 0 || a[0] == 0 && a[1] == 0 && n[0] == 0 && n[1] == 0 ? nil : CGPoint(x: -v[1], y: -v[0]), turn: end && n[2] == 0 || a[2] == 0 && n[2] == 0 ? nil : -v[2])
            thumbs = v
            if end { break }
            try? await Task.sleep(for: .milliseconds(8))
        }
    }
    /// A thumb going from one place to another: x y, x y, seconds.
    func slide(_ n: [Double]) async {
        let t0 = now()
        while now() - t0 < n[4] {
            let u = (now() - t0) / n[4], e = u * u * (3 - 2 * u)
            mouse(6, [n[0] + (n[2] - n[0]) * e, n[1] + (n[3] - n[1]) * e])
            try? await Task.sleep(for: .milliseconds(8))
        }
        mouse(6, [n[2], n[3]])
    }

    func shoot(_ name: String) {
        let scale = UIGraphicsImageRendererFormat(); scale.scale = 2
        let v = child.view!
        v.backgroundColor = .clear
        let picture = UIGraphicsImageRenderer(size: v.bounds.size, format: scale).image { _ in
            if let s = find(v) { s.snapshot().draw(in: v.bounds, blendMode: .copy, alpha: 1); s.isHidden = true; v.drawHierarchy(in: v.bounds, afterScreenUpdates: true); s.isHidden = false } else { v.drawHierarchy(in: v.bounds, afterScreenUpdates: true) }
        }
        try? picture.pngData()?.write(to: URL(fileURLWithPath: arguments[1]).appendingPathComponent(name + ".png"))
        if let p = child.presentedViewController {
            let sheet = UIGraphicsImageRenderer(size: p.view.bounds.size, format: scale).image { _ in p.view.drawHierarchy(in: p.view.bounds, afterScreenUpdates: true) }
            try? sheet.pngData()?.write(to: URL(fileURLWithPath: arguments[1]).appendingPathComponent(name + "-sheet.png"))
        }
    }
    func find(_ v: UIView) -> SCNView? { (v as? SCNView) ?? v.subviews.lazy.compactMap { self.find($0) }.first }

    /// A real click, sent the way the Mac itself would: 1 down, 6 drag, 2 up. AppKit is not open to a
    /// program like this one, so it is reached by name.
    func mouse(_ type: UInt, _ n: [Double]) {
        if n.count >= 2 { note("finger \(type) \(n[0]) \(n[1])") }
        guard n.count >= 2, let App = NSClassFromString("NSApplication") as? NSObject.Type, let Event = NSClassFromString("NSEvent"),
              let app = App.value(forKey: "sharedApplication") as? NSObject,
              let w = (app.value(forKey: "windows") as? [NSObject])?.first(where: { ($0.value(forKey: "visible") as? Bool) ?? false }),
              let content = w.value(forKey: "contentView") as? NSObject, let box = (content.value(forKey: "frame") as? NSValue)?.cgRectValue else { print("FAIL  no window"); return }
        let k = box.width / child.view.bounds.width
        let at = CGPoint(x: n[0] * k, y: box.height - (n[1] + Self.bar) * k)
        let sel = NSSelectorFromString("mouseEventWithType:location:modifierFlags:timestamp:windowNumber:context:eventNumber:clickCount:pressure:")
        typealias Make = @convention(c) (AnyClass, Selector, UInt, CGPoint, UInt, Double, Int, AnyObject?, Int, Int, Float) -> NSObject?
        let make = unsafeBitCast(method_getImplementation(class_getClassMethod(Event, sel)!), to: Make.self)
        if let e = make(Event, sel, type, at, 0, ProcessInfo.processInfo.systemUptime, w.value(forKey: "windowNumber") as? Int ?? 0, nil, 0, 1, type == 2 ? 0 : 1) {
            app.perform(NSSelectorFromString("sendEvent:"), with: e)
        }
    }
}
