// SPDX-License-Identifier: GPL-3.0-only
// Turns recordings made by Tour.swift ("film FILE") into a movie of the iPhone's screen, 60 pictures a
// second: the app's own 3D view is drawn again from what the robot reported, the interface is laid over it.
//   Sarama.app/Contents/MacOS/Sarama plan.json screen.mov [first picture] [last picture]     or, for single pictures: plan.json out-folder n n n
// plan.json: {"pictures": 5000, "pieces": [{"file", "from", "to" (picture numbers), "start" (s in the recording), "speed"}]}
import AVFoundation
import SceneKit
import UIKit

struct Piece: Decodable { let file: String, from: Int, to: Int, start: Double, speed: Double }
struct Plan: Decodable { let pictures: Int, pieces: [Piece] }

/// One recording, read once and played forwards.
final class Recording {
    var status: [(Double, SaramaStatus)] = [], views: [(Double, String)] = [], pictures: [(Double, Data)] = [], fingers: [(Double, Int, CGPoint)] = []
    init(_ path: String) {
        let d = try! Data(contentsOf: URL(fileURLWithPath: path), options: .mappedIfSafe)
        var o = 0, t0: Double?
        while o + 13 <= d.count {
            let kind = Character(UnicodeScalar(d[o]))
            let (t, n) = d.withUnsafeBytes { ($0.loadUnaligned(fromByteOffset: o + 1, as: Double.self), Int($0.loadUnaligned(fromByteOffset: o + 9, as: UInt32.self))) }
            guard o + 13 + n <= d.count else { break }
            t0 = t0 ?? t
            let b = d.subdata(in: o + 13..<o + 13 + n), at = t - t0!
            switch kind {
            case "S": status.append((at, b.withUnsafeBytes { $0.loadUnaligned(as: SaramaStatus.self) }))
            case "P": pictures.append((at, b))
            default:
                let s = String(decoding: b, as: UTF8.self), w = s.split(separator: " ").map(String.init)
                if w[0] == "view" { views.append((at, String(s.dropFirst(5)))) }
                if w[0] == "finger" { fingers.append((at, Int(w[1])!, CGPoint(x: Double(w[2])!, y: Double(w[3])!))) }
            }
            o += 13 + n
        }
        pictures.sort { $0.0 < $1.0 }
    }
    static func last<T>(_ a: [(Double, T)], _ t: Double) -> T? {
        var lo = 0, hi = a.count
        while lo < hi { let m = (lo + hi) / 2; if a[m].0 <= t { lo = m + 1 } else { hi = m } }
        return lo == 0 ? nil : a[lo - 1].1
    }
}

@MainActor final class Player {
    static let W = 2556, H = 1179, k = CGFloat(3)
    let rec: Recording, stage = Stage(), renderer = SCNRenderer(device: MTLCreateSystemDefaultDevice()!, options: nil)
    var t = 0.0, shown: (Double, CGImage)?
    init(_ r: Recording) {
        rec = r
        renderer.scene = stage.scene
        renderer.pointOfView = stage.camera
        stage.source = { nil }
        apply()
        stage.settle()
    }
    func apply() {
        guard let v = Recording.last(rec.views, t) else { return }
        let w = v.split(separator: " ").map(String.init), n = w.count
        stage.view = switch w[0] { case "drive": .drive; case "lying": .lying; case "servo": .servo(Int(w[1])!); default: .welcome }
        stage.raised = w[n - 2] == "1"
        let g = Int(w[n - 1])!
        stage.highlight(g < 0 ? nil : g)
        // Nothing heard for a while: not connected.
        let s = rec.status.isEmpty ? nil : Recording.last(rec.status.map { $0 }, t)
        stage.source = { s }
    }
    func go(to end: Double) {
        while t < end - 1e-9 { t = min(t + 1 / 60, end); apply(); stage.step(t + 1) }
    }
    func picture() -> CGImage {
        let W = Self.W, H = Self.H
        let c = CGContext(data: nil, width: W, height: H, bitsPerComponent: 8, bytesPerRow: W * 4, space: CGColorSpace(name: CGColorSpace.sRGB)!, bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue | CGBitmapInfo.byteOrder32Little.rawValue)!
        let all = CGRect(x: 0, y: 0, width: W, height: H)
        c.draw(renderer.snapshot(atTime: t + 1, with: all.size, antialiasingMode: .multisampling4X).cgImage!, in: all)
        if let i = rec.pictures.lastIndex(where: { $0.0 <= t }) ?? (rec.pictures.isEmpty ? nil : 0) {
            if shown?.0 != rec.pictures[i].0 {
                let raw = try! (rec.pictures[i].1 as NSData).decompressed(using: .lz4) as Data
                shown = (rec.pictures[i].0, CGImage(width: W, height: H, bitsPerComponent: 8, bitsPerPixel: 32, bytesPerRow: W * 4, space: CGColorSpace(name: CGColorSpace.sRGB)!, bitmapInfo: CGBitmapInfo(rawValue: CGImageAlphaInfo.premultipliedFirst.rawValue | CGBitmapInfo.byteOrder32Little.rawValue), provider: CGDataProvider(data: raw as CFData)!, decode: nil, shouldInterpolate: true, intent: .defaultIntent)!)
            }
            c.draw(shown!.1, in: all)
        }
        c.translateBy(x: 0, y: CGFloat(H)); c.scaleBy(x: Self.k, y: -Self.k)
        finger(c)
        c.setFillColor(CGColor(gray: 0, alpha: 1))                        // the camera's place in the glass
        c.addPath(CGPath(roundedRect: CGRect(x: 11, y: 393 / 2 - 63, width: 37, height: 126), cornerWidth: 18.5, cornerHeight: 18.5, transform: nil)); c.fillPath()
        return c.makeImage()!
    }
    /// A grey spot where a finger touches the glass.
    func finger(_ c: CGContext) {
        for (i, f) in rec.fingers.enumerated() where f.1 == 1 {
            let up = rec.fingers[(i + 1)...].first { $0.1 == 2 }?.0 ?? f.0 + 0.1, end = up + 0.32
            guard t > f.0 - 0.22, t < end else { continue }
            let at = rec.fingers.last { $0.0 <= t && $0.0 >= f.0 && $0.0 <= up }?.2 ?? f.2
            let come = min((t - f.0 + 0.22) / 0.2, 1), leave = t < up ? 1 : max(0, 1 - (t - up) / 0.3), a = come * leave, r = 17 + 7 * (1 - come) + 5 * (1 - leave)
            c.setFillColor(CGColor(gray: 0.1, alpha: 0.26 * a)); c.fillEllipse(in: CGRect(x: at.x - r, y: at.y - r, width: 2 * r, height: 2 * r))
            c.setStrokeColor(CGColor(gray: 1, alpha: 0.85 * a)); c.setLineWidth(1.6); c.strokeEllipse(in: CGRect(x: at.x - r, y: at.y - r, width: 2 * r, height: 2 * r))
        }
    }
}

@main struct Replay {
    @MainActor static func main() {
        setvbuf(stdout, nil, _IOLBF, 0)
        let a = CommandLine.arguments, plan = try! JSONDecoder().decode(Plan.self, from: Data(contentsOf: URL(fileURLWithPath: a[1])))
        var files: [String: Recording] = [:]
        func player(_ p: Piece, _ n: Int) -> Player {
            let r = files[p.file] ?? Recording(p.file); files[p.file] = r
            let q = Player(r); q.go(to: p.start + Double(n - p.from) / 60 * p.speed); return q
        }
        if !a[2].hasSuffix(".mov") {
            try? FileManager.default.createDirectory(atPath: a[2], withIntermediateDirectories: true)
            for n in a[3...].map({ Int($0)! }) {
                guard let p = plan.pieces.last(where: { n >= $0.from }) else { continue }
                let c = player(p, min(n, p.to - 1)).picture()
                try! UIImage(cgImage: c).jpegData(compressionQuality: 0.93)!.write(to: URL(fileURLWithPath: a[2] + String(format: "/%05d.jpg", n)))
            }
            exit(0)
        }
        let url = URL(fileURLWithPath: a[2]); try? FileManager.default.removeItem(at: url)
        let w = try! AVAssetWriter(outputURL: url, fileType: .mov)
        let colour = [AVVideoColorPrimariesKey: AVVideoColorPrimaries_ITU_R_709_2, AVVideoTransferFunctionKey: AVVideoTransferFunction_ITU_R_709_2, AVVideoYCbCrMatrixKey: AVVideoYCbCrMatrix_ITU_R_709_2]
        let i = AVAssetWriterInput(mediaType: .video, outputSettings: [AVVideoCodecKey: AVVideoCodecType.hevc, AVVideoWidthKey: Player.W, AVVideoHeightKey: Player.H + 1, AVVideoColorPropertiesKey: colour,
                                                                      AVVideoCompressionPropertiesKey: [AVVideoAverageBitRateKey: 90_000_000, AVVideoMaxKeyFrameIntervalKey: 30, AVVideoAllowFrameReorderingKey: false, AVVideoExpectedSourceFrameRateKey: 60]])
        i.expectsMediaDataInRealTime = false
        let ad = AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: i, sourcePixelBufferAttributes: [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA, kCVPixelBufferWidthKey as String: Player.W, kCVPixelBufferHeightKey as String: Player.H + 1])
        w.add(i); w.startWriting(); w.startSession(atSourceTime: .zero)
        let since = Date()
        var now: (Int, Player)?, held: CGImage?
        for n in 0..<plan.pictures {
            autoreleasepool {
                if let j = plan.pieces.firstIndex(where: { n >= $0.from && n < $0.to }) {
                    let p = plan.pieces[j]
                    if now?.0 != j { now = (j, player(p, n)) } else { now!.1.go(to: p.start + Double(n - p.from) / 60 * p.speed) }
                    held = now!.1.picture()
                } else if held == nil { held = player(plan.pieces[0], plan.pieces[0].from).picture() }
                var pb: CVPixelBuffer?
                CVPixelBufferPoolCreatePixelBuffer(nil, ad.pixelBufferPool!, &pb)
                CVBufferSetAttachment(pb!, kCVImageBufferColorPrimariesKey, kCVImageBufferColorPrimaries_ITU_R_709_2, .shouldPropagate)
                CVBufferSetAttachment(pb!, kCVImageBufferTransferFunctionKey, kCVImageBufferTransferFunction_ITU_R_709_2, .shouldPropagate)
                CVBufferSetAttachment(pb!, kCVImageBufferYCbCrMatrixKey, kCVImageBufferYCbCrMatrix_ITU_R_709_2, .shouldPropagate)
                CVPixelBufferLockBaseAddress(pb!, [])
                let c = CGContext(data: CVPixelBufferGetBaseAddress(pb!), width: Player.W, height: Player.H + 1, bitsPerComponent: 8, bytesPerRow: CVPixelBufferGetBytesPerRow(pb!), space: CGColorSpace(name: CGColorSpace.sRGB)!, bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue | CGBitmapInfo.byteOrder32Little.rawValue)!
                c.draw(held!, in: CGRect(x: 0, y: 1, width: Player.W, height: Player.H))
                CVPixelBufferUnlockBaseAddress(pb!, [])
                while !i.isReadyForMoreMediaData { usleep(500) }
                ad.append(pb!, withPresentationTime: CMTime(value: CMTimeValue(n), timescale: 60))
            }
            if n % 300 == 299 { print("\(n + 1) of \(plan.pictures), \(Int(-since.timeIntervalSinceNow)) s") }
        }
        i.markAsFinished()
        let g = DispatchSemaphore(value: 0); w.finishWriting { g.signal() }; g.wait()
        print(w.status == .completed ? "done" : "could not write \(String(describing: w.error))"); exit(w.status == .completed ? 0 : 1)
    }
}
