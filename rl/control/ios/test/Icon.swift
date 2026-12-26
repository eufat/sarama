// SPDX-License-Identifier: GPL-3.0-only
// Draws the app's icon from the 3D model:  MAIN=test/Icon.swift ios/mac.sh X.app; X.app/Contents/MacOS/Sarama icon.png
import SceneKit
import UIKit

@main struct Icon {
    static func main() {
        let stage = Stage(), eye = SCNNode()
        stage.plain()
        var home = [Float](repeating: 0, count: 12)
        sarama_home(&home)
        stage.freeze(home)
        eye.camera = SCNCamera()
        eye.camera!.fieldOfView = 23; eye.camera!.zNear = 20; eye.camera!.zFar = 5000
        stage.camera.parent!.addChildNode(eye)
        eye.simdPosition = [560, 330, 190]
        Stage.face(eye, [8, 4, 62])
        let r = SCNRenderer(device: MTLCreateSystemDefaultDevice()!)
        r.scene = stage.scene; r.pointOfView = eye
        let big = r.snapshot(atTime: 0, with: CGSize(width: 2048, height: 2048), antialiasingMode: .multisampling4X)
        let f = UIGraphicsImageRendererFormat(); f.scale = 1; f.opaque = true
        let out = UIGraphicsImageRenderer(size: CGSize(width: 1024, height: 1024), format: f).image { _ in big.draw(in: CGRect(x: 0, y: 0, width: 1024, height: 1024)) }
        try! out.pngData()!.write(to: URL(fileURLWithPath: CommandLine.arguments[1]))
    }
}
