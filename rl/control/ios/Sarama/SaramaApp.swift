// SPDX-License-Identifier: GPL-3.0-only
import SwiftUI

@main
struct SaramaApp: App {
    @State private var robot = Robot()
    @State private var stage = Stage()
    var body: some Scene { WindowGroup { Root(robot: robot, stage: stage) } }
}
