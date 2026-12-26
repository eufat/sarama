# Put the app on your iPhone

The app is not in the App Store. Xcode installs it from this folder. You need a Mac with Xcode and an iPhone with iOS 17 or later.

1. Open `rl/control/ios/Sarama.xcodeproj`.
2. Sign in with your Apple Account in Xcode's settings, under accounts. A free account will do.
3. Click the project at the top left, then Signing & Capabilities, and pick your name under Team. If Xcode cannot register the bundle identifier, add something of your own at its end, such as `org.sarama.control.home`.
4. Plug the iPhone into the Mac, unlock it and tap Trust. Pick it in the device menu at the top of the Xcode window.
5. On the iPhone, turn on Developer Mode under Settings, Privacy & Security. The iPhone restarts and asks again.
6. Press Command-R in Xcode. If the iPhone blocks the app, open Settings, General, VPN & Device Management, tap your account and trust it.

With a free account the app opens for seven days. After that, connect the iPhone and press Command-R again.

## Connect

Join the robot's Wi-Fi `Sarama`, password `first-step`, and open the app. The first time, allow it to find devices on your local network. Both names stand in `rl/control/firmware/s3/config.h`; choose your own password before you use the robot around other people.

## Drive

| | |
| --- | --- |
| Left thumb | Walk forward, back and sideways. Past the ring it trots |
| Right thumb | Turn on the spot, or steer while walking |
| Moves | Sit, wave, shake, bow, nod, look, leg lift, lie down |
| Tap Stop | The robot stands still |
| Hold Stop for a second | The servos switch off and the robot sinks to the floor |

If the phone goes silent, the robot stops after 0.8 seconds and lies down after ten.

**Nobody has tried this on a real robot yet.** Keep the robot on a box with its feet in the air until you have checked all twelve servos in the app.
