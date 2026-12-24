# sarama · dual ESP32-S3-CAM prototype

A 12-joint quadruped with two Freenove ESP32-S3 N16R8 boards, an OV2640 camera, an MPU6050, a PCA9685 and twelve MG996Rs. **Hardware qualification is pending.** Whole-body motion ships locked. A jog can still move a servo.

| Board | Responsibility | Build |
|---|---|---|
| A, camera attached | QVGA RGB565 capture in octal PSRAM, Espressif Pico pedestrian detection, Wi-Fi preview, telemetry and maintenance OTA | ESP-IDF 5.5 |
| B, camera removed | UART watchdog, tilt and timing checks, 50 Hz inverse kinematics, 400 kHz I²C and battery monitoring. Radios off | Arduino ESP32 2.0.17 |

Start with the [wiring diagram and power review](electronics/README.md), [bill of materials](assembly/BOM.csv), [assembly and calibration](assembly/README.md) and [firmware guide](firmware/README.md). The servo supply bypasses the PCA breakout. Wire B TX17 to A RX42 because GPIO2 drives the onboard LED. A TX1 goes to B RX18.

[Espressif's pedestrian detector](https://github.com/espressif/esp-dl/tree/master/models/pedestrian_detect) runs on ESP-DL. Its S3 benchmark is about 125 ms before camera and communications overhead. Measure actual frame age and intervals on A, including while viewing the preview. The robot turns to face a detected person only during a locally authorized tracking window. This build has no autonomous approach or obstacle avoidance.

## Build and verify

Linux, GNU Make, g++, Python 3.12, PlatformIO Core 6 and OpenSCAD. Start in the repository root with a Python virtual environment activated. The first firmware builds download the board packages, IDF components and model.

```sh
python3 -m pip install -r requirements.txt
make test
make cad
python3 cad/check.py
make sim
make firmware
```

Open the [3D assembly](models/sarama.glb) in a glTF viewer. It includes the printed structure and twelve simplified servo cases at home, without the wiring or payload. The nominal envelope is 445 × 278 × 267 mm (length × width × height). Edit the [OpenSCAD source](cad/frame.scad) and see [print](print/) for individual STLs. The CAD check regenerates the GLB and checks its 25 objects and bounding box. The [simulation](sim/dog.py) calls the controller's C++ gait directly. See [verification scope](VERIFICATION.md) before relying on any result.

The [original MG90S release](r0.1/README.md) is preserved for comparison. Its PCB orders, plates, viewer, policy weights, calibration and verification apply only to the older robot. This design uses modules and a wiring harness. Do not use the old fabrication files for this build.

[GPL-3.0-only](LICENSE) applies to original project code. External dependencies retain their licenses.
