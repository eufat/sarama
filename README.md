# sarama

**A 12-joint quadruped robot dog you can print, assemble and program.**

[![License: GPL-3.0-only](https://img.shields.io/badge/license-GPL--3.0--only-blue.svg)](LICENSE)
![Release r0.1](https://img.shields.io/badge/release-r0.1-e8a317)
![Platform ESP32-S3](https://img.shields.io/badge/platform-ESP32--S3-0f6b68)

sarama is an open-source robot dog built from twelve MG996R servos, two ESP32-S3-CAM boards, a PCA9685 servo driver, a GY-521 IMU and a front range sensor. Board A sees and talks to Wi-Fi. Board B balances and walks with its radio off. The r0.1 release includes editable CAD, KiCad boards, firmware for both boards, a MuJoCo gait policy and a self-contained 3D viewer.

The design has passed digital checks. Physical fit, load capacity and walking speed still need bench tests.

## See it walk

![sarama walking, simulated walk cycle](docs/sarama-walk.gif)

Steady-state walk from the MuJoCo replay in the [live 3D viewer](https://eufat.github.io/sarama/). The preview loops one gait cycle at 50 frames per second. The policy is trained with the MG996R at 4.8 V, its lowest rated supply (9.4 kgf·cm, 0.17 s/60°). The robot runs its servos at 6 V, which leaves a margin.

## Exploded view

![sarama exploded view with labeled parts](docs/sarama-exploded.png)

Printed part numbers match the STL names in the [print folder](print/). The front-right leg is exploded; the other three corners are shown assembled. Main PCB carries control board B, the IMU and the servo driver. Camera board A sits in the front shell. Nose PCB carries the ToF sensor. The print set also includes two fit coupons.

## Sensors and wiring

![sarama wiring view with both boards, the IMU and the two front leads](docs/sarama-wiring.png)

Board B is lifted and the front shell is hidden to show what sits behind them.

- **IMU:** the GY-521 solders flat onto its own 8-pin header under board B, X arrow to the nose. It needs no cable.
- **Camera board A:** stands in the front shell on a foam pad. Four posts on part 11 clamp it. A 5-way JST XH lead carries 5 V, ground and the serial link from J5.
- **Nose PCB:** a 4-way JST XH lead carries 3.3 V, ground and I²C from J2. The two plugs have different sizes, so they cannot be swapped.

Lead lengths and pin order are in the [hand-fit list](assembly/Hand-fit.csv).

## Start here

1. Open the [live 3D viewer](https://eufat.github.io/sarama/), or download [viewer/sarama.html](viewer/sarama.html) and open it offline in a WebGL2 browser. Rotate the model, separate the parts or play a simulated motion.
2. Follow the [illustrated assembly manual](docs/sarama-assembly.pdf). Print pages 4 and 12 on A4 at 100% and measure the 50 mm bars. Test one servo with [plate A](print/A_fit.3mf) before printing the rest. Use the wall and infill settings on page 3. The load-bearing parts depend on them.
3. Check the [Indonesia cost estimate](assembly/Indonesia-budget.csv). The planning subtotal is Rp4,481,500 before shipping, assembly and other extras. Confirm the delivered cost before ordering.

| Need | Open |
| --- | --- |
| Seven print plates and individual STLs | [print/](print/) |
| Editable mechanical design and assembled model | [cad/build.py](cad/build.py) · [STEP](models/sarama.step) · [GLB](models/sarama.glb) |
| Editable boards | [Main](electronics/Main/sarama-Main.kicad_pro) · [Nose](electronics/Nose/sarama-Nose.kicad_pro) |
| Circuit drawings | [Main, A2](docs/sarama-main.pdf) · [Nose, A4](docs/sarama-nose.pdf) |
| Separate PCB orders | [Fabrication ZIPs](electronics/fab/) · [Order notes](assembly/Fabricator-notes.txt) · [BOM and placement](assembly/) |
| Calibration | [Wiring](assembly/Servo-wiring.csv) · [Worksheet](assembly/Calibration-worksheet.csv) |
| Printed part strength | [Calculated safety factors and material data](reports/strength.md) |
| Evidence and limitations | [Verification PDF](docs/sarama-verification.pdf) · [Test records](reports/) |

## Run tests

From this folder on Linux or WSL2, run `make check` on a fresh extraction. Then run `make quick` with Python 3.12 and GNU Make. Neither command needs a robot.

For the full build, install Python 3.12 with venv, GNU Make, g++, the OpenGL runtime and KiCad CLI 10.0.8. The first setup and firmware compile need network access.

```sh
make setup
make test
make firmware
```

- `make firmware` builds the control firmware for board B and the camera firmware for board A. The camera build fetches ESP-IDF and is large.
- `make verify` runs the design checks and simulations, then compiles the firmware.
- `make rebuild` regenerates the drawings, manufacturing files, viewer and reports from source using the included weights.
- `make train` retrains in a separate directory under `build/`. It leaves the shipped policy alone.
- `make archive` writes a new single-folder ZIP under `build/`. See [AGENTS.md](AGENTS.md) for dependencies, test coverage and release steps.

## First power-up

Keep the battery disconnected. The robot needs a 3S pack. Test the rails first. For USB flashing, remove JP1 and switch off servo power. With the USB cable on board B, run `.venv/bin/pio run -d firmware -t upload` and open `.venv/bin/pio device monitor -d firmware -b 115200`. Follow pages 7–9 before jogging. A jog can move one servo while walking is locked. Keep jumping disabled. Flash board A with `.venv/bin/pio run -d firmware/vision -t upload`.

Desktop training learns a small correction to the walking gait. Board B evaluates it in C++ and learns which of six slow presets works best on a particular floor. The optional LiteRT file holds the correction model. Follow page 16 for supervised trials.

## License

[GNU GPL version 3 only](LICENSE) covers the original project files. Bundled fonts retain their [own licenses](tools/fonts/). External dependencies retain their upstream licenses.
