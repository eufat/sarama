# The clip-on Sarama

![The clip-on Sarama, a drawing](pictures/robot.jpg)

This folder holds a second way to build the MG996R robot of this repository. Servos, boards, battery and covers click into printed parts, and sixty equal screws hold the legs, so a school class can build it with one hex key. Joint positions, servos, main board and both ESP32-S3 boards are those of the release of 24 December 2026. No file outside `rl/` was changed.

**Nobody has printed or built this version yet.** Strength, walking and power are calculated. The programs compile and pass their tests with a simulated robot. Print test plate A and try one real servo and one metal disc in it before you buy or print the rest.

## What is different from the release

| | Release | Clip-on version |
| --- | --- | --- |
| Fasteners | 88 screws, 48 nuts, 48 washers | 60 screws M3 x 8, 12 washers, no nuts |
| Leg joint | white plastic servo arm | aluminium disc with 25 teeth, four screws into its threads |
| Battery | 3S pack and a 6 V converter | LiFe, two cells, 6.6 V, 2,100 mAh, straight to the servos |
| Nose board | custom board | ready-made distance sensor GY-530 |
| Movements | gaits with a small learned correction | fifteen trained in simulation: gaits, getting up, sit, wave and more |
| Control | keys over USB, a web page shows the camera | iPhone app over the robot's own Wi-Fi, with camera |

A 3S pack or any LiPo pack on this version destroys the servos. The battery must say LiFe and 6.6 V.

![One joint: thigh, servo, fork, metal disc, screw and washer, shin, four screws](pictures/joint.jpg)

## Where to start

The pages need a web server because they load their 3D parts from a second file:

```sh
python3 -m http.server 8000 --bind 127.0.0.1 --directory rl     # from the root of the repository
```

| Page | Address |
| --- | --- |
| Build guide, fourteen steps in 3D | http://localhost:8000/mg996/clip/guide/ |
| One joint, step by step and cut open | http://localhost:8000/mg996/clip/lock/ |
| Every part and cable, exploded | http://localhost:8000/viewer/sarama-exploded-mg996c.html |
| Shopping list, shops in Indonesia, prices of 25 December 2026 | http://localhost:8000/mg996/clip/shop/ |
| First test on a table, before you build | http://localhost:8000/control/tutorial/mg996/ |
| Wiring of that test | http://localhost:8000/viewer/sarama-wiring-mg996.html |

The shopping list leaves out heat-shrink tube, solder and a soldering iron. You need all three.

## Print

`mg996/clip/print/` has every part as STL and thirteen plates as 3MF for a 220 mm bed, `mg996/clip/step/` the same parts as STEP. Use PETG, a 0.4 mm nozzle and no supports. The soles are TPU.

1. Print `A_test_first.3mf`: a servo frame, a fork and a leg socket.
2. Measure from the ears of a servo to the top of its toothed shaft. The parts expect 16.3 mm. If yours differs by more than 0.5 mm, change `STACK` by the same amount in `mg996/clip/body.py` and make the parts again.
3. Measure the distance between the two pin rows of your ESP32-S3 board. The main board needs 25.4 mm.

## Load the robot

```sh
cd rl/control/firmware
pio run -e legs -t upload     # the board that moves the servos, camera unplugged
pio run -e head -t upload     # the board with Wi-Fi and camera
```

The trained movements are part of the first program (`mg996/clip/robot/`). `control/firmware/s3/config.h` has the settings, `control/firmware/s3/board.h` the pins. The app is in [control/ios](control/ios/README.md). It keeps the robot from walking until you have checked all twelve servos.

## Results in the simulator

The policies in `runs/mg996c-v3` on 96 robots they had never met, each with other servos, weight and floor (`scorecard-best.txt`):

| Movement | Works | What it does |
| --- | --- | --- |
| Walk | 100% | 7 cm/s |
| Trot | 100% | 12 cm/s |
| Walk backwards | 100% | 8 cm/s |
| Sidestep | 100% | 5 cm/s |
| Turn on the spot | 99% | 41 degrees a second |
| Balance under pushes | 100% | stays up for 8 seconds |
| Get up after a fall | 100% | stands again |
| Wave | 99% | paw 46 mm up |
| Sit | 99% | nose 15 degrees up |
| Lie down | 100% | body 47 mm lower |
| Shake hands | 96% | paw 31 mm up |
| Play bow | 100% | nose 11 degrees down |
| Nod | 100% | the body, 18 degrees |
| Look around | 98% | the body, 19 degrees |
| Leg lift | 100% | paw 30 mm up |

- **Stress.** 48 robots, all different, 144 tries at each level. At least nine of ten still walk, trot and turn after a shove of 0.6 m/s, with 500 g on the back, 2 degrees uphill or with servos of 0.8 N m. The first ones fall at 0.8 m/s. `runs/mg996c-v3/stress.json`
- **Strength.** In usual PETG the weakest leg part, the thigh, breaks at 1.34 times a push of 43 N at the foot, badly printed at 1.06 times. The walk pushes with 7 N and more. `mg996/clip/strength.txt`
- **Weight.** 1.76 kg, 678 g of it printed.
- **Power.** The servos get 5.8 to 6.5 V, and 4.8 V for 20 ms while getting up. Walking takes about 3 A, or 30 minutes on one charge.

## What we do not know yet

- **Servo gears.** They are the weak point. A step in a turn can load them with up to three times what the motor can push, and no maker says what they stand. Do not drop the robot.
- **Real parts.** The weights of the bought parts, the shaft height of a real servo and the size of the metal disc come from shop pages and data sheets.
- **Real floors.** The feet lift less than a centimetre. Use a hard, level floor.
- **Main board.** It has no protection against a reversed battery. Check plus and minus with a meter before the first power.
- **Jump.** This robot cannot jump. In the search the feet left the floor by 2.6 mm.

## Make everything again

```sh
# simulation and training
uv venv rl/.venv --python 3.12
uv pip install --python rl/.venv/bin/python mujoco==4.1.0 numpy torch trimesh
rl/.venv/bin/python rl/evaluate.py mg996c-v3 --which best           # the scorecard
rl/.venv/bin/python rl/stress.py mg996c-v3                          # shoves, weight, slopes, weak servos, drops
rl/.venv/bin/python rl/train.py --run myrun --init-from mg996c-v3   # train on, live at http://localhost:8765
rl/.venv/bin/python rl/robot_export.py myrun                        # movements for the firmware and the app

# both boards' programs against a simulated robot, on a Mac
rl/.venv/bin/python rl/control/test/firmware.py
rl/.venv/bin/python rl/control/practice/robot.py                    # a practice robot for the app

# the parts
uv venv rl/.cad --python 3.12
uv pip install --python rl/.cad/bin/python cadquery==2.7.0 trimesh scipy shapely manifold3d mujoco==4.1.0 pillow networkx rtree
cd rl/mg996/clip; P=../../.cad/bin/python
$P body.py; $P assemble.py; $P wires.py       # parts, the whole robot, a way for every cable
$P check_fit.py; $P check_print.py            # overlaps and assembly moves; every layer for a 0.4 mm nozzle
$P strength.py; $P weigh.py; $P plates.py     # stress, weights for the simulation, print plates
```

## Folders

| Folder | What is in it |
| --- | --- |
| `mg996/clip/` | The parts: source, STL, 3MF, STEP, checks, build guide, shopping list |
| `mg996/clip/robot/` | Servo angles of all movements and the player for the ESP32 |
| `control/core/`, `control/firmware/` | The programs of both boards |
| `control/ios/` | The iPhone app |
| `control/practice/`, `control/test/` | A simulated robot that runs the real programs, and the tests |
| `runs/mg996c-v3/` | The trained policies and their scores |
| `*.py` | Simulation, training and scoring. `robots.py` says which robot, `motions.py` plans the movements |
| `viewer/` | Live view of the training, the exploded view and the wiring |

Code uses GPL-3.0-only, like the rest of the repository.
