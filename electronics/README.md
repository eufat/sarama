# Harness design and electrical review

Use separate regulated positive rails with a common negative star. They are **not galvanically isolated**.
Disconnect all sources before wiring. Remove external 5 V from a board before attaching USB unless its schematic proves reverse isolation.

| From | To |
|---|---|
| 2S or 3S pack positive | Main fuse near pack, switch, then two separately fused converter inputs |
| Clean 5 V buck, ≥2 A | Both boards' documented 5 V inputs in parallel |
| Servo regulator, regulated 6 V | Rated emergency disconnect, four fused leg branches, three servo positives per leg |
| Battery negative | Star connecting both regulator returns, both boards, IMU, PCA and dedicated heavy servo returns |
| A GPIO1 TX / GPIO2 RX | B GPIO18 RX / GPIO17 TX respectively, 3.3 V UART1, short ground reference |
| B GPIO8 SDA / GPIO9 SCL | PCA9685 0x40 and MPU6050 0x68, optional VL53L0X 0x29, 400 kHz |
| B 3V3 | PCA VCC and compatible sensor logic, all pull-ups to 3.3 V only |
| B GPIO14 | PCA OE with 4.7 kΩ pull-up to 3V3, remove conflicting breakout pull-down |
| B GPIO4 ADC1 | Switched pack + through 39 kΩ to ADC, 10 kΩ and 100 nF from ADC to GND |
| PCA CH0–11 | Signal leads only, 50 Hz. Leave V+ disconnected. Verify 3.3 V recognition or add a suitable buffer with safe disabled outputs. |

Use a bare breakout with accessible OE. Confirm OE high at reset with a scope. The PCA continues generating pulses without its host. OE handles software-detected faults. A frozen MCU needs an independent hardware watchdog or physical power cut. Support the chassis whenever outputs can stop.

[MG996R manufacturer](https://towerpro.com.tw/product/mg996r/) lists 55 g, 40.7 × 19.7 × 42.9 mm and 1.4 A stall. Twelve weigh 660 g and could draw 16.8 A together. Budget provisionally for 2.5 A per unit across variants (30 A, 180 W). Verify peak, sustained and thermal limits with the actual lot. At 90% efficiency and 6.6 V pack voltage, 190 W needs 32 A input. Size pack, connectors, conductors, fuses and regulators from measured loads and conductor ratings. Check dropout at minimum pack voltage, especially for 2S (use buck-boost if needed). Never route motor current through logic ground, a breadboard or an unqualified V+ terminal. Provide local bulk capacitance per regulator specifications and check transient dips under load.

Divider ratio 4.9 gives 2.57 V at 12.6 V. Use 1% parts, compare with a meter, prevent backfeed when B is off and provide independent cell protection. Voltage monitoring alone cannot protect individual cells.

N16R8 specifies memory, not routing. Provisional [S3-EYE DVP assignment](https://github.com/espressif/arduino-esp32/blob/2.0.17/libraries/ESP32/examples/Camera/CameraWebServer/camera_pins.h) uses XCLK 15, SCCB 4/5, D0–7 11/9/8/10/12/18/17/16, VSYNC 6, HREF 7, PCLK 13. Check headers, ribbon orientation, LEDs, SD and other onboard loads against your actual schematic. Remove B's camera before using its pins. Do not allocate flash, octal PSRAM, strapping or USB pins as spares. Use MPU6050 with AD0 low and X forward, Y left, Z up. Other IMUs need different drivers.
