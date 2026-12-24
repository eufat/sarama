# Firmware and operation

Run commands from the repository root. Install the root Python requirements and use GNU Make. Build B with `make control` and A with `make vision`. Both targets use the ESP32-S3 DevKitC board definition with memory overrides for N16R8. The PlatformIO board title may show its stock 8 MB profile. Check the actual flash and PSRAM at boot. Upload one board at a time with external 5 V and the servo supply disconnected. Use the UART bridge, 115200 baud for the console, and 460800 8N1 on UART1. Select the correct serial port explicitly.

```sh
pio run -d firmware -e control -t upload --upload-port /dev/ttyUSB0
pio run -d firmware/vision -e vision -t upload --upload-port /dev/ttyUSB1
```

## Control board

Boot level and motionless for gyro bias calibration. Review [calibration](../assembly/README.md) first. Check the console for PWM and IMU readiness. Disconnect power immediately if a servo binds.

| Key | Action |
|---|---|
| x or ! | Disable outputs, clear tracking and selection. Support the robot. |
| ? | Print IMU, range and learner status |
| 0–9, A, B | Select one unloaded channel in the [map](../assembly/Servo-wiring.csv). Starts pulses even with calibration locked. |
| +, -, = | Jog by 2° or return to centre. Automatic cutoff after 8 seconds without adjustment. |
| s | After calibration, request stance and wait at least 0.8 s |
| g | From settled stance with fresh vision, authorize up to 3 seconds of tracking. Repeat s then g for another trial. |
| w, b, l, r | Forward, reverse, left turn, right turn from settled stance |
| j, k, q, e | Side left, side right, lean left, lean right |
| a, u | Optional supervised range trial against a stable wall at 750–1150 mm, or use best preset |

A vision timeout disables pulses and requires local rearming. A fresh frame without a confident detection requests stance. Manual jog and local gait trials do not require A. A tilt or IMU fault requires a level reset. Keep hopping disabled. The new NVS namespace isolates the old robot's trial data.

## Camera board

A starts a single-client WPA2 access point named **sarama** with a fresh password printed on the serial console. Open http://192.168.4.1/ for a periodically refreshed image and the most recent report. Direct endpoints are /frame.jpg and /status. Check that the image is upright and that a person on the robot's left requests a left turn. There is no BLE service in this Wi-Fi configuration.

For OTA, disconnect actuator power, pull **A** GPIO14 to ground before reset, and join its access point. This boot serves only /update and emits no vision commands. Use the one-time boot credentials shown on the local console. Send only A's application image. Remove the jumper and reset A after success.

```sh
curl --fail -H "X-Update-Key: $SARAMA_UPDATE_KEY" --data-binary @firmware/vision/.pio/build/vision/firmware.bin http://192.168.4.1/update
```

## UART contract

Each [frame](link.h) is 18 bytes, little endian. Byte 0 is 0xA5, byte 1 is type, then a 16-bit sequence, six 16-bit fields and CRC-16/CCITT-FALSE over bytes 0–15 (initial 0xFFFF, polynomial 0x1021, no reflection or final XOR). The sequence wraps modulo 65536.

* Type 1 VISION_CMD carries signed vx, vy, wz, target x, target y in thousandths and unsigned confidence 0–1000. Image centre is zero, right and down positive. The controller chooses turn, lateral or longitudinal motion in that priority with a 150 deadband. Values select direction, not physical speed. A sends only yaw demand opposite the horizontal error of the strongest detection at score ≥0.70.
* Type 2 telemetry echoes sequence and carries signed roll and pitch in mrad, yaw **rate** in mrad/s, pack mV, fault mask and a reserved zero. Fault bits 0–2 indicate IMU failure, PWM failure and stale vision. The six-axis IMU cannot supply absolute yaw.
* Only valid, in-range, advancing commands refresh the 300 ms timer during an active link. Board A discards frames aged 300 ms or more. The control loop also shuts off after a gap over 55 ms. These software checks depend on a running MCU.
