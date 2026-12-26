// SPDX-License-Identifier: GPL-3.0-only
// firmware/sarama/main.cpp, unchanged, as a library for practice/robot.py. With S3_BOARD it is the legs
// board of the MG996R robot, joined to head.cpp by `wire`; without, the one board of r0.2.
#include "Arduino.h"
Board board;
#define SIMULATED
#include "../firmware/sarama/main.cpp"
extern "C" {
void start(const char *memory, int wire) {
  board.store = memory, board.wire = wire;
  for (auto &d : board.duty) d = 0;
  board.imu[2] = 16384;
  setup();
  std::thread([] { onTime(); for (;;) loop(); }).detach();
}
void feelings(const int16_t *imu, int range) { for (int i = 0; i < 7; i++) board.imu[i] = imu[i]; board.range = range; }
void servos(float *us) { for (int i = 0; i < 12; i++) us[i] = board.servoPower ? board.duty[i] * 20000.f / 65536 : 0; }  // 0: no pulses or no power
void plug(int imuThere, int button) { board.imuThere = imuThere, board.button = button; }
void plugMore(int servoBoard, int wire) { board.servoBoard = servoBoard, board.wire = wire; }
void about(int *out) { out[0] = pilot.state, out[1] = pilot.trouble, out[2] = tuning.approved, out[3] = late, out[4] = stepTime, out[5] = board.servoPower, out[6] = board.asleep; }
void cells(int pack, int first) { board.pack = pack, board.first = first; }  // mV
}
