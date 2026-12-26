// SPDX-License-Identifier: GPL-3.0-only
// The robot's own C++ (control/core), for Swift: packing the messages, and a robot to practise with.
#ifndef SARAMA_ENGINE_H
#define SARAMA_ENGINE_H
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  float fwd, left, turn;  // -1..1
  bool learned, driver;
  uint8_t order, orderNumber, arg;
  int16_t value;
} SaramaWish;

typedef struct {
  uint32_t clock;
  uint8_t state, trouble, skill, orderNumber, answer;
  int8_t signal;
  bool imu, isDriver, wall, unlocked, leaving, simulated, camera;
  float roll, pitch, yawRate;  // rad, rad/s
  int range;                   // mm, -1: nothing
  uint16_t approved, powered;
  float stepTime;              // ms
  int late;
  float angle[12];             // rad
  int servo, sign, mid, scale; // the settings of the servo that was set up last
  float volts;                 // of the whole battery
  int charge;                  // percent, roughly; -1: not known
  bool low, empty, noBalance, noBattery, tooStrong;
} SaramaStatus;

// Messages. pack returns the number of bytes; unpack returns false for anything not from a Sarama.
int sarama_pack(const SaramaWish *wish, uint16_t number, uint32_t clock, uint8_t *out);
bool sarama_unpack(const uint8_t *data, int length, SaramaStatus *out);
uint16_t sarama_port(void);

// A robot in the phone's own memory: the same driving program, on a level floor without slip.
typedef struct SaramaPractice SaramaPractice;
SaramaPractice *sarama_practice_new(void);
void sarama_practice_step(SaramaPractice *robot, const SaramaWish *wish, SaramaStatus *out);

// Where it has gone, from its joint angles.
typedef struct {
  float x, y, yaw, height;     // metres, radians
  float foot[4][2];            // of the feet that just came down
  bool stepped[4];
} SaramaPlace;
typedef struct SaramaTrail SaramaTrail;
SaramaTrail *sarama_trail_new(void);
// turned: how far the robot itself says it has turned since the last call; NAN to take it from the feet.
void sarama_trail_step(SaramaTrail *trail, const float *angle, float roll, float pitch, float turned, SaramaPlace *out);

void sarama_lean(const float *angle, float *roll, float *pitch);  // how the body leans on its feet when it is still
void sarama_folded(float *angle);             // lying on its knees with the servos off
void sarama_home(float *angle);               // standing
int sarama_frames(int skill);                 // steps of 20 ms in a move, 0 for the gaits
void sarama_pose(int skill, int frame, float *angle);
extern const float sarama_dead, sarama_gear;  // see Want in pilot.h

// The robot this app is built for (ROBOT in Settings.xcconfig). Millimetres.
extern const char *const sarama_body;         // MG90S or MG996R
typedef struct {
  float hipX, hipY, thigh;     // from the middle of the hips to a leg's joints, and down to the knee
  float toe;                   // from the middle of a toe to its sole
  float lying;                 // height of the hips with the servos off
  float nose;                  // from the middle to the distance sensor
} SaramaSize;
extern const SaramaSize sarama_size;

#ifdef __cplusplus
}
#endif

#endif
