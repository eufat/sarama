// SPDX-License-Identifier: GPL-3.0-only
// Compile the release sketch unchanged against isolated host peripherals.
#include "../firmware/sarama/sarama.ino"
void frame(int ms = 20) {
  now_ms += ms;
  loop();
}
void silent() {
  assert(mode == 'x');
  assert(inhibited);
}
int main() {
  static_assert(!CALIBRATED && !TINY_HOP, "Release firmware must boot locked.");
  setup();
  silent();
  assert(validIMU && ready && ranging);
  // A valid sensor alone must not enable locomotion.
  for (char c : "swafh") {
    key(c);
    frame();
    silent();
  }
  assert(stableRange() == 950);
  tof.mm = 1000;
  frame();
  assert(stableRange() == -1);
  tof.mm = 950;
  for (int i = 0; i < 5; i++)
    frame();
  assert(stableRange() == 950);
  now_ms += 131;
  assert(stableRange() == -1);
  frame();
  for (int i = 0; i < 12; i++) {
    key("0123456789AB"[i]);
    frame();
    assert(!inhibited);
    for (int j = 0; j < 12; j++)
      assert(outputs[j] == (j == i ? 307 : 0));
    key('+');
    frame();
    assert(jog == 2);
    key('=');
    frame();
    assert(jog == 0);
    key('!');
    silent();
  }
  remote=true;
  mode='s';
  watchdog.seen=true;
  watchdog.last=millis()-300;
  loop();
  silent();
  key('3');
  frame(56);
  silent();
  key('A');
  for (int i = 0; i < 401; i++)
    frame();
  silent();
  key('B');
  frame();
  Wire.failed = true;
  frame();
  silent();
  assert(!validIMU);
  assert(!pwm::flush(ticks) && inhibited);
  puts("Boot lock, range filter, 12 jog channels, stop, timeout, late frame "
       "and IMU loss passed.");
}
